#include "app_q2_fast.h"

#include "app_internal.h"
#include "board_config.h"
#include "board_io.h"
#include "line_control.h"
#include "motor.h"
#include "timebase.h"

#include <stddef.h>

#define Q2_FAST_TRACK_BITS             (0x0CU)
#define Q2_FAST_INITIAL_IMU_TIMEOUT_MS (100U)

typedef struct {
    AppQ2FastView view;
    uint32_t start_ms;
    bool initialized;
} AppQ2FastContext;

static AppQ2FastContext g_q2;

/**
************************************************************************
* @brief      刷新第二问发车前的三个就绪条件
* @param      state：应用层共享状态
* @retval     void
* @details    A点实测只有S2/S3为黑线；S0/S1/S4/S5不作为Q2发车条件
************************************************************************
**/
static void q2_refresh_ready(AppState *state)
{
    const MotorStatus motor = Motor_GetStatus();
    const uint8_t bits = LineControl_FilterBits(
        BoardIO_LineBits(BOARD_LINE_SENSOR_COUNT));

    state->line_bits = bits;
    g_q2.view.line_bits = bits;
    g_q2.view.imu_ready = state->imu_ok && state->imu_calibrated;
    g_q2.view.line_ready =
        (bits & Q2_FAST_TRACK_BITS) == Q2_FAST_TRACK_BITS;
    g_q2.view.motor_ready = !motor.stalled;
    g_q2.view.ready = g_q2.view.imu_ready &&
                      g_q2.view.line_ready &&
                      g_q2.view.motor_ready;
}

/**
************************************************************************
* @brief      锁存第二问故障并立即关闭底盘
* @param      state：应用层共享状态
* @param      fault：IMU、循迹或电机故障类型
* @retval     void
* @details    故障状态不可在本次运行中清除，必须退出Q2后重新进入READY
************************************************************************
**/
static void q2_latch_fault(AppState *state, AppQ2FastFault fault)
{
    g_q2.view.stage = APP_Q2_FAST_FAULT;
    g_q2.view.fault = fault;
    g_q2.view.ready = false;
    state->line_control_running = false;
    state->line_waiting_imu = false;
    Motor_EmergencyStop();
}

/**
************************************************************************
* @brief      进入第二问快速一圈READY状态
* @param      state：应用层共享状态
* @retval     void
* @details    清空Q2计时和完成状态并保持底盘急停，等待IMU、S2/S3和电机就绪
************************************************************************
**/
void AppQ2Fast_Enter(AppState *state)
{
    if (state == NULL) return;

    g_q2 = (AppQ2FastContext){0};
    g_q2.initialized = true;
    g_q2.view.stage = APP_Q2_FAST_READY;
    AppInternal_SetLineRunning(state, false);
    q2_refresh_ready(state);
}

/**
************************************************************************
* @brief      请求第二问从READY状态发车
* @param      state：应用层共享状态
* @retval     true表示本次确认键已启动计时和循迹，false表示条件未就绪或已经锁定
* @details    接受请求的同一毫秒记录起始时间；RUNNING后不再接受确认键重复启停
************************************************************************
**/
bool AppQ2Fast_RequestStart(AppState *state)
{
    if (state == NULL || !g_q2.initialized ||
        g_q2.view.stage != APP_Q2_FAST_READY) {
        return false;
    }

    q2_refresh_ready(state);
    if (!g_q2.view.ready) return false;

    g_q2.start_ms = Timebase_Millis();
    g_q2.view.elapsed_s = 0.0f;
    g_q2.view.fault = APP_Q2_FAST_FAULT_NONE;
    g_q2.view.stage = APP_Q2_FAST_RUNNING;
    g_q2.view.ready = false;
    AppInternal_SetLineRunning(state, true);
    return true;
}

/**
************************************************************************
* @brief      执行一次第二问10ms非阻塞状态管理
* @param      state：应用层共享状态
* @retval     void
* @details    更新READY条件、运行时间，并在345度停车或故障后锁存最终状态
************************************************************************
**/
void AppQ2Fast_Service10ms(AppState *state)
{
    uint32_t elapsed_ms;
    MotorStatus motor;

    if (state == NULL) return;
    if (!g_q2.initialized) {
        AppQ2Fast_Enter(state);
        return;
    }

    g_q2.view.yaw_progress_deg = state->line_yaw_progress_deg;
    g_q2.view.line_bits = state->line_bits;
    if (g_q2.view.stage == APP_Q2_FAST_READY) {
        if (state->line_control_running) {
            AppInternal_SetLineRunning(state, false);
        }
        q2_refresh_ready(state);
        return;
    }
    if (g_q2.view.stage != APP_Q2_FAST_RUNNING) return;

    elapsed_ms = (uint32_t)(Timebase_Millis() - g_q2.start_ms);
    g_q2.view.elapsed_s = (float)elapsed_ms * 0.001f;
    motor = Motor_GetStatus();

    if (state->line.lap_complete) {
        g_q2.view.stage = APP_Q2_FAST_FINISHED;
        state->line.lap_time_s = g_q2.view.elapsed_s;
        return;
    }
    if (motor.stalled) {
        q2_latch_fault(state, APP_Q2_FAST_FAULT_MOTOR);
        return;
    }
    if (state->line.stop_required ||
        (!state->line_control_running && !state->line.lap_complete)) {
        q2_latch_fault(state, APP_Q2_FAST_FAULT_LINE);
        return;
    }
    if (state->line_waiting_imu &&
        (state->line_yaw_origin_valid ||
         elapsed_ms >= Q2_FAST_INITIAL_IMU_TIMEOUT_MS)) {
        q2_latch_fault(state, APP_Q2_FAST_FAULT_IMU);
    }
}

/**
************************************************************************
* @brief      获取第二问OLED显示所需的只读快照
* @param      void
* @retval     READY/RUN/FINISH/FAULT、时间、航向进度和各就绪条件
* @details    返回值为结构体拷贝，调用者不能修改模块内部状态
************************************************************************
**/
AppQ2FastView AppQ2Fast_GetView(void)
{
    return g_q2.view;
}
