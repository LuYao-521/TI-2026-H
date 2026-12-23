#include "app_pendulum_test.h"

#include "board_config.h"
#include "board_io.h"
#include "motor.h"
#include "oled.h"
#include "pendulum_lut.h"
#include "speed_control.h"
#include "telemetry.h"
#include "x42_stepper.h"
#include "yaw_control.h"

#include <stddef.h>

/*
 * Pendulum feedforward isolation test:
 * 0 = calculate and log the feedforward angle while holding the pipe at 0 deg;
 * 1 = apply the calculated feedforward angle to the X42S.
 */
#define PENDULUM_TEST_APPLY_FEEDFORWARD (1U)
#define PENDULUM_TEST_ENABLE_YAW_HOLD   (0U)
#define PENDULUM_TEST_UPDATE_PIPE_ESTIMATE (1U)
#define PENDULUM_TEST_FEEDFORWARD_GAIN  (0.5f)

#if PENDULUM_TEST_APPLY_FEEDFORWARD
/**
************************************************************************
* @brief      将浮点水管角度转换为 0.01° 整数并按 0.1° 量化
* @param      angle_deg：水管目标角度，单位 °
* @retval     量化后的百分之一度整数
* @details    X42S MStep=256 已有足够细分，应用目标仍以 0.1° 更新以抑制噪声追踪
************************************************************************
**/
static int16_t quantize_pipe_angle(float angle_deg)
{
    const int32_t maximum_cdeg =
        (int32_t)(BOARD_PENDULUM_FF_MAX_ANGLE_DEG * 100.0f + 0.5f);
    int32_t cdeg = angle_deg >= 0.0f ?
        (int32_t)(angle_deg * 100.0f + 0.5f) :
        (int32_t)(angle_deg * 100.0f - 0.5f);

    if (cdeg >= 0) {
        cdeg = ((cdeg + 5) / 10) * 10;
    } else {
        cdeg = ((cdeg - 5) / 10) * 10;
    }
    if (cdeg > maximum_cdeg) {
        cdeg = maximum_cdeg;
    } else if (cdeg < -maximum_cdeg) {
        cdeg = -maximum_cdeg;
    }
    return (int16_t)cdeg;
}
#endif

/**
************************************************************************
* @brief      请求 X42S 运动到指定水管角度
* @param      state：应用层共享状态
* @param      target_cdeg：目标水管角度，单位 0.01°
* @retval     true 表示已在目标位置或新任务已接收，false 表示驱动忙或运动学失败
* @details    通过四连杆运动学转换为电机脉冲位置，函数本身不等待运动完成
************************************************************************
**/
static bool command_pipe_angle(AppState *state, int16_t target_cdeg)
{
    int32_t target_pulses;

    if (state == NULL || !state->x42_angle_valid ||
        target_cdeg < BOARD_PENDULUM_MIN_CDEG ||
        target_cdeg > BOARD_PENDULUM_MAX_CDEG ||
        !PendulumLut_PipeCdegToPulses(target_cdeg, &target_pulses)) {
        return false;
    }
    if (target_pulses == X42Stepper_Position()) {
        state->x42_target_cdeg = target_cdeg;
        return true;
    }
    if (X42Stepper_IsBusy() || !X42Stepper_MoveTo(target_pulses)) {
        return false;
    }
    state->x42_target_cdeg = target_cdeg;
    return true;
}

/**
************************************************************************
* @brief      更新软件脉冲位置对应的水管估算角度
* @param      state：应用层共享状态
* @retval     void
* @details    当前未使用 X42S 串口反馈，因此该角度只用于调试遥测而非安全闭环
************************************************************************
**/
#if PENDULUM_TEST_UPDATE_PIPE_ESTIMATE
static void update_current_pipe_angle(AppState *state)
{
    int16_t pipe_cdeg;

    if (state == NULL) {
        return;
    }
    if (PendulumLut_PulsesToPipeCdeg(
            X42Stepper_Position(), &pipe_cdeg)) {
        state->pendulum_current_angle_deg = (float)pipe_cdeg * 0.01f;
    }
}
#endif

/**
************************************************************************
* @brief      发送一帧摆杆前馈测试 JustFloat 遥测
* @param      state：应用层共享状态
* @retval     void
* @details    固定八通道包含阶段、车速、原始与滤波加速度以及水管角度
************************************************************************
**/
static void send_pendulum_telemetry(const AppState *state)
{
    const PendulumControlTelemetry telemetry = {
        .stage_code = (float)state->pendulum_stage,
        .target_speed_mm_s = (float)state->pendulum_speed_target_mm_s,
        .actual_speed_mm_s =
            0.5f * (state->chassis.left_mm_s +
                    state->chassis.right_mm_s),
        .longitudinal_accel_raw_g =
            BOARD_PENDULUM_FF_ACCEL_SIGN * state->imu.accel_y_g,
        .longitudinal_accel_zeroed_g =
            state->pendulum_feedforward.zeroed_accel_g,
        .longitudinal_accel_filtered_g =
            state->pendulum_feedforward.filtered_accel_g,
        .pipe_target_deg =
            state->pendulum_feedforward.target_angle_deg,
        .pipe_estimate_deg = state->pendulum_current_angle_deg
    };
    Telemetry_SendPendulumControl(&telemetry);
}

/**
************************************************************************
* @brief      以急停方式结束测试并保存指定结束状态
* @param      state：应用层共享状态
* @param      stage：停止后需要显示的测试阶段
* @retval     void
* @details    关闭底盘输出、清零速度目标并异步请求水管回到 0°
************************************************************************
**/
static void finish_test(AppState *state, PendulumTestStage stage)
{
    Motor_EmergencyStop();
    state->pendulum_control_running = false;
    state->pendulum_speed_target_mm_s = 0;
    state->pendulum_stage_elapsed_ms = 0U;
    state->pendulum_stage = stage;
    state->pendulum_feedforward.target_angle_deg = 0.0f;
    AppPendulumTest_RequestLevel(state);
}

/**
************************************************************************
* @brief      根据当前阶段生成直线速度目标并推进 2 s 阶段计时
* @param      state：应用层共享状态
* @retval     当前周期的直线速度目标，单位 mm/s
* @details    加速和减速均使用线性斜坡，匀速阶段保持 200 mm/s
************************************************************************
**/
static int16_t update_speed_profile(AppState *state)
{
    int32_t target;
    uint16_t elapsed;

    if (state->pendulum_stage_elapsed_ms < BOARD_PENDULUM_FF_STAGE_MS) {
        state->pendulum_stage_elapsed_ms =
            (uint16_t)(state->pendulum_stage_elapsed_ms + 10U);
    }
    elapsed = state->pendulum_stage_elapsed_ms;

    if (state->pendulum_stage == PENDULUM_TEST_ACCEL) {
        target = (int32_t)BOARD_PENDULUM_FF_TARGET_SPEED_MM_S *
                 (int32_t)elapsed /
                 (int32_t)BOARD_PENDULUM_FF_STAGE_MS;
        if (elapsed >= BOARD_PENDULUM_FF_STAGE_MS) {
            state->pendulum_stage = PENDULUM_TEST_CRUISE;
            state->pendulum_stage_elapsed_ms = 0U;
        }
        return (int16_t)target;
    }
    if (state->pendulum_stage == PENDULUM_TEST_CRUISE) {
        if (elapsed >= BOARD_PENDULUM_FF_STAGE_MS) {
            state->pendulum_stage = PENDULUM_TEST_DECEL;
            state->pendulum_stage_elapsed_ms = 0U;
        }
        return BOARD_PENDULUM_FF_TARGET_SPEED_MM_S;
    }
    if (state->pendulum_stage == PENDULUM_TEST_DECEL) {
        target = (int32_t)BOARD_PENDULUM_FF_TARGET_SPEED_MM_S *
                 ((int32_t)BOARD_PENDULUM_FF_STAGE_MS -
                  (int32_t)elapsed) /
                 (int32_t)BOARD_PENDULUM_FF_STAGE_MS;
        if (elapsed >= BOARD_PENDULUM_FF_STAGE_MS) {
            finish_test(state, PENDULUM_TEST_COMPLETE);
            return 0;
        }
        return (int16_t)target;
    }
    return 0;
}

/**
************************************************************************
* @brief      初始化加速度前馈测试模式的应用状态
* @param      state：应用层共享状态
* @retval     void
* @details    进入菜单时保持底盘停车、水管水平，并等待用户按确认键启动
************************************************************************
**/
void AppPendulumTest_Enter(AppState *state)
{
    if (state == NULL) {
        return;
    }
    Motor_EmergencyStop();
    PendulumFeedforward_Reset(&state->pendulum_feedforward);
    state->pendulum_control_running = false;
    state->pendulum_level_pending = false;
    state->pendulum_imu_misses = 0U;
    state->pendulum_stage_elapsed_ms = 0U;
    state->pendulum_speed_target_mm_s = 0;
    state->pendulum_yaw_origin_deg = state->imu.yaw_deg;
    state->pendulum_current_angle_deg = 0.0f;
    state->pendulum_telemetry_divider = 0U;
    state->pendulum_stage = PENDULUM_TEST_IDLE;
#if PENDULUM_TEST_APPLY_FEEDFORWARD
    OLED_Puts(1U, 0U, "LIMIT +/-2 DEG");
#else
    OLED_Puts(1U, 0U, "PIPE FIXED 0 DEG");
#endif
    OLED_Puts(2U, 0U, "OK START/STOP");
    OLED_Puts(3U, 0U, "DIR KEY STOP");
#if !PENDULUM_TEST_ENABLE_YAW_HOLD
    OLED_Puts(4U, 0U, "YAW HOLD OFF");
#endif
    OLED_Puts(7U, 0U, "BACK E-STOP");
}

/**
************************************************************************
* @brief      启动或人工停止加速度前馈测试
* @param      state：应用层共享状态
* @param      running：true 启动完整测试，false 立即停车并请求水管回到水平
* @retval     void
* @details    启动后先静止采集加速度零偏，再执行预设的加速、匀速和减速流程
************************************************************************
**/
void AppPendulumTest_SetRunning(AppState *state, bool running)
{
    if (state == NULL) {
        return;
    }
    if (!running) {
        finish_test(state, PENDULUM_TEST_IDLE);
        return;
    }
    if (!state->imu_ok || !state->imu_calibrated ||
        !state->x42_angle_valid || X42Stepper_IsBusy()) {
        state->pendulum_stage = PENDULUM_TEST_FAULT;
        OLED_Puts(5U, 0U, !state->imu_ok ? "IMU FAIL" :
            !state->imu_calibrated ? "GYRO CAL REQD" :
            !state->x42_angle_valid ? "X42 ANGLE FAIL" :
            "X42 BUSY");
        return;
    }

    Motor_EmergencyStop();
    SpeedControl_Reset();
    YawControl_Reset();
    PendulumFeedforward_Reset(&state->pendulum_feedforward);
    state->pendulum_control_running = true;
    state->pendulum_level_pending = false;
    state->pendulum_imu_misses = 0U;
    state->pendulum_stage_elapsed_ms = 0U;
    state->pendulum_speed_target_mm_s = 0;
    state->pendulum_yaw_origin_deg = state->imu.yaw_deg;
    state->pendulum_stage = PENDULUM_TEST_ZERO;
    (void)OLED_QueueLine(5U, "ZERO AX 1 SEC");
}

/**
************************************************************************
* @brief      执行一次加速度前馈测试的 10 ms 非阻塞控制
* @param      state：应用层共享状态
* @param      imu_updated：本周期是否取得有效 ICM42688P 数据
* @retval     void
* @details    生成速度曲线、维持直线航向、计算水管前馈角度并调度步进电机
************************************************************************
**/
void AppPendulumTest_Service10ms(AppState *state, bool imu_updated)
{
#if PENDULUM_TEST_ENABLE_YAW_HOLD
    float actual_yaw;
#endif
    float left_speed_target;
    float right_speed_target;
    float pipe_target_deg;
    int16_t pipe_target_cdeg;
#if PENDULUM_TEST_ENABLE_YAW_HOLD
    YawControlOutput yaw_output;
#endif
    SpeedControlOutput speed_output;

    if (state == NULL) {
        return;
    }
#if PENDULUM_TEST_UPDATE_PIPE_ESTIMATE
    update_current_pipe_angle(state);
#endif
    if (++state->pendulum_telemetry_divider >= 4U) {
        state->pendulum_telemetry_divider = 0U;
        send_pendulum_telemetry(state);
    }
    if (!state->pendulum_control_running) {
        return;
    }

    if (!imu_updated) {
        if (state->pendulum_imu_misses < UINT8_MAX) {
            state->pendulum_imu_misses++;
        }
        if (state->pendulum_imu_misses >=
            BOARD_PENDULUM_FF_IMU_TIMEOUT_CYCLES) {
            finish_test(state, PENDULUM_TEST_FAULT);
            (void)OLED_QueueLine(5U, "IMU TIMEOUT");
        }
        return;
    }
    state->pendulum_imu_misses = 0U;

    if (state->pendulum_stage == PENDULUM_TEST_ZERO) {
        PendulumFeedforward_AddBiasSample(
            &state->pendulum_feedforward,
            BOARD_PENDULUM_FF_ACCEL_SIGN * state->imu.accel_y_g);
        if (state->pendulum_feedforward.bias_samples >=
            BOARD_PENDULUM_FF_ZERO_SAMPLES) {
            if (!PendulumFeedforward_FinishBias(
                    &state->pendulum_feedforward)) {
                finish_test(state, PENDULUM_TEST_FAULT);
                return;
            }
            state->pendulum_stage = PENDULUM_TEST_ACCEL;
            state->pendulum_stage_elapsed_ms = 0U;
            state->pendulum_yaw_origin_deg = state->imu.yaw_deg;
            SpeedControl_Reset();
            YawControl_Reset();
            Motor_ClearFault();
            Motor_Enable(true);
        }
        return;
    }

    state->pendulum_speed_target_mm_s = update_speed_profile(state);
    if (!state->pendulum_control_running) {
        return;
    }
    pipe_target_deg = PendulumFeedforward_Update(
        &state->pendulum_feedforward,
        BOARD_PENDULUM_FF_ACCEL_SIGN * state->imu.accel_y_g,
        0.01f,
        PENDULUM_TEST_FEEDFORWARD_GAIN,
        BOARD_PENDULUM_FF_MAX_ANGLE_DEG);
#if PENDULUM_TEST_APPLY_FEEDFORWARD
    pipe_target_cdeg = quantize_pipe_angle(pipe_target_deg);
#else
    (void)pipe_target_deg;
    pipe_target_cdeg = BOARD_PENDULUM_LEVEL_CDEG;
#endif
    if (!X42Stepper_IsBusy() &&
        pipe_target_cdeg != state->x42_target_cdeg) {
        (void)command_pipe_angle(state, pipe_target_cdeg);
    }

    left_speed_target = (float)state->pendulum_speed_target_mm_s;
    right_speed_target = (float)state->pendulum_speed_target_mm_s;
#if PENDULUM_TEST_ENABLE_YAW_HOLD
    actual_yaw = state->imu.yaw_deg - state->pendulum_yaw_origin_deg;
    yaw_output = YawControl_UpdateStraight(
        (float)state->pendulum_speed_target_mm_s,
        actual_yaw,
        state->imu.yaw_rate_dps,
        0.01f);
    left_speed_target -= yaw_output.differential;
    right_speed_target += yaw_output.differential;
#endif
    speed_output = SpeedControl_Update(
        left_speed_target,
        right_speed_target,
        state->chassis.left_mm_s,
        state->chassis.right_mm_s,
        0.01f);
    Motor_SetTarget((int16_t)speed_output.left, (int16_t)speed_output.right);
}

/**
************************************************************************
* @brief      请求水管在安全停车后异步返回水平位置
* @param      state：应用层共享状态
* @retval     void
* @details    先停止当前脉冲任务，再由 1 ms 服务等待返回键释放和驱动空闲
************************************************************************
**/
void AppPendulumTest_RequestLevel(AppState *state)
{
    if (state == NULL || !state->x42_angle_valid) {
        return;
    }
    X42Stepper_Stop();
    state->pendulum_level_pending = true;
}

/**
************************************************************************
* @brief      执行水管返回水平位置的 1 ms 非阻塞服务
* @param      state：应用层共享状态
* @retval     void
* @details    返回键按住期间保持急停，松开后才提交水平位置任务
************************************************************************
**/
void AppPendulumTest_ServiceLevel1ms(AppState *state)
{
    if (state == NULL || !state->pendulum_level_pending ||
        BoardIO_BackRaw() || X42Stepper_IsBusy()) {
        return;
    }
    if (command_pipe_angle(state, BOARD_PENDULUM_LEVEL_CDEG)) {
        state->pendulum_level_pending = false;
    }
}
