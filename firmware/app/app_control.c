#include "app_control.h"
#include "app_q2_fast.h"
#include "app_ball_test.h"
#include "app_pendulum_test.h"
#include "app_q4_balance.h"
#include "board_config.h"
#include "board_io.h"
#include "line_control.h"
#include "motor.h"
#include "oled.h"
#include "speed_control.h"
#include "telemetry.h"
#include "timebase.h"
#include "yaw_control.h"

#define LINE_IMU_HOLD_CYCLES           (10U)
#define LINE_YAW_DIFFERENTIAL_RATIO    (0.45f)
#define LINE_FAST_SLOWDOWN_YAW_DEG     (330.0f)
#define LINE_FAST_STOP_YAW_DEG         (345.0f)
#define LINE_FAST_FINISH_SPEED_MM_S    (150.0f)
#define LINE_FAST_STRAIGHT_SPEED_MM_S  (450.0f)
#define LINE_FAST_BASE_SPEED_MM_S      (350.0f)
#define LINE_FAST_STRAIGHT_RATE_GAIN   (1.10f)
#define LINE_FAST_CURVE_RATE_GAIN      (2.10f)
#define LINE_STRAIGHT_LENGTH_MM        (1500.0f)
#define LINE_STRAIGHT_BOOST_LENGTH_MM  (1000.0f)
#define LINE_HALF_CURVE_LENGTH_MM      (1570.7963f)
#define LINE_SECOND_STRAIGHT_START_MM  \
    (LINE_STRAIGHT_LENGTH_MM + LINE_HALF_CURVE_LENGTH_MM)

/**
************************************************************************
* @brief      组装并发送当前 PID 调试 JustFloat 帧
* @param      state：应用层共享状态
* @retval     void
* @details    将目标、反馈和输出映射为固定八通道遥测
************************************************************************
**/
static void send_pid_justfloat(const AppState *state)
{
    const PidTelemetry telemetry = {
        .target_speed_mm_s = (state->pid_screen == PID_TUNE_SPEED) ?
            (float)state->pid_speed_target : 0.0f,
        .left_speed_mm_s = state->chassis.left_mm_s,
        .right_speed_mm_s = state->chassis.right_mm_s,
        .speed_output_permille = state->pid_speed_output,
        .target_yaw_deg = (state->pid_screen == PID_TUNE_YAW) ?
            state->pid_yaw_target : 0.0f,
        .actual_yaw_deg = state->imu.yaw_deg - state->pid_yaw_origin,
        .target_yaw_rate_dps = state->pid_yaw_rate_target,
        .yaw_differential_mm_s = state->pid_yaw_diff_output
    };
    Telemetry_SendPid(&telemetry);
}

/**
************************************************************************
* @brief      组装并发送当前循迹 JustFloat 帧
* @param      state：应用层共享状态
* @retval     void
* @details    状态码0至3为循迹状态，4等待IMU，5表示100ms以内短暂保持
************************************************************************
**/
static void send_line_justfloat(const AppState *state)
{
    float state_code;
    if (state->line_waiting_imu) state_code = 4.0f;
    else if (state->line_imu_misses > 0U) state_code = 5.0f;
    else {
        state_code = (state->line.stop_required ||
            state->line.lap_complete || state->line_control_running) ?
            (float)state->line.state : 3.0f;
    }
    const LineTelemetry telemetry = {
        .line_bits = (float)state->line_bits,
        .error = state->line.error,
        .correction_mm_s = state->line.correction_mm_s,
        .left_speed_mm_s = state->chassis.left_mm_s,
        .right_speed_mm_s = state->chassis.right_mm_s,
        .state_code = state_code,
        .target_yaw_rate_dps = state->line.yaw_rate_target_dps,
        .actual_yaw_rate_dps = state->imu.yaw_rate_dps
    };
    Telemetry_SendLine(&telemetry);
}

/**
************************************************************************
* @brief      把循迹给出的左右轮目标交给编码器速度环
* @param      state：应用层共享状态
* @retval     void
* @details    IMU短暂缺帧时也调用本函数，从而保持最后一次转向目标
************************************************************************
**/
static void apply_line_speed_targets(AppState *state)
{
    SpeedControlOutput output = SpeedControl_Update(
        state->line.left_target_mm_s,
        state->line.right_target_mm_s,
        state->chassis.left_mm_s,
        state->chassis.right_mm_s, 0.01f);
    Motor_SetTarget((int16_t)output.left, (int16_t)output.right);
}

/**
************************************************************************
* @brief      更新第二问快速一圈的累计航向阶段
* @param      state：应用层共享状态
* @retval     void
* @details    启动航向记为0度；顺时针330度限速，达到345度后请求立即停车
************************************************************************
**/
static void update_line_fast_progress(AppState *state)
{
    if (!state->line_yaw_origin_valid) {
        state->line_yaw_origin_deg = state->imu.yaw_deg;
        state->line_yaw_progress_deg = 0.0f;
        state->line_yaw_origin_valid = true;
    } else {
        state->line_yaw_progress_deg =
            state->imu.yaw_deg - state->line_yaw_origin_deg;
    }

    if (state->active != MODE_LINE_FAST) {
        return;
    }
    if (state->line_yaw_progress_deg >= LINE_FAST_SLOWDOWN_YAW_DEG) {
        state->line_slowdown_active = true;
    }
    if (state->line_yaw_progress_deg >= LINE_FAST_STOP_YAW_DEG) {
        state->line_fast_stop_reached = true;
    }
}

/**
************************************************************************
* @brief      计算本次循迹从A点启动后的编码器平均累计里程
* @param      state：应用层共享状态
* @retval     左右轮相对启动位置的平均绝对里程，单位mm
* @details    使用左右轮平均值降低转弯差速对赛道中心里程估计的影响
************************************************************************
**/
static float line_travelled_distance_mm(const AppState *state)
{
    float left = state->chassis.left_distance_mm -
                 state->line_start_left_distance_mm;
    float right = state->chassis.right_distance_mm -
                  state->line_start_right_distance_mm;
    if (left < 0.0f) left = -left;
    if (right < 0.0f) right = -right;
    return 0.5f * (left + right);
}

/**
************************************************************************
* @brief      判断快速模式当前里程是否位于两段直道
* @param      state：应用层共享状态
* @retval     true表示A-B或C-D直道，false表示两端半圆弯道
* @details    使用赛道1.5m直道和0.5m半圆半径换算出的累计中心里程分段
************************************************************************
**/
static bool line_fast_on_straight(const AppState *state)
{
    float distance = line_travelled_distance_mm(state);
    if (distance < LINE_STRAIGHT_LENGTH_MM) return true;
    return distance >= LINE_SECOND_STRAIGHT_START_MM &&
           distance < (LINE_SECOND_STRAIGHT_START_MM +
                       LINE_STRAIGHT_LENGTH_MM);
}

/**
************************************************************************
* @brief      获取第二问当前赛道区段的灰度到目标角速度倍率
* @param      state：应用层共享状态
* @retval     直道1.10，半圆弯道2.10；非FAST模式返回0
* @details    降低直道纠偏灵敏度以抑制摆动，同时保留弯道所需的转向能力
************************************************************************
**/
static float line_fast_yaw_rate_gain(const AppState *state)
{
    if (state->active != MODE_LINE_FAST) return 0.0f;
    return line_fast_on_straight(state) ?
        LINE_FAST_STRAIGHT_RATE_GAIN : LINE_FAST_CURVE_RATE_GAIN;
}

/**
************************************************************************
* @brief      根据H题赛道里程生成快速模式直道目标速度
* @param      state：应用层共享状态
* @retval     当前直道速度目标，单位mm/s；非FAST模式返回0
* @details    A-B和C-D各长1.5m，前1m使用450mm/s，后0.5m恢复350mm/s；
*             弯道速度仍由循迹中间件按350mm/s基准和原比例独立计算
************************************************************************
**/
static float line_fast_straight_speed(const AppState *state)
{
    float distance;
    if (state->active != MODE_LINE_FAST) return 0.0f;

    distance = line_travelled_distance_mm(state);
    if (distance < LINE_STRAIGHT_BOOST_LENGTH_MM) {
        return LINE_FAST_STRAIGHT_SPEED_MM_S;
    }
    if (distance >= LINE_SECOND_STRAIGHT_START_MM &&
        distance < (LINE_SECOND_STRAIGHT_START_MM +
                    LINE_STRAIGHT_BOOST_LENGTH_MM)) {
        return LINE_FAST_STRAIGHT_SPEED_MM_S;
    }
    return LINE_FAST_BASE_SPEED_MM_S;
}

/**
************************************************************************
* @brief      组装循迹中间件的一次输入快照
* @param      state：应用层共享状态
* @retval     包含灰度、里程、速度上限和终点许可的输入结构
* @details    FAST进入末段后限速150mm/s；BALANCE不施加额外速度上限
************************************************************************
**/
static LineControlInput make_line_input(const AppState *state)
{
    const LineControlInput input = {
        .bits = state->line_bits,
        .left_distance_mm = state->chassis.left_distance_mm,
        .right_distance_mm = state->chassis.right_distance_mm,
        .straight_speed_mm_s = line_fast_straight_speed(state),
        .speed_limit_mm_s =
            (state->active == MODE_LINE_FAST &&
             state->line_slowdown_active) ?
                LINE_FAST_FINISH_SPEED_MM_S : 0.0f,
        .yaw_rate_gain = line_fast_yaw_rate_gain(state),
        .dt_s = 0.01f,
        .finish_enabled = (state->active != MODE_LINE_FAST)
    };
    return input;
}

/**
************************************************************************
* @brief      执行一次灰度外环与陀螺仪角速度内环
* @param      state：应用层共享状态
* @param      imu_updated：本周期是否获得有效ICM42688P样本
* @retval     void
* @details    S1/S4完全忽略；IMU缺帧不足100ms保持目标，超时停车等待恢复
************************************************************************
**/
static void line_follow_service10ms(AppState *state, bool imu_updated)
{
    state->line_bits = LineControl_FilterBits(
        BoardIO_LineBits(BOARD_LINE_SENSOR_COUNT));
    if (!state->line_control_running) return;

    if (!state->imu_ok || !state->imu_calibrated) {
        state->line_waiting_imu = true;
        state->line_imu_misses = 0U;
        return;
    }

    if (state->line_waiting_imu) {
        if (!imu_updated) return;
        state->line_waiting_imu = false;
        state->line_imu_misses = 0U;
        SpeedControl_Reset();
        YawControl_Reset();
        LineControl_ResumeMotion();
        Motor_ClearFault();
        Motor_Enable(true);
    } else if (!imu_updated) {
        if (state->line_imu_misses < 255U) state->line_imu_misses++;
        if (state->line_imu_misses < LINE_IMU_HOLD_CYCLES) {
            const float held_correction = state->line.correction_mm_s;
            const LineControlInput input = make_line_input(state);
            state->line = LineControl_Update(&input);
            state->line_bits = state->line.used_bits;
            if (state->line.stop_required ||
                (state->line.lap_complete &&
                 state->active == MODE_LINE_FAST)) {
                Motor_EmergencyStop();
                state->line_control_running = false;
                state->line_waiting_imu = false;
                return;
            }
            state->line.correction_mm_s = held_correction;
            state->line.left_target_mm_s =
                state->line.base_speed_mm_s - held_correction;
            state->line.right_target_mm_s =
                state->line.base_speed_mm_s + held_correction;
            apply_line_speed_targets(state);
            return;
        }
        Motor_EmergencyStop();
        state->line_waiting_imu = true;
        return;
    } else {
        state->line_imu_misses = 0U;
    }
    update_line_fast_progress(state);

    {
        const LineControlInput input = make_line_input(state);
        YawControlOutput yaw_output;
        state->line = LineControl_Update(&input);
        state->line_bits = state->line.used_bits;
        if (state->active == MODE_LINE_FAST &&
            state->line_fast_stop_reached) {
            state->line.lap_complete = true;
            state->line.lap_time_s = state->line.elapsed_s;
            state->line.state = LINE_CONTROL_LAP_COMPLETE;
            Motor_EmergencyStop();
            state->line_control_running = false;
            state->line_waiting_imu = false;
            return;
        }
        if (state->line.stop_required) {
            Motor_EmergencyStop();
            state->line_control_running = false;
            state->line_waiting_imu = false;
            return;
        }
        if (state->line.lap_complete && state->active == MODE_LINE_FAST) {
            Motor_EmergencyStop();
            state->line_control_running = false;
            state->line_waiting_imu = false;
            return;
        }
        yaw_output = YawControl_UpdateRate(
            state->line.yaw_rate_target_dps,
            state->imu.yaw_rate_dps,
            LINE_YAW_DIFFERENTIAL_RATIO * state->line.base_speed_mm_s,
            0.01f);
        state->line.yaw_rate_target_dps = yaw_output.rate_target;
        state->line.correction_mm_s = yaw_output.differential;
        state->line.left_target_mm_s =
            state->line.base_speed_mm_s - yaw_output.differential;
        state->line.right_target_mm_s =
            state->line.base_speed_mm_s + yaw_output.differential;
        apply_line_speed_targets(state);
    }
}

/**
************************************************************************
* @brief      执行 PID 调试模式的一次 10 ms 控制
* @param      state：应用层共享状态
* @retval     void
* @details    运行直线航向保持或定角转向，并由速度环生成电机命令
************************************************************************
**/
static void pid_tune_service10ms(AppState *state)
{
    float left_target;
    float right_target;
    SpeedControlOutput speed_output;
    YawControlOutput yaw_output;

    if (state->pid_screen == PID_TUNE_SELECT || !state->pid_control_running) {
        state->pid_speed_output = 0.0f;
        state->pid_yaw_rate_target = 0.0f;
        state->pid_yaw_diff_output = 0.0f;
        return;
    }

    if (state->pid_screen == PID_TUNE_SPEED) {
        float actual_yaw = state->imu.yaw_deg - state->pid_yaw_origin;
        yaw_output = YawControl_UpdateStraight((float)state->pid_speed_target,
            actual_yaw, state->imu.yaw_rate_dps, 0.01f);
        state->pid_yaw_rate_target = yaw_output.rate_target;
        state->pid_yaw_diff_output = yaw_output.differential;
        left_target = (float)state->pid_speed_target - state->pid_yaw_diff_output;
        right_target = (float)state->pid_speed_target + state->pid_yaw_diff_output;
    } else {
        float actual_yaw = state->imu.yaw_deg - state->pid_yaw_origin;
        yaw_output = YawControl_UpdateTurn(state->pid_yaw_target, actual_yaw,
            state->imu.yaw_rate_dps, 0.01f);
        state->pid_yaw_rate_target = yaw_output.rate_target;
        state->pid_yaw_diff_output = yaw_output.differential;
        left_target = -state->pid_yaw_diff_output;
        right_target = state->pid_yaw_diff_output;
    }

    speed_output = SpeedControl_Update(left_target, right_target,
        state->chassis.left_mm_s, state->chassis.right_mm_s, 0.01f);
    state->pid_speed_output = 0.5f * (speed_output.left + speed_output.right);
    Motor_SetTarget((int16_t)speed_output.left, (int16_t)speed_output.right);
}

/**
************************************************************************
* @brief      执行整车一次10ms闭环控制调度
* @param      state：应用层共享状态
* @param      left_delta：本周期左编码器增量
* @param      right_delta：本周期右编码器增量
* @retval     void
* @details    依次更新底盘反馈、IMU样本，再调度当前模式的非阻塞控制器
************************************************************************
**/
void AppControl_Service10ms(AppState *state, int32_t left_delta,
                            int32_t right_delta)
{
    bool imu_updated = false;
    bool q4_active = state->running &&
                     (state->active == MODE_Q4_BALANCE ||
                      state->active == MODE_Q5_BALANCE ||
                      state->active == MODE_Q6_BALANCE);
    uint32_t q4_start_us = 0U;

    if (q4_active) {
        q4_start_us = Timebase_Micros();
    }
    Chassis_Update10ms(left_delta, right_delta);
    state->chassis = Chassis_GetState();
    if (state->running &&
        (state->active == MODE_IMU || state->active == MODE_PID_TUNE ||
         state->active == MODE_LINE_FAST ||
         state->active == MODE_LINE_BALANCE ||
         state->active == MODE_PENDULUM_FF ||
         state->active == MODE_Q4_BALANCE ||
         state->active == MODE_Q5_BALANCE ||
         state->active == MODE_Q6_BALANCE) &&
        state->imu_ok) {
        imu_updated = ICM42688_Read(&state->imu);
    }
    if (state->running && state->active == MODE_IMU && imu_updated) {
        Telemetry_SendImu(&state->imu);
    }
    if (state->running && state->active == MODE_SPEED_LOOP) {
        SpeedControlOutput output = SpeedControl_Update(
            state->speed_target, state->speed_target,
            state->chassis.left_mm_s, state->chassis.right_mm_s, 0.01f);
        Motor_SetTarget((int16_t)output.left, (int16_t)output.right);
    } else if (state->running &&
               (state->active == MODE_LINE_FAST ||
                state->active == MODE_LINE_BALANCE)) {
        line_follow_service10ms(state, imu_updated);
        if (state->active == MODE_LINE_FAST) {
            AppQ2Fast_Service10ms(state);
        }
        if (++state->line_telemetry_divider >= 4U) {
            state->line_telemetry_divider = 0U;
            send_line_justfloat(state);
        }
    } else if (state->running && state->active == MODE_PID_TUNE) {
        if (state->pid_screen != PID_TUNE_SELECT && state->pid_control_running) {
            if (imu_updated) state->pid_imu_misses = 0U;
            else if (state->pid_imu_misses < 255U) state->pid_imu_misses++;
            if (state->pid_imu_misses >= 20U) {
                Motor_EmergencyStop();
                state->pid_control_running = false;
                OLED_ClearPage(3U);
                OLED_Puts(3U, 0U, "IMU TIMEOUT");
            }
        }
        pid_tune_service10ms(state);
        if (state->pid_screen != PID_TUNE_SELECT &&
            ++state->pid_telemetry_divider >= 4U) {
            state->pid_telemetry_divider = 0U;
            send_pid_justfloat(state);
        }
    } else if (state->running && state->active == MODE_PENDULUM_FF) {
        AppPendulumTest_Service10ms(state, imu_updated);
    } else if (state->running && state->active == MODE_BALL_TEST) {
        AppBallTest_Service10ms(state);
    } else if (state->running &&
               (state->active == MODE_Q4_BALANCE ||
                state->active == MODE_Q5_BALANCE ||
                state->active == MODE_Q6_BALANCE)) {
        AppQ4Balance_Service10ms(state, imu_updated);
    }
    Motor_Service10ms(left_delta, right_delta);
    if (q4_active) {
        uint32_t elapsed_us =
            (uint32_t)(Timebase_Micros() - q4_start_us);
        if (elapsed_us > state->q4_control_exec_max_us) {
            state->q4_control_exec_max_us = elapsed_us;
        }
        if (elapsed_us > 10000U &&
            state->q4_control_overrun_count < UINT32_MAX) {
            state->q4_control_overrun_count++;
        }
    }
}
