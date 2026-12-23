#include "app_q4_balance.h"

#include "board_config.h"
#include "board_io.h"
#include "line_control.h"
#include "motor.h"
#include "pendulum_feedforward.h"
#include "pendulum_lut.h"
#include "speed_control.h"
#include "telemetry.h"
#include "uart_link.h"
#include "vision_protocol.h"
#include "x42_stepper.h"
#include "yaw_control.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#define Q4_FAULT_NONE       (0U)
#define Q4_FAULT_VISION     (1U)
#define Q4_FAULT_IMU        (2U)
#define Q4_FAULT_LINE       (3U)
#define Q4_FAULT_X42        (4U)
#define Q4_GRAVITY_MM_S2    (9806.65f)
#define Q4_CONTROL_DT_S     (0.01f)

/**
************************************************************************
* @brief      将浮点数限制在指定上下界
* @param      value：待限制数值
* @param      low：允许的最小值
* @param      high：允许的最大值
* @retval     限制后的数值
* @details    用于速度规划进度、角度和差速输出的确定性限幅
************************************************************************
**/
static float clamp_float(float value, float low, float high)
{
    if (value < low) return low;
    if (value > high) return high;
    return value;
}

/**
************************************************************************
* @brief      计算浮点数绝对值
* @param      value：输入数值
* @retval     输入数值的非负绝对值
* @details    避免在状态判据中重复展开正负判断
************************************************************************
**/
static float abs_float(float value)
{
    return value >= 0.0f ? value : -value;
}

/**
************************************************************************
* @brief      生成起止速度与加速度均连续的五次S曲线
* @param      progress：归一化进度，0表示起点，1表示终点
* @retval     0至1之间的平滑进度
* @details    使用10t^3-15t^4+6t^5降低启动和故障停车时的加速度冲击
************************************************************************
**/
static float smoother_step(float progress)
{
    float t = clamp_float(progress, 0.0f, 1.0f);
    float t2 = t * t;
    float t3 = t2 * t;
    return t3 * (10.0f + t * (-15.0f + 6.0f * t));
}

/**
************************************************************************
* @brief      计算第四问当前小球位置目标
* @param      state：应用层共享状态
* @retval     当前视觉位置目标，中心为0，单位为视觉坐标
* @details    Q4 / Q5 加速前后按配置平滑回中，Q6 使用采样目标
************************************************************************
**/
static float q4_ball_target_x(const AppState *state)
{
    float progress;

    if (state != NULL && state->active == MODE_Q6_BALANCE &&
        state->q6_target_valid) {
        return (float)state->q6_target_x;
    }
    if (state == NULL ||
        state->q4_stage == Q4_STAGE_CENTERING ||
        state->q4_stage == Q4_STAGE_READY ||
        state->q4_stage == Q4_STAGE_COUNTDOWN ||
        state->q4_stage == Q4_STAGE_ACCEL) {
        return BOARD_Q4_START_BALL_TARGET_X;
    }
    if (state->q4_elapsed_ms <= BOARD_Q4_START_RAMP_MS) {
        return BOARD_Q4_START_BALL_TARGET_X;
    }
    progress =
        (float)(state->q4_elapsed_ms - BOARD_Q4_START_RAMP_MS) /
        (float)BOARD_Q4_BALL_TARGET_RETURN_MS;
    return BOARD_Q4_START_BALL_TARGET_X *
        (1.0f - smoother_step(progress));
}

/**
************************************************************************
* @brief      计算第四问相对A点的左右编码器平均累计里程
* @param      state：应用层共享状态
* @retval     左右轮相对启动位置的平均绝对里程，单位mm
* @details    使用平均值降低循迹差速对A至B中心线里程估计的影响
************************************************************************
**/
static float travelled_distance_mm(const AppState *state)
{
    float left = state->chassis.left_distance_mm -
                 state->q4_start_left_distance_mm;
    float right = state->chassis.right_distance_mm -
                  state->q4_start_right_distance_mm;
    return 0.5f * (abs_float(left) + abs_float(right));
}

/**
************************************************************************
* @brief      计算底盘当前左右轮平均前向速度
* @param      state：应用层共享状态
* @retval     左右轮平均速度，单位mm/s
* @details    用于OLED、遥测和停车完成判据
************************************************************************
**/
static float average_speed_mm_s(const AppState *state)
{
    return 0.5f *
        (state->chassis.left_mm_s + state->chassis.right_mm_s);
}

/**
************************************************************************
* @brief      将复合水管角度量化到0.1度并转换为0.01度整数
* @param      angle_deg：前馈与视觉反馈相加后的目标角度
* @retval     限制在机械安全范围内的目标角度，单位0.01度
* @details    X42执行层只接收0.1度网格，最终再次限制在正负5度
************************************************************************
**/
static int16_t quantize_pipe_angle(float angle_deg)
{
    int32_t cdeg;

    angle_deg = clamp_float(
        angle_deg,
        -BOARD_Q4_TOTAL_MAX_ANGLE_DEG,
        BOARD_Q4_TOTAL_MAX_ANGLE_DEG);
    cdeg = angle_deg >= 0.0f ?
        (int32_t)(angle_deg * 100.0f + 0.5f) :
        (int32_t)(angle_deg * 100.0f - 0.5f);
    if (cdeg >= 0) {
        cdeg = ((cdeg + 5) / 10) * 10;
    } else {
        cdeg = ((cdeg - 5) / 10) * 10;
    }
    if (cdeg < BOARD_PENDULUM_MIN_CDEG) {
        cdeg = BOARD_PENDULUM_MIN_CDEG;
    }
    if (cdeg > BOARD_PENDULUM_MAX_CDEG) {
        cdeg = BOARD_PENDULUM_MAX_CDEG;
    }
    return (int16_t)cdeg;
}

/**
************************************************************************
* @brief      请求X42运动到指定水管角度
* @param      state：应用层共享状态
* @param      target_cdeg：目标水管角度，单位0.01度
* @retval     true表示已经到位或请求已接受，false表示忙、无效或不可达
* @details    经摆杆LUT换算为脉冲位置，函数本身不等待执行完成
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
    if (X42Stepper_IsBusy() ||
        !X42Stepper_MoveTo(target_pulses)) {
        return false;
    }
    state->x42_target_cdeg = target_cdeg;
    return true;
}

/**
************************************************************************
* @brief      判断第四问当前是否属于底盘运动阶段
* @param      stage：第四问状态机阶段
* @retval     true表示需要生成底盘速度，false表示底盘应保持停车
* @details    正常启动、恒速通过B和受控故障停车属于运动阶段
************************************************************************
**/
static bool stage_is_moving(Q4BalanceStage stage)
{
    return stage == Q4_STAGE_ACCEL ||
           stage == Q4_STAGE_CRUISE ||
           stage == Q4_STAGE_FAULT_STOP;
}

/**
************************************************************************
* @brief      判断自动居中与启动条件是否同时满足
* @param      state：应用层共享状态
* @retval     true表示可以累计READY稳定时间，false表示仍需等待
* @details    检查视觉新鲜度、球位置速度、水管角度、IMU、X42和中心循迹线
************************************************************************
**/
static bool ready_conditions_met(const AppState *state)
{
    float target_x = q4_ball_target_x(state);
    float tolerance_x = state->active == MODE_Q6_BALANCE ?
        BOARD_Q6_READY_TOLERANCE_X : BOARD_Q4_CENTER_TOLERANCE_X;
    float maximum_speed = state->active == MODE_Q6_BALANCE ?
        BOARD_Q6_READY_MAX_SPEED_UNIT_S :
        BOARD_Q4_CENTER_MAX_SPEED_UNIT_S;
    bool pipe_ready = state->active == MODE_Q6_BALANCE ||
        (state->q4_pipe_target_cdeg >=
             -BOARD_Q4_CENTER_MAX_ANGLE_CDEG &&
         state->q4_pipe_target_cdeg <=
             BOARD_Q4_CENTER_MAX_ANGLE_CDEG);

    return state->q4_have_sequence &&
           state->q4_lost_ms < BOARD_Q4_VISION_LOST_MS &&
           state->imu_ok &&
           state->imu_calibrated &&
           state->q4_imu_misses < BOARD_Q4_IMU_TIMEOUT_CYCLES &&
           state->x42_angle_valid &&
           !X42Stepper_IsBusy() &&
           LineControl_TrackingVisible(
               BoardIO_LineBits(BOARD_LINE_SENSOR_COUNT)) &&
           (float)state->q4_actual_x >=
               target_x - tolerance_x &&
           (float)state->q4_actual_x <=
               target_x + tolerance_x &&
           state->q4_ball_control.filtered_velocity_unit_s >=
               -maximum_speed &&
           state->q4_ball_control.filtered_velocity_unit_s <=
               maximum_speed &&
           pipe_ready;
}

/**
************************************************************************
* @brief      进入第四问受控故障停车阶段
* @param      state：应用层共享状态
* @param      fault_code：视觉、IMU、循迹或X42故障编号
* @retval     void
* @details    锁存当前计划速度作为S曲线起点，避免重复故障重启停车曲线
************************************************************************
**/
static void enter_fault_stop(AppState *state, uint8_t fault_code)
{
    if (state->q4_stage == Q4_STAGE_FAULT_STOP ||
        state->q4_stage == Q4_STAGE_FAULT) {
        return;
    }
    state->q4_fault_code = fault_code;
    state->q4_fault_start_speed_mm_s =
        state->q4_planned_speed_mm_s;
    if (state->q4_fault_start_speed_mm_s <
        BOARD_Q4_STOP_SPEED_MM_S) {
        state->q4_fault_start_speed_mm_s =
            abs_float(average_speed_mm_s(state));
    }
    state->q4_stop_elapsed_ms = 0U;
    state->q4_stage = Q4_STAGE_FAULT_STOP;
}

/**
************************************************************************
* @brief      开始第四问A至B运动并清空本次计时和里程原点
* @param      state：应用层共享状态
* @retval     void
* @details    启动BALANCE循迹档案、速度环和航向角速度环，比赛时间从本函数开始
************************************************************************
**/
static void begin_motion(AppState *state)
{
    state->q4_stage = Q4_STAGE_ACCEL;
    state->q4_elapsed_ms = 0U;
    state->q4_stop_elapsed_ms = 0U;
    state->q4_distance_mm = 0.0f;
    state->q4_pass_time_s = 0.0f;
    state->q4_passed_b = false;
    state->q4_planned_speed_mm_s = 0.0f;
    state->q4_previous_speed_mm_s = 0.0f;
    state->q4_planned_accel_mm_s2 = 0.0f;
    state->q4_last_yaw_differential_mm_s = 0.0f;
    state->q4_motor_left_command = 0.0f;
    state->q4_motor_right_command = 0.0f;
    state->q4_start_left_distance_mm =
        state->chassis.left_distance_mm;
    state->q4_start_right_distance_mm =
        state->chassis.right_distance_mm;
    state->q4_yaw_origin_deg = state->imu.yaw_deg;
    state->q4_yaw_progress_deg = 0.0f;
    state->line_control_running = true;
    state->line_waiting_imu = false;
    state->line_imu_misses = 0U;
    LineControl_Start(LINE_PROFILE_BALANCE);
    SpeedControl_Reset();
    YawControl_Reset();
    PendulumFeedforward_Reset(&state->pendulum_feedforward);
    PendulumFeedforward_AddBiasSample(
        &state->pendulum_feedforward, 0.0f);
    (void)PendulumFeedforward_FinishBias(
        &state->pendulum_feedforward);
    Motor_ClearFault();
    Motor_Enable(true);
}

/**
************************************************************************
* @brief      更新第四问视觉样本和小球位置反馈角
* @param      state：应用层共享状态
* @retval     true表示本周期处理了一帧新的有效位置，false表示没有新帧
* @details    只在序号变化时更新BallControl，视觉丢失计时由10ms周期独立推进
************************************************************************
**/
static bool update_ball_feedback(AppState *state)
{
    VisionSample sample = {0};
    BallControlOutput output;
    bool received = VisionProtocol_GetSample(
        &state->vision, &sample);
    uint16_t frame_interval_ms;
    float dt_s;

    if (state->q4_frame_elapsed_ms <= UINT16_MAX - 10U) {
        state->q4_frame_elapsed_ms =
            (uint16_t)(state->q4_frame_elapsed_ms + 10U);
    }
    if (received && sample.valid &&
        (!state->q4_have_sequence ||
         sample.sequence != state->q4_last_sequence)) {
        frame_interval_ms = state->q4_frame_elapsed_ms;
        dt_s = (float)frame_interval_ms * 0.001f;
        dt_s = clamp_float(dt_s, 0.01f, 0.50f);
        state->q4_frame_elapsed_ms = 0U;
        state->q4_lost_ms = 0U;
        state->q4_have_sequence = true;
        state->q4_last_sequence = sample.sequence;
        state->q4_actual_x = sample.x;
        output = BallControl_Update(
            &state->q4_ball_control, q4_ball_target_x(state),
            (float)state->q4_actual_x, dt_s);
        state->q4_feedback_angle_deg =
            output.target_angle_deg;
        state->q4_ball_escape_active =
            output.escape_active;
        state->q4_ball_jammed = output.escape_jammed;
        state->q4_ball_settled = output.settled_active;
        return true;
    }
    if (state->q4_lost_ms <= UINT16_MAX - 10U) {
        state->q4_lost_ms =
            (uint16_t)(state->q4_lost_ms + 10U);
    }
    return false;
}

/**
************************************************************************
* @brief      根据阶段、时间和里程生成第四问启动或故障停车速度
* @param      state：应用层共享状态
* @retval     void
* @details    启动阶段使用2秒S曲线；进入匀速后速度由BAL SPEED巡线输出接管，通过B只锁存时间
************************************************************************
**/
static void update_motion_profile(AppState *state)
{
    float progress;
    float speed = 0.0f;

    if (state->q4_stage == Q4_STAGE_ACCEL) {
        progress = (float)state->q4_elapsed_ms /
                   (float)BOARD_Q4_START_RAMP_MS;
        speed = BOARD_Q4_CRUISE_SPEED_MM_S *
                smoother_step(progress);
        if (state->q4_elapsed_ms >= BOARD_Q4_START_RAMP_MS) {
            state->q4_stage = Q4_STAGE_CRUISE;
            speed = BOARD_Q4_CRUISE_SPEED_MM_S;
        }
    } else if (state->q4_stage == Q4_STAGE_CRUISE) {
        speed = state->q4_planned_speed_mm_s;
        if (!state->q4_passed_b &&
            state->active == MODE_Q4_BALANCE &&
            state->q4_distance_mm >= BOARD_Q4_PASS_B_MM) {
            state->q4_passed_b = true;
            state->q4_pass_time_s =
                (float)state->q4_elapsed_ms * 0.001f;
        } else if (!state->q4_passed_b &&
                   (state->active == MODE_Q5_BALANCE ||
                    state->active == MODE_Q6_BALANCE) &&
                   state->q4_yaw_progress_deg >=
                       BOARD_Q5_LAP_MIN_YAW_DEG) {
            state->q4_passed_b = true;
            state->q4_pass_time_s =
                (float)state->q4_elapsed_ms * 0.001f;
        }
    }
    if (state->q4_stage == Q4_STAGE_FAULT_STOP) {
        progress = (float)state->q4_stop_elapsed_ms /
                   (float)BOARD_Q4_FAULT_STOP_MS;
        speed = state->q4_fault_start_speed_mm_s *
                (1.0f - smoother_step(progress));
        if (state->q4_stop_elapsed_ms <= UINT16_MAX - 10U) {
            state->q4_stop_elapsed_ms =
                (uint16_t)(state->q4_stop_elapsed_ms + 10U);
        }
    }

    state->q4_planned_speed_mm_s = clamp_float(
        speed, 0.0f, BOARD_Q4_CRUISE_SPEED_MM_S);
}

/**
************************************************************************
* @brief      根据最终底盘基准速度更新第四问计划加速度
* @param      state：应用层共享状态
* @retval     void
* @details    在BAL SPEED弯道降速或失线重捕速度接管后计算差分，使滚球前馈补偿真实下发的速度变化
************************************************************************
**/
static void update_planned_acceleration(AppState *state)
{
    state->q4_planned_accel_mm_s2 =
        (state->q4_planned_speed_mm_s -
         state->q4_previous_speed_mm_s) / Q4_CONTROL_DT_S;
    state->q4_previous_speed_mm_s =
        state->q4_planned_speed_mm_s;
}

/**
************************************************************************
* @brief      执行第四问灰度外环、角速度内环和编码器速度环
* @param      state：应用层共享状态
* @param      imu_updated：本周期是否获得新的有效IMU样本
* @retval     void
* @details    软启动后采用BAL SPEED的弯道降速；短暂IMU缺帧仍推进灰度状态并保持最后差速
************************************************************************
**/
static void update_line_and_motors(AppState *state, bool imu_updated)
{
    float differential = state->q4_last_yaw_differential_mm_s;
    bool can_update_line =
        state->q4_fault_code != Q4_FAULT_IMU &&
        state->q4_fault_code != Q4_FAULT_LINE;

    state->line_bits = LineControl_FilterBits(
        BoardIO_LineBits(BOARD_LINE_SENSOR_COUNT));
    if (can_update_line) {
        const LineControlInput input = {
            .bits = state->line_bits,
            .left_distance_mm = state->chassis.left_distance_mm,
            .right_distance_mm = state->chassis.right_distance_mm,
            .straight_speed_mm_s =
                BOARD_Q4_CRUISE_SPEED_MM_S,
            .speed_limit_mm_s = 0.0f,
            .yaw_rate_gain = 0.0f,
            .dt_s = Q4_CONTROL_DT_S,
            .finish_enabled = false
        };
        YawControlOutput yaw_output;

        state->line = LineControl_Update(&input);
        state->line_bits = state->line.used_bits;
        if (state->line.stop_required) {
            enter_fault_stop(state, Q4_FAULT_LINE);
            can_update_line = false;
        } else {
            if (state->q4_stage == Q4_STAGE_CRUISE) {
                state->q4_planned_speed_mm_s = clamp_float(
                    state->line.base_speed_mm_s,
                    0.0f,
                    BOARD_Q4_CRUISE_SPEED_MM_S);
            }
            if (imu_updated) {
                yaw_output = YawControl_UpdateRate(
                    state->line.yaw_rate_target_dps,
                    state->imu.yaw_rate_dps,
                    BOARD_Q4_YAW_DIFFERENTIAL_RATIO *
                        state->q4_planned_speed_mm_s,
                    Q4_CONTROL_DT_S);
                differential = yaw_output.differential;
                state->q4_last_yaw_differential_mm_s =
                    differential;
                state->line.yaw_rate_target_dps =
                    yaw_output.rate_target;
            }
        }
    }
    if (!can_update_line) {
        if (!imu_updated &&
            state->q4_fault_code == Q4_FAULT_NONE) {
            differential =
                state->q4_last_yaw_differential_mm_s;
        } else {
            float ratio = state->q4_fault_start_speed_mm_s >
                BOARD_Q4_STOP_SPEED_MM_S ?
                state->q4_planned_speed_mm_s /
                state->q4_fault_start_speed_mm_s : 0.0f;
            differential =
                state->q4_last_yaw_differential_mm_s *
                clamp_float(ratio, 0.0f, 1.0f);
        }
    }

    state->line.base_speed_mm_s =
        state->q4_planned_speed_mm_s;
    state->line.correction_mm_s = differential;
    state->line.left_target_mm_s =
        state->q4_planned_speed_mm_s - differential;
    state->line.right_target_mm_s =
        state->q4_planned_speed_mm_s + differential;
    {
        SpeedControlOutput speed_output = SpeedControl_Update(
            state->line.left_target_mm_s,
            state->line.right_target_mm_s,
            state->chassis.left_mm_s,
            state->chassis.right_mm_s,
            Q4_CONTROL_DT_S);
        state->q4_motor_left_command = speed_output.left;
        state->q4_motor_right_command = speed_output.right;
        Motor_SetTarget(
            (int16_t)state->q4_motor_left_command,
            (int16_t)state->q4_motor_right_command);
    }
}

/**
************************************************************************
* @brief      更新第四问计划加速度前馈与视觉反馈复合水管角
* @param      state：应用层共享状态
* @retval     void
* @details    使用板级配置增益计算计划加速度前馈并叠加独立中心反馈，复合总角仍限正负5度
************************************************************************
**/
static void update_pipe_control(AppState *state)
{
    float total_angle;
    float level_bias_deg = 0.0f;
    bool moving = stage_is_moving(state->q4_stage);

    if (moving) {
        state->q4_feedforward_angle_deg =
            PendulumFeedforward_Update(
                &state->pendulum_feedforward,
                BOARD_Q4_FEEDFORWARD_SIGN *
                    state->q4_planned_accel_mm_s2 /
                    Q4_GRAVITY_MM_S2,
                Q4_CONTROL_DT_S,
                BOARD_Q4_FEEDFORWARD_GAIN,
                BOARD_Q4_FEEDFORWARD_MAX_ANGLE_DEG);
    } else {
        state->q4_feedforward_angle_deg = 0.0f;
    }
    if (state->q4_stage == Q4_STAGE_FAULT &&
        state->q4_fault_code != Q4_FAULT_NONE) {
        state->q4_feedback_angle_deg = 0.0f;
    }
    level_bias_deg =
        (float)state->balance_level_bias_cdeg * 0.01f;
    total_angle = level_bias_deg +
        state->q4_feedforward_angle_deg +
        state->q4_feedback_angle_deg;
    state->q4_pipe_target_cdeg =
        quantize_pipe_angle(total_angle);
    if (state->q4_pipe_target_cdeg !=
        state->x42_target_cdeg) {
        (void)command_pipe_angle(
            state, state->q4_pipe_target_cdeg);
    }
}

/**
************************************************************************
* @brief      将第六问应用状态转换为遥测阶段码
* @param      state：应用层共享状态
* @retval     0等待采样，1采样，2稳定控制，3就绪，4加速，5巡航，6完成，7故障停车，8故障
* @details    独立阶段码补充Q4基础阶段，使Dashboard可区分Q6采样前后的流程
************************************************************************
**/
static float q6_telemetry_phase(const AppState *state)
{
    if (!state->q6_target_valid) {
        return state->q6_capture_active ? 1.0f : 0.0f;
    }
    if (state->q4_passed_b) {
        return 6.0f;
    }
    switch (state->q4_stage) {
        case Q4_STAGE_CENTERING: return 2.0f;
        case Q4_STAGE_READY: return 3.0f;
        case Q4_STAGE_ACCEL: return 4.0f;
        case Q4_STAGE_CRUISE: return 5.0f;
        case Q4_STAGE_FAULT_STOP: return 7.0f;
        case Q4_STAGE_FAULT: return 8.0f;
        default: return 2.0f;
    }
}

/**
************************************************************************
* @brief      发送 Q4 / Q5 的 23 路遥测，Q6 额外发送 4 路
* @param      state：应用层共享状态
* @retval     void
* @details    在控制状态后追加10ms执行峰值、超期、IMU缺帧和无线串口丢弃字节计数
************************************************************************
**/
static void send_q4_telemetry(const AppState *state)
{
    const Q4BalanceTelemetry telemetry = {
        .stage_code = (float)state->q4_stage,
        .distance_mm = state->q4_distance_mm,
        .planned_speed_mm_s =
            state->q4_planned_speed_mm_s,
        .actual_speed_mm_s = average_speed_mm_s(state),
        .planned_accel_mm_s2 =
            state->q4_planned_accel_mm_s2,
        .imu_accel_g =
            BOARD_PENDULUM_FF_ACCEL_SIGN *
            state->imu.accel_y_g,
        .ball_x = (float)state->q4_actual_x,
        .ball_velocity_unit_s =
            state->q4_ball_control.filtered_velocity_unit_s,
        .feedforward_angle_deg =
            state->q4_feedforward_angle_deg,
        .feedback_angle_deg =
            state->q4_feedback_angle_deg,
        .pipe_target_deg =
            (float)state->q4_pipe_target_cdeg * 0.01f,
        .elapsed_s = state->q4_passed_b ?
            state->q4_pass_time_s :
            (float)state->q4_elapsed_ms * 0.001f,
        .control_exec_max_us =
            (float)state->q4_control_exec_max_us,
        .control_overrun_count =
            (float)state->q4_control_overrun_count,
        .imu_miss_count =
            (float)state->q4_imu_miss_total,
        .uart_tx_dropped_bytes =
            (float)(UartLink_TxDropped(UART_LINK_RADIO) -
                    state->q4_uart_tx_drop_baseline),
        .line_bits = (float)state->line_bits,
        .line_error = state->line.error,
        .line_correction_mm_s = state->line.correction_mm_s,
        .target_yaw_rate_dps = state->line.yaw_rate_target_dps,
        .actual_yaw_rate_dps = state->imu.yaw_rate_dps,
        .left_speed_mm_s = state->chassis.left_mm_s,
        .right_speed_mm_s = state->chassis.right_mm_s
    };
    if (state->active == MODE_Q6_BALANCE) {
        const Q6BalanceTelemetry q6_telemetry = {
            .balance = telemetry,
            .q6_phase_code = q6_telemetry_phase(state),
            .target_x = state->q6_target_valid ?
                (float)state->q6_target_x : 0.0f,
            .error = state->q6_target_valid ?
                (float)(state->q6_target_x - state->q4_actual_x) : 0.0f,
            .level_bias_deg =
                (float)state->balance_level_bias_cdeg * 0.01f
        };
        Telemetry_SendQ6Balance(&q6_telemetry);
    } else {
        Telemetry_SendQ4Balance(&telemetry);
    }
}

/**
************************************************************************
* @brief      清空第六问当前位置采样窗口
* @param      state：应用层共享状态
* @retval     void
* @details    保留“正在采样”状态，只清除时间、样本数、和值及极值
************************************************************************
**/
static void reset_q6_capture_window(AppState *state)
{
    state->q6_capture_elapsed_ms = 0U;
    state->q6_capture_sample_count = 0U;
    state->q6_capture_sum_x = 0;
    state->q6_capture_min_x = 0;
    state->q6_capture_max_x = 0;
}

/**
************************************************************************
* @brief      执行第六问0.5秒静止位置采样
* @param      state：应用层共享状态
* @retval     void
* @details    只累计新鲜且序号变化的视觉帧；位置跨度过大或视觉中断时重新计时
************************************************************************
**/
static void service_q6_capture10ms(AppState *state)
{
    VisionSample sample = {0};
    bool received = VisionProtocol_GetSample(&state->vision, &sample);

    if (!state->q6_capture_active) {
        return;
    }
    if (!received || !sample.fresh || !sample.valid) {
        reset_q6_capture_window(state);
        return;
    }
    state->q4_actual_x = sample.x;
    if (sample.sequence != state->q6_capture_last_sequence) {
        state->q6_capture_last_sequence = sample.sequence;
        if (state->q6_capture_sample_count == 0U) {
            state->q6_capture_min_x = sample.x;
            state->q6_capture_max_x = sample.x;
        } else {
            if (sample.x < state->q6_capture_min_x) {
                state->q6_capture_min_x = sample.x;
            }
            if (sample.x > state->q6_capture_max_x) {
                state->q6_capture_max_x = sample.x;
            }
            if ((int32_t)state->q6_capture_max_x -
                    (int32_t)state->q6_capture_min_x >
                BOARD_Q6_CAPTURE_MAX_SPAN_X) {
                reset_q6_capture_window(state);
                state->q6_capture_min_x = sample.x;
                state->q6_capture_max_x = sample.x;
            }
        }
        state->q6_capture_sum_x += sample.x;
        if (state->q6_capture_sample_count < UINT16_MAX) {
            state->q6_capture_sample_count++;
        }
    }
    if (state->q6_capture_elapsed_ms <= UINT16_MAX - 10U) {
        state->q6_capture_elapsed_ms =
            (uint16_t)(state->q6_capture_elapsed_ms + 10U);
    }
    if (state->q6_capture_elapsed_ms >= BOARD_Q6_CAPTURE_TIME_MS &&
        state->q6_capture_sample_count >= BOARD_Q6_CAPTURE_MIN_SAMPLES) {
        int32_t divisor = (int32_t)state->q6_capture_sample_count;
        int32_t rounded_sum = state->q6_capture_sum_x >= 0 ?
            state->q6_capture_sum_x + divisor / 2 :
            state->q6_capture_sum_x - divisor / 2;

        state->q6_target_x = (int16_t)(rounded_sum / divisor);
        state->q6_target_valid = true;
        state->q6_capture_active = false;
        state->q4_actual_x = state->q6_target_x;
        state->q4_ready_ms = 0U;
        state->q4_lost_ms = 0U;
        state->q4_frame_elapsed_ms = 10U;
        state->q4_last_sequence = 0U;
        state->q4_have_sequence = false;
        state->q4_feedback_angle_deg = 0.0f;
        state->q4_pipe_target_cdeg = state->balance_level_bias_cdeg;
        state->q4_stage = Q4_STAGE_CENTERING;
        BallControl_Reset(&state->q4_ball_control);
    }
}

/**
************************************************************************
* @brief      初始化H题第四问A至B平衡行驶模式
* @param      state：应用层共享状态
* @retval     void
* @details    底盘保持停车，Q4 / Q5 先收敛到起步目标，Q6 等待采样，发车前检查传感器就绪状态
************************************************************************
**/
void AppQ4Balance_Enter(AppState *state)
{
    if (state == NULL) {
        return;
    }
    Motor_EmergencyStop();
    BallControl_Reset(&state->q4_ball_control);
    PendulumFeedforward_Reset(&state->pendulum_feedforward);
    state->line_control_running = false;
    state->q4_stage = Q4_STAGE_CENTERING;
    state->q4_fault_code = Q4_FAULT_NONE;
    state->q4_telemetry_divider = 0U;
    state->q4_imu_misses = 0U;
    state->q4_ready_ms = 0U;
    state->q4_countdown_ms = 0U;
    state->q4_elapsed_ms = 0U;
    state->q4_stop_elapsed_ms = 0U;
    state->q4_lost_ms = 0U;
    state->q4_frame_elapsed_ms = 10U;
    state->q4_last_sequence = 0U;
    state->q4_control_exec_max_us = 0U;
    state->q4_control_overrun_count = 0U;
    state->q4_imu_miss_total = 0U;
    state->q4_uart_tx_drop_baseline =
        UartLink_TxDropped(UART_LINK_RADIO);
    state->q4_have_sequence = false;
    state->q4_passed_b = false;
    state->q4_ball_escape_active = false;
    state->q4_ball_jammed = false;
    state->q4_ball_settled = false;
    state->balance_level_bias_cdeg = 0;
    state->q4_actual_x = 0;
    state->q4_pipe_target_cdeg =
        BOARD_PENDULUM_LEVEL_CDEG;
    state->q4_distance_mm = 0.0f;
    state->q4_pass_time_s = 0.0f;
    state->q4_planned_speed_mm_s = 0.0f;
    state->q4_previous_speed_mm_s = 0.0f;
    state->q4_planned_accel_mm_s2 = 0.0f;
    state->q4_feedforward_angle_deg = 0.0f;
    state->q4_feedback_angle_deg = 0.0f;
    state->q4_fault_start_speed_mm_s = 0.0f;
    state->q4_last_yaw_differential_mm_s = 0.0f;
    state->q4_motor_left_command = 0.0f;
    state->q4_motor_right_command = 0.0f;
    state->q4_yaw_origin_deg = state->imu.yaw_deg;
    state->q4_yaw_progress_deg = 0.0f;
    if (state->active == MODE_Q6_BALANCE) {
        state->q6_capture_active = false;
        state->q6_target_valid = false;
        state->q6_capture_last_sequence = 0U;
        state->q6_target_x = 0;
        reset_q6_capture_window(state);
    }
    if (!X42Stepper_SetMotionProfile(
            BOARD_X42_BALL_START_FREQUENCY_HZ,
            BOARD_X42_BALL_CRUISE_FREQUENCY_HZ,
            BOARD_X42_BALL_ACCEL_HZ_PER_MS)) {
        state->q4_fault_code = Q4_FAULT_X42;
        state->q4_stage = Q4_STAGE_FAULT;
    }
}

/**
************************************************************************
* @brief      Q4 / Q5 / Q6 就绪后立即开始计时并启动底盘
* @param      state：应用层共享状态
* @retval     true 表示已启动，false 表示条件未就绪
* @details    发车前再次检查就绪条件，通过后直接进入加速阶段
************************************************************************
**/
bool AppQ4Balance_RequestStart(AppState *state)
{
    if (state == NULL ||
        state->q4_stage != Q4_STAGE_READY ||
        !ready_conditions_met(state)) {
        return false;
    }
    begin_motion(state);
    return true;
}

/**
************************************************************************
* @brief      请求第六问采集当前位置作为钢球平衡目标
* @param      state：应用层共享状态
* @retval     true表示已开始采样，false表示模式或硬件条件不允许
* @details    第一次确认后连续采集0.5秒；视觉中断或钢球明显移动会自动重置采样窗口
************************************************************************
**/
bool AppQ4Balance_RequestQ6Capture(AppState *state)
{
    VisionSample sample = {0};
    bool received;

    if (state == NULL || state->active != MODE_Q6_BALANCE ||
        state->q6_capture_active || state->q6_target_valid ||
        state->pendulum_level_pending || !state->x42_angle_valid ||
        X42Stepper_IsBusy()) {
        return false;
    }
    received = VisionProtocol_GetSample(&state->vision, &sample);
    if (!received || !sample.fresh || !sample.valid) {
        return false;
    }
    reset_q6_capture_window(state);
    state->q6_capture_last_sequence =
        (uint16_t)(sample.sequence - 1U);
    state->q6_capture_active = true;
    return true;
}

/**
************************************************************************
* @brief      调整第四至第六问弯曲水管的机械水平基准
* @param      state：应用层共享状态
* @param      delta_cdeg：本次增量，单位0.01度
* @retval     true表示偏置已更新，false表示当前阶段禁止调整
* @details    Q4/Q5在启动前有效，Q6在首次确认采样前有效；由10ms服务非阻塞下发
************************************************************************
**/
bool AppQ4Balance_AdjustLevelBias(
    AppState *state, int16_t delta_cdeg)
{
    int32_t target_cdeg;
    bool adjustment_allowed;

    if (state == NULL || state->pendulum_level_pending) {
        return false;
    }
    adjustment_allowed =
        ((state->active == MODE_Q4_BALANCE ||
          state->active == MODE_Q5_BALANCE) &&
         (state->q4_stage == Q4_STAGE_CENTERING ||
          state->q4_stage == Q4_STAGE_READY)) ||
        (state->active == MODE_Q6_BALANCE &&
         !state->q6_capture_active && !state->q6_target_valid);
    if (!adjustment_allowed) {
        return false;
    }
    target_cdeg =
        (int32_t)state->balance_level_bias_cdeg + delta_cdeg;
    if (target_cdeg < BOARD_BALANCE_LEVEL_BIAS_MIN_CDEG) {
        target_cdeg = BOARD_BALANCE_LEVEL_BIAS_MIN_CDEG;
    }
    if (target_cdeg > BOARD_BALANCE_LEVEL_BIAS_MAX_CDEG) {
        target_cdeg = BOARD_BALANCE_LEVEL_BIAS_MAX_CDEG;
    }
    if (target_cdeg == state->balance_level_bias_cdeg) {
        return false;
    }
    state->balance_level_bias_cdeg = (int16_t)target_cdeg;
    return true;
}

/**
************************************************************************
* @brief      执行一次第四问10ms非阻塞复合控制
* @param      state：应用层共享状态
* @param      imu_updated：本周期是否获得新的有效IMU样本
* @retval     void
* @details    组合循迹、速度规划、计划加速度前馈、视觉滚球反馈和故障平滑停车
************************************************************************
**/
void AppQ4Balance_Service10ms(AppState *state, bool imu_updated)
{
    bool moving;

    if (state == NULL) {
        return;
    }
    if (state->active == MODE_Q6_BALANCE &&
        !state->q6_target_valid) {
        Motor_EmergencyStop();
        service_q6_capture10ms(state);
        state->line_bits = LineControl_FilterBits(
            BoardIO_LineBits(BOARD_LINE_SENSOR_COUNT));
        update_pipe_control(state);
        if (++state->q4_telemetry_divider >= 4U) {
            state->q4_telemetry_divider = 0U;
            send_q4_telemetry(state);
        }
        return;
    }
    (void)update_ball_feedback(state);
    if (imu_updated) {
        state->q4_imu_misses = 0U;
    } else if (state->q4_imu_misses < UINT8_MAX) {
        state->q4_imu_misses++;
    }
    if (!imu_updated && state->q4_imu_miss_total < UINT32_MAX) {
        state->q4_imu_miss_total++;
    }
    state->line_bits = LineControl_FilterBits(
        BoardIO_LineBits(BOARD_LINE_SENSOR_COUNT));

    if (state->q4_stage == Q4_STAGE_CENTERING ||
        state->q4_stage == Q4_STAGE_READY) {
        Motor_EmergencyStop();
        if (ready_conditions_met(state)) {
            if (state->q4_ready_ms <= UINT16_MAX - 10U) {
                state->q4_ready_ms =
                    (uint16_t)(state->q4_ready_ms + 10U);
            }
            uint16_t ready_settle_ms =
                state->active == MODE_Q6_BALANCE ?
                    BOARD_Q6_READY_SETTLE_MS :
                    BOARD_Q4_CENTER_SETTLE_MS;
            if (state->q4_ready_ms >= ready_settle_ms) {
                state->q4_ready_ms = ready_settle_ms;
                state->q4_stage = Q4_STAGE_READY;
            }
        } else {
            state->q4_ready_ms = 0U;
            state->q4_stage = Q4_STAGE_CENTERING;
        }
    }

    moving = stage_is_moving(state->q4_stage);
    if (moving) {
        if (state->q4_elapsed_ms <= UINT16_MAX - 10U) {
            state->q4_elapsed_ms =
                (uint16_t)(state->q4_elapsed_ms + 10U);
        }
        state->q4_distance_mm =
            travelled_distance_mm(state);
        if (imu_updated) {
            state->q4_yaw_progress_deg =
                state->imu.yaw_deg - state->q4_yaw_origin_deg;
        }
        if (state->q4_lost_ms >=
            BOARD_Q4_VISION_LOST_MS) {
            enter_fault_stop(state, Q4_FAULT_VISION);
        }
        if (state->q4_imu_misses >=
            BOARD_Q4_IMU_TIMEOUT_CYCLES) {
            enter_fault_stop(state, Q4_FAULT_IMU);
        }
        if (!state->x42_angle_valid) {
            enter_fault_stop(state, Q4_FAULT_X42);
        }
        update_motion_profile(state);
        update_line_and_motors(state, imu_updated);
        update_planned_acceleration(state);
        if (state->q4_stage == Q4_STAGE_FAULT_STOP &&
             state->q4_stop_elapsed_ms >=
                BOARD_Q4_FAULT_STOP_MS) {
            if (abs_float(average_speed_mm_s(state)) <=
                BOARD_Q4_STOP_SPEED_MM_S) {
                Motor_EmergencyStop();
                state->line_control_running = false;
                state->q4_planned_speed_mm_s = 0.0f;
                state->q4_planned_accel_mm_s2 = 0.0f;
                state->q4_motor_left_command = 0.0f;
                state->q4_motor_right_command = 0.0f;
                state->q4_stage = Q4_STAGE_FAULT;
                state->q4_feedback_angle_deg = 0.0f;
            }
        }
    }

    update_pipe_control(state);
    if (++state->q4_telemetry_divider >= 4U) {
        state->q4_telemetry_divider = 0U;
        send_q4_telemetry(state);
    }
}
