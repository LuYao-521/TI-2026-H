#include "app_ball_test.h"

#include "app_pendulum_test.h"
#include "board_config.h"
#include "motor.h"
#include "oled.h"
#include "pendulum_lut.h"
#include "telemetry.h"
#include "vision_protocol.h"
#include "x42_stepper.h"

#include <stddef.h>

#define APP_BALL_Q3_ZERO_STEP_CDEG  (10)
#define APP_BALL_Q3_ZERO_LIMIT_CDEG (100)

static int16_t g_ball_q3_zero_bias_cdeg;

/**
************************************************************************
* @brief      计算有符号整数的绝对值
* @param      value：待处理整数
* @retval     value的非负绝对值
* @details    输入来自int16视觉坐标差，使用int32避免负边界溢出
************************************************************************
**/
static int32_t abs_i32(int32_t value)
{
    return value < 0 ? -value : value;
}

/**
************************************************************************
* @brief      叠加第三问的单车机械零点和负端静态平衡角补偿
* @param      state：应用层共享状态
* @param      angle_deg：滚球控制器生成的动态水管目标角
* @retval     叠加Q3目标位置偏置后的水管目标角，单位为度
* @details    全阶段叠加READY界面调整的机械零点；目标切换为X=-50后再叠加负端补偿，且不影响其他题控制器
************************************************************************
**/
static float apply_q3_balance_bias(const AppState *state,
                                   float angle_deg)
{
    angle_deg += (float)g_ball_q3_zero_bias_cdeg * 0.01f;
    if (state != NULL &&
        state->ball_target_x == BOARD_BALL_Q3_NEGATIVE_X) {
        angle_deg += BOARD_BALL_Q3_NEGATIVE_BALANCE_BIAS_DEG;
    }
    return angle_deg;
}

/**
************************************************************************
* @brief      检查第三问是否满足确认键启动条件
* @param      state：应用层共享状态
* @param      sample：可选的视觉样本输出指针
* @retval     true表示水管已就绪且小球位于中心允许范围，false表示尚未就绪
* @details    只读取状态与最新视觉快照，不启动执行器、不清零计时且不产生阻塞
************************************************************************
**/
static bool ball_test_ready(const AppState *state,
                            VisionSample *sample)
{
    VisionSample current = {0};
    bool received;

    if (state == NULL || state->ball_control_running ||
        state->ball_stage != BALL_TEST_IDLE) {
        return false;
    }
    received = VisionProtocol_GetSample(&state->vision, &current);
    if (sample != NULL) {
        *sample = current;
    }
    return state->x42_angle_valid &&
           !state->pendulum_level_pending &&
           !X42Stepper_IsBusy() &&
           state->x42_target_cdeg == g_ball_q3_zero_bias_cdeg &&
           received && current.fresh &&
           current.valid &&
           abs_i32(current.x) <= BOARD_BALL_Q3_START_TOLERANCE_X;
}

/**
************************************************************************
* @brief      将浮点水管角度四舍五入并量化到0.1度
* @param      angle_deg：控制器生成的目标水管角度
* @retval     量化后的目标角度，单位0.01度
* @details    最终结果再次限制在机械安全范围-5度到+5度
************************************************************************
**/
static int16_t quantize_pipe_angle(float angle_deg)
{
    int32_t cdeg = angle_deg >= 0.0f ?
        (int32_t)(angle_deg * 100.0f + 0.5f) :
        (int32_t)(angle_deg * 100.0f - 0.5f);

    if (cdeg >= 0) {
        cdeg = ((cdeg + 5) / 10) * 10;
    } else {
        cdeg = ((cdeg - 5) / 10) * 10;
    }
    if (cdeg > BOARD_PENDULUM_MAX_CDEG) {
        cdeg = BOARD_PENDULUM_MAX_CDEG;
    } else if (cdeg < BOARD_PENDULUM_MIN_CDEG) {
        cdeg = BOARD_PENDULUM_MIN_CDEG;
    }
    return (int16_t)cdeg;
}

/**
************************************************************************
* @brief      异步请求X42S运动到指定水管角度
* @param      state：应用层共享状态
* @param      target_cdeg：目标水管角度，单位0.01度
* @retval     true表示目标已接受或已经到位，false表示忙或转换失败
* @details    使用摆杆LUT转换脉冲位置，函数不等待步进电机运动完成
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
    if (!X42Stepper_Retarget(target_pulses)) {
        return false;
    }
    state->x42_target_cdeg = target_cdeg;
    return true;
}

/**
************************************************************************
* @brief      将第三问状态和控制量发送为八通道JustFloat帧
* @param      state：应用层共享状态
* @retval     void
* @details    通道为阶段、目标X、实际X、误差、X速度、水管角、时间和结果码
************************************************************************
**/
static void send_ball_telemetry(const AppState *state)
{
    float result_code = 0.0f;
    const BallControlTelemetry telemetry = {
        .stage_code = (float)state->ball_stage,
        .target_x = (float)state->ball_target_x,
        .actual_x = (float)state->ball_actual_x,
        .error = state->ball_control.error,
        .velocity_unit_s =
            state->ball_control.filtered_velocity_unit_s,
        .pipe_target_deg =
            (float)state->ball_pipe_target_cdeg * 0.01f,
        .elapsed_s = (float)state->ball_elapsed_ms * 0.001f,
        .result_code = 0.0f
    };
    BallControlTelemetry frame = telemetry;

    if (state->ball_stage == BALL_TEST_COMPLETE) {
        result_code = state->ball_timeout ? 2.0f : 1.0f;
    } else if (state->ball_stage == BALL_TEST_VISION_FAULT) {
        result_code = 3.0f;
    } else if (state->ball_timeout) {
        result_code = 2.0f;
    }
    frame.result_code = result_code;
    Telemetry_SendBallControl(&frame);
}

/**
************************************************************************
* @brief      把第三问流程置为视觉故障并请求水管回水平
* @param      state：应用层共享状态
* @retval     void
* @details    连续500ms未收到有效球位置时停止计时和位置控制，但底盘继续保持急停
************************************************************************
**/
static void enter_vision_fault(AppState *state)
{
    state->ball_control_running = false;
    state->ball_stage = BALL_TEST_VISION_FAULT;
    state->ball_target_x = 0;
    state->ball_pipe_target_cdeg = g_ball_q3_zero_bias_cdeg;
    X42Stepper_Stop();
    (void)X42Stepper_SetMotionProfile(
        BOARD_X42_START_FREQUENCY_HZ,
        BOARD_X42_CRUISE_FREQUENCY_HZ,
        BOARD_X42_ACCEL_HZ_PER_MS);
    (void)command_pipe_angle(
        state, g_ball_q3_zero_bias_cdeg);
}

/**
************************************************************************
* @brief      根据当前目标更新第三问到达和稳定判据
* @param      state：应用层共享状态
* @param      new_valid_frame：本周期是否收到一帧新的有效视觉位置
* @param      vision_fresh：当前有效视觉帧年龄是否小于协议新鲜阈值
* @param      frame_interval_ms：本帧与上一有效帧的时间间隔
* @retval     void
* @details    +5cm连续3帧命中后折返；-5cm稳定后锁存完成结果并继续闭环保持
************************************************************************
**/
static void update_test_progress(AppState *state,
                                 bool new_valid_frame,
                                 bool vision_fresh,
                                 uint16_t frame_interval_ms)
{
    float velocity = state->ball_control.filtered_velocity_unit_s;
    int32_t error =
        (int32_t)state->ball_target_x - (int32_t)state->ball_actual_x;
    bool inside = abs_i32(error) <=
                  BOARD_BALL_Q3_REACH_TOLERANCE_X;
    bool speed_stable =
        velocity >= -BOARD_BALL_Q3_SETTLE_MAX_SPEED_UNIT_S &&
        velocity <= BOARD_BALL_Q3_SETTLE_MAX_SPEED_UNIT_S;
    int32_t settle_reference_cdeg =
        (int32_t)g_ball_q3_zero_bias_cdeg +
        (BOARD_BALL_Q3_NEGATIVE_BALANCE_BIAS_DEG >= 0.0f ?
            (int32_t)(BOARD_BALL_Q3_NEGATIVE_BALANCE_BIAS_DEG *
                      100.0f + 0.5f) :
            (int32_t)(BOARD_BALL_Q3_NEGATIVE_BALANCE_BIAS_DEG *
                      100.0f - 0.5f));
    bool angle_stable =
        abs_i32((int32_t)state->ball_pipe_target_cdeg -
                settle_reference_cdeg) <=
        BOARD_BALL_Q3_SETTLE_MAX_ANGLE_CDEG;

    if (state->ball_stage == BALL_TEST_TO_POSITIVE &&
        new_valid_frame) {
        if (inside) {
            if (state->ball_positive_frames < UINT8_MAX) {
                state->ball_positive_frames++;
            }
        } else {
            state->ball_positive_frames = 0U;
        }
        if (state->ball_positive_frames >=
            BOARD_BALL_Q3_POSITIVE_FRAMES) {
            state->ball_target_x = BOARD_BALL_Q3_NEGATIVE_X;
            state->ball_stage = BALL_TEST_TO_NEGATIVE;
            state->ball_settle_ms = 0U;
        }
        return;
    }

    if (state->ball_stage == BALL_TEST_TO_NEGATIVE && inside) {
        state->ball_stage = BALL_TEST_SETTLING;
        state->ball_settle_ms = 0U;
        return;
    }
    if (state->ball_stage != BALL_TEST_SETTLING) {
        return;
    }
    if (!new_valid_frame) {
        return;
    }
    if (!inside || !vision_fresh) {
        state->ball_settle_ms = 0U;
        state->ball_stage = BALL_TEST_TO_NEGATIVE;
        return;
    }
    if (!speed_stable || !angle_stable) {
        state->ball_settle_ms = 0U;
        return;
    }
    if (frame_interval_ms > 100U) {
        frame_interval_ms = 100U;
    }
    if (state->ball_settle_ms <=
        UINT16_MAX - frame_interval_ms) {
        state->ball_settle_ms =
            (uint16_t)(state->ball_settle_ms +
                       frame_interval_ms);
    }
    if (state->ball_settle_ms >= BOARD_BALL_Q3_SETTLE_MS) {
        state->ball_settle_ms = BOARD_BALL_Q3_SETTLE_MS;
        state->ball_stage = BALL_TEST_COMPLETE;
    }
}

/**
************************************************************************
* @brief      初始化H题第三问静止滚球模式
* @param      state：应用层共享状态
* @retval     void
* @details    强制停止底盘、复位视觉位置控制器并异步请求水管回到水平位置
************************************************************************
**/
void AppBallTest_Enter(AppState *state)
{
    if (state == NULL) {
        return;
    }
    Motor_EmergencyStop();
    BallControl_Reset(&state->ball_control);
    state->ball_control_running = false;
    state->ball_timeout = false;
    state->ball_have_sequence = false;
    state->ball_positive_frames = 0U;
    state->ball_telemetry_divider = 0U;
    state->ball_elapsed_ms = 0U;
    state->ball_settle_ms = 0U;
    state->ball_lost_ms = 0U;
    state->ball_frame_elapsed_ms = 0U;
    state->ball_target_x = 0;
    state->ball_actual_x = 0;
    g_ball_q3_zero_bias_cdeg = BOARD_PENDULUM_LEVEL_CDEG;
    state->ball_pipe_target_cdeg = g_ball_q3_zero_bias_cdeg;
    state->ball_stage = BALL_TEST_IDLE;
    AppPendulumTest_RequestLevel(state);
    OLED_Puts(1U, 0U, "0 > +5 > -5 CM");
    OLED_Puts(2U, 0U, "PLACE BALL O");
    OLED_Puts(6U, 0U, "UP/DN ZERO OK GO");
    OLED_Puts(7U, 0U, "BACK E-STOP");
}

/**
************************************************************************
* @brief      请求启动H题第三问滚球流程
* @param      state：应用层共享状态
* @retval     true表示本次确认键边沿已启动流程，false表示当前条件不允许启动
* @details    启动成功的同一调用内清零计时并切换到TO +5；运行中、完成或故障状态下重复请求均无效
************************************************************************
**/
bool AppBallTest_RequestStart(AppState *state)
{
    VisionSample sample = {0};
    bool received;

    if (state == NULL || state->ball_control_running ||
        state->ball_stage != BALL_TEST_IDLE) {
        return false;
    }
    received = VisionProtocol_GetSample(&state->vision, &sample);
    if (!state->x42_angle_valid || state->pendulum_level_pending ||
        X42Stepper_IsBusy() || !received || !sample.fresh ||
        !sample.valid ||
        abs_i32(sample.x) > BOARD_BALL_Q3_START_TOLERANCE_X) {
        (void)OLED_QueueLine(5U,
            !state->x42_angle_valid ? "X42 ANGLE FAIL" :
            state->pendulum_level_pending || X42Stepper_IsBusy() ?
                "WAIT PIPE LEVEL" :
            !received || !sample.fresh ? "VISION TIMEOUT" :
            !sample.valid ? "BALL LOST" : "PLACE BALL O");
        return false;
    }

    if (!X42Stepper_SetMotionProfile(
            BOARD_X42_BALL_START_FREQUENCY_HZ,
            BOARD_X42_BALL_CRUISE_FREQUENCY_HZ,
            BOARD_X42_BALL_ACCEL_HZ_PER_MS)) {
        (void)OLED_QueueLine(5U, "X42 PROFILE ERR");
        return false;
    }
    Motor_EmergencyStop();
    BallControl_Reset(&state->ball_control);
    state->ball_control_running = true;
    state->ball_timeout = false;
    state->ball_have_sequence = false;
    state->ball_positive_frames = 0U;
    state->ball_elapsed_ms = 0U;
    state->ball_settle_ms = 0U;
    state->ball_lost_ms = 0U;
    state->ball_frame_elapsed_ms = 10U;
    state->ball_last_sequence = sample.sequence;
    state->ball_target_x = BOARD_BALL_Q3_POSITIVE_X;
    state->ball_actual_x = sample.x;
    state->ball_pipe_target_cdeg = g_ball_q3_zero_bias_cdeg;
    state->ball_stage = BALL_TEST_TO_POSITIVE;
    return true;
}

/**
************************************************************************
* @brief      调整H题第三问的单车机械零点角
* @param      state：应用层共享状态
* @param      step：调整步数，正数升高、负数降低，每步0.1度
* @retval     true表示新零点已接受，false表示正在运行、执行器未就绪或参数无效
* @details    仅READY阶段允许调整并立即异步移动水管，最终范围限制为-1.0度到+1.0度
************************************************************************
**/
bool AppBallTest_AdjustZero(AppState *state, int8_t step)
{
    int32_t requested_cdeg;

    if (state == NULL || step == 0 || state->ball_control_running ||
        state->ball_stage != BALL_TEST_IDLE ||
        !state->x42_angle_valid || state->pendulum_level_pending) {
        return false;
    }
    requested_cdeg = (int32_t)g_ball_q3_zero_bias_cdeg +
        (int32_t)step * APP_BALL_Q3_ZERO_STEP_CDEG;
    if (requested_cdeg > APP_BALL_Q3_ZERO_LIMIT_CDEG) {
        requested_cdeg = APP_BALL_Q3_ZERO_LIMIT_CDEG;
    } else if (requested_cdeg < -APP_BALL_Q3_ZERO_LIMIT_CDEG) {
        requested_cdeg = -APP_BALL_Q3_ZERO_LIMIT_CDEG;
    }
    if (requested_cdeg == g_ball_q3_zero_bias_cdeg) {
        return true;
    }
    if (!command_pipe_angle(state, (int16_t)requested_cdeg)) {
        return false;
    }
    g_ball_q3_zero_bias_cdeg = (int16_t)requested_cdeg;
    state->ball_pipe_target_cdeg = g_ball_q3_zero_bias_cdeg;
    return true;
}

/**
************************************************************************
* @brief      安全退出H题第三问滚球模式
* @param      state：应用层共享状态
* @retval     void
* @details    停止滚球闭环和步进脉冲，恢复普通运动参数并异步请求水管回到水平位置
************************************************************************
**/
void AppBallTest_Shutdown(AppState *state)
{
    if (state == NULL) {
        return;
    }
    state->ball_control_running = false;
    state->ball_stage = BALL_TEST_IDLE;
    state->ball_target_x = 0;
    state->ball_pipe_target_cdeg = BOARD_PENDULUM_LEVEL_CDEG;
    X42Stepper_Stop();
    (void)X42Stepper_SetMotionProfile(
        BOARD_X42_START_FREQUENCY_HZ,
        BOARD_X42_CRUISE_FREQUENCY_HZ,
        BOARD_X42_ACCEL_HZ_PER_MS);
    AppPendulumTest_RequestLevel(state);
}

/**
************************************************************************
* @brief      获取H题第三问供统一OLED使用的状态快照
* @param      state：应用层共享状态
* @param      status：状态快照输出指针
* @retval     true表示成功获取，false表示参数无效
* @details    TIMEOUT优先于普通运动阶段，VISION FAULT优先于TIMEOUT；完成和超时后的时间均保持锁存
************************************************************************
**/
bool AppBallTest_GetStatus(const AppState *state,
                           AppBallTestStatus *status)
{
    if (state == NULL || status == NULL) {
        return false;
    }

    if (state->ball_stage == BALL_TEST_VISION_FAULT) {
        status->phase = APP_BALL_TEST_VISION_FAULT;
    } else if (state->ball_timeout) {
        status->phase = APP_BALL_TEST_TIMEOUT;
    } else {
        switch (state->ball_stage) {
        case BALL_TEST_TO_POSITIVE:
            status->phase = APP_BALL_TEST_TO_POSITIVE;
            break;
        case BALL_TEST_TO_NEGATIVE:
            status->phase = APP_BALL_TEST_TO_NEGATIVE;
            break;
        case BALL_TEST_SETTLING:
            status->phase = APP_BALL_TEST_SETTLING;
            break;
        case BALL_TEST_COMPLETE:
            status->phase = APP_BALL_TEST_FINISHED;
            break;
        case BALL_TEST_IDLE:
        default:
            status->phase = APP_BALL_TEST_READY;
            break;
        }
    }
    status->ready_to_start = ball_test_ready(state, NULL);
    status->running = state->ball_control_running;
    status->target_x = state->ball_target_x;
    status->actual_x = state->ball_actual_x;
    status->zero_bias_cdeg = g_ball_q3_zero_bias_cdeg;
    status->elapsed_ms = state->ball_elapsed_ms;
    return true;
}

/**
************************************************************************
* @brief      启动或停止H题第三问滚球流程
* @param      state：应用层共享状态
* @param      running：true启动0到+5cm再到-5cm流程，false停止并回水平
* @retval     void
* @details    启动前检查视觉有效、钢球位于中心±1cm、X42角度有效且执行器空闲
************************************************************************
**/
void AppBallTest_SetRunning(AppState *state, bool running)
{
    if (state == NULL) {
        return;
    }
    if (!running) {
        AppBallTest_Shutdown(state);
        return;
    }
    (void)AppBallTest_RequestStart(state);
}

/**
************************************************************************
* @brief      执行一次H题第三问的10ms非阻塞控制
* @param      state：应用层共享状态
* @retval     void
* @details    仅在收到新视觉帧时更新位置PD，完赛后继续以-50为目标闭环保持
************************************************************************
**/
void AppBallTest_Service10ms(AppState *state)
{
    VisionSample sample = {0};
    BallControlOutput output;
    bool received;
    bool new_valid_frame = false;
    float dt_s;
    uint16_t frame_interval_ms = 0U;

    if (state == NULL) {
        return;
    }
    Motor_EmergencyStop();
    received = VisionProtocol_GetSample(&state->vision, &sample);
    if (received && sample.valid) {
        state->ball_actual_x = sample.x;
    }
    if (++state->ball_telemetry_divider >= 4U) {
        state->ball_telemetry_divider = 0U;
        send_ball_telemetry(state);
    }
    if (!state->ball_control_running) {
        return;
    }

    if (state->ball_stage != BALL_TEST_COMPLETE &&
        !state->ball_timeout) {
        if (state->ball_elapsed_ms < BOARD_BALL_Q3_TIMEOUT_MS) {
            uint16_t remaining_ms = (uint16_t)(
                BOARD_BALL_Q3_TIMEOUT_MS -
                state->ball_elapsed_ms);
            state->ball_elapsed_ms = (uint16_t)(
                state->ball_elapsed_ms +
                (remaining_ms < 10U ? remaining_ms : 10U));
        }
    }
    if (state->ball_frame_elapsed_ms <= UINT16_MAX - 10U) {
        state->ball_frame_elapsed_ms =
            (uint16_t)(state->ball_frame_elapsed_ms + 10U);
    }

    if (received && sample.valid &&
        (!state->ball_have_sequence ||
         sample.sequence != state->ball_last_sequence)) {
        frame_interval_ms = state->ball_frame_elapsed_ms;
        dt_s = (float)frame_interval_ms * 0.001f;
        if (dt_s < 0.01f) {
            dt_s = 0.01f;
        } else if (dt_s > 0.50f) {
            dt_s = 0.50f;
        }
        state->ball_frame_elapsed_ms = 0U;
        state->ball_lost_ms = 0U;
        state->ball_have_sequence = true;
        state->ball_last_sequence = sample.sequence;
        state->ball_actual_x = sample.x;
        output = BallControl_Update(
            &state->ball_control,
            (float)state->ball_target_x,
            (float)state->ball_actual_x,
            dt_s);
        state->ball_pipe_target_cdeg = quantize_pipe_angle(
            apply_q3_balance_bias(
                state, output.target_angle_deg));
        new_valid_frame = true;
    } else if (state->ball_lost_ms <= UINT16_MAX - 10U) {
        state->ball_lost_ms =
            (uint16_t)(state->ball_lost_ms + 10U);
    }

    if (state->ball_lost_ms >= BOARD_BALL_Q3_VISION_LOST_MS) {
        enter_vision_fault(state);
        return;
    }
    if (!state->ball_timeout) {
        update_test_progress(
            state, new_valid_frame,
            received && sample.valid && sample.fresh,
            frame_interval_ms);
        if (state->ball_stage != BALL_TEST_COMPLETE &&
            state->ball_elapsed_ms >= BOARD_BALL_Q3_TIMEOUT_MS) {
            state->ball_timeout = true;
            state->ball_stage = BALL_TEST_TO_NEGATIVE;
            state->ball_target_x = BOARD_BALL_Q3_NEGATIVE_X;
            state->ball_settle_ms = 0U;
        }
    }

    if (state->ball_pipe_target_cdeg !=
        state->x42_target_cdeg) {
        (void)command_pipe_angle(
            state, state->ball_pipe_target_cdeg);
    }
}
