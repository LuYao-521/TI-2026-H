#include "app_display.h"
#include "app_ball_test.h"
#include "app_q2_fast.h"
#include "board_config.h"
#include "board_io.h"
#include "encoder.h"
#include "oled.h"
#include "pendulum_lut.h"
#include "telemetry.h"
#include "uart_link.h"
#include "vision_protocol.h"
#include "x42_feedback.h"
#include "x42_stepper.h"

/**
************************************************************************
* @brief      将浮点角度转换为带四舍五入的百分之一度整数
* @param      angle_deg：待转换角度，单位 °
* @retval     角度乘以 100 后的有符号整数
* @details    OLED 和文本遥测统一使用整数，避免在 M0+ 上引入 printf 浮点格式化
************************************************************************
**/
static int32_t angle_to_cdeg(float angle_deg)
{
    float scaled = angle_deg * 100.0f;

    return scaled >= 0.0f ?
        (int32_t)(scaled + 0.5f) : (int32_t)(scaled - 0.5f);
}

/**
************************************************************************
* @brief      获取加速度前馈测试阶段的 OLED 文本
* @param      stage：当前测试阶段
* @retval     指向只读阶段名称的字符串
* @details    阶段名称与 JustFloat 第一通道的数值状态码一一对应
************************************************************************
**/
static const char *pendulum_stage_name(PendulumTestStage stage)
{
    switch (stage) {
        case PENDULUM_TEST_IDLE: return "IDLE";
        case PENDULUM_TEST_ZERO: return "ZERO AX";
        case PENDULUM_TEST_ACCEL: return "ACCEL";
        case PENDULUM_TEST_CRUISE: return "CRUISE";
        case PENDULUM_TEST_DECEL: return "DECEL";
        case PENDULUM_TEST_COMPLETE: return "COMPLETE";
        case PENDULUM_TEST_FAULT: return "FAULT";
        default: return "UNKNOWN";
    }
}

/**
************************************************************************
* @brief      获取H题第三问滚球阶段对应的OLED文本
* @param      state：应用层共享状态
* @retval     指向只读阶段名称字符串
* @details    超过5秒但仍继续控制时优先显示TIMEOUT，完成后区分按时和超时完成
************************************************************************
**/
static const char *ball_stage_name(AppBallTestPhase phase)
{
    switch (phase) {
        case APP_BALL_TEST_READY: return "READY";
        case APP_BALL_TEST_TO_POSITIVE: return "MOVE TO +5CM";
        case APP_BALL_TEST_TO_NEGATIVE: return "MOVE TO -5CM";
        case APP_BALL_TEST_SETTLING: return "SETTLE -5CM";
        case APP_BALL_TEST_FINISHED: return "FINISHED";
        case APP_BALL_TEST_TIMEOUT: return "TIMEOUT";
        case APP_BALL_TEST_VISION_FAULT: return "VISION FAULT";
        default: return "UNKNOWN";
    }
}

/**
************************************************************************
* @brief      获取 H 题第四问当前阶段对应的 OLED 文本
* @param      state：应用层共享状态
* @retval     指向只读阶段或故障名称字符串
* @details    正常阶段直接映射状态机，故障阶段进一步区分视觉、IMU、循迹和 X42
************************************************************************
**/
static const char *q4_stage_name(const AppState *state)
{
    if (state->q4_passed_b &&
        state->q4_stage != Q4_STAGE_FAULT_STOP &&
        state->q4_stage != Q4_STAGE_FAULT) {
        return (state->active == MODE_Q5_BALANCE ||
                state->active == MODE_Q6_BALANCE) ?
            "FINISH PASS A" : "PASSED B";
    }
    if (state->q4_stage == Q4_STAGE_ACCEL ||
        state->q4_stage == Q4_STAGE_CRUISE) {
        uint16_t limit_ms =
            (state->active == MODE_Q5_BALANCE ||
             state->active == MODE_Q6_BALANCE) ?
            BOARD_Q5_TIME_LIMIT_MS : BOARD_Q4_TIME_LIMIT_MS;
        if (state->q4_elapsed_ms > limit_ms) return "TIMEOUT";
    }
    switch (state->q4_stage) {
        case Q4_STAGE_CENTERING:
            return state->active == MODE_Q6_BALANCE ?
                "HOLD TARGET" : "AUTO CENTER";
        case Q4_STAGE_READY: return "READY";
        case Q4_STAGE_COUNTDOWN: return "COUNTDOWN";
        case Q4_STAGE_ACCEL: return "ACCEL";
        case Q4_STAGE_CRUISE: return "CRUISE";
        case Q4_STAGE_DECEL_TO_B: return "DECEL TO B";
        case Q4_STAGE_POST_B_STOP: return "STOP BALANCE";
        case Q4_STAGE_HOLD: return "HOLD CENTER";
        case Q4_STAGE_FAULT_STOP: return "FAULT STOP";
        case Q4_STAGE_FAULT:
            switch (state->q4_fault_code) {
                case 1U: return "FAULT VISION";
                case 2U: return "FAULT IMU";
                case 3U: return "FAULT LINE";
                case 4U: return "FAULT X42";
                default: return "FAULT";
            }
        default: return "UNKNOWN";
    }
}

/**
************************************************************************
* @brief      通过无线串口发送一行 X42S 反馈诊断数据
* @param      sample：最近一次 X42S 反馈快照
* @retval     void
* @details    文本字段包含新鲜度、原始位置、电机相对角、帧数、错误和帧龄；
*             仅用于低速诊断，不占用 X42S 自身 UART1
************************************************************************
**/
static void send_x42_feedback(const X42FeedbackSample *sample)
{
    if (sample == NULL) {
        return;
    }
    UartLink_Puts(UART_LINK_RADIO, "X42,OK=");
    UartLink_PrintInt(UART_LINK_RADIO,
        (sample->valid && sample->fresh) ? 1 : 0);
    UartLink_Puts(UART_LINK_RADIO, ",RAW=");
    UartLink_PrintInt(UART_LINK_RADIO, sample->raw_position);
    UartLink_Puts(UART_LINK_RADIO, ",MOTOR_CDEG=");
    UartLink_PrintInt(UART_LINK_RADIO,
        angle_to_cdeg(sample->relative_motor_deg));
    UartLink_Puts(UART_LINK_RADIO, ",TX_QRY=");
    UartLink_PrintInt(UART_LINK_RADIO, (int32_t)sample->query_count);
    UartLink_Puts(UART_LINK_RADIO, ",RX_BYTE=");
    UartLink_PrintInt(UART_LINK_RADIO, (int32_t)sample->received_bytes);
    UartLink_Puts(UART_LINK_RADIO, ",FRAMES=");
    UartLink_PrintInt(UART_LINK_RADIO, (int32_t)sample->frame_count);
    UartLink_Puts(UART_LINK_RADIO, ",ERR=");
    UartLink_PrintInt(UART_LINK_RADIO, (int32_t)sample->error_count);
    UartLink_Puts(UART_LINK_RADIO, ",DROP=");
    UartLink_PrintInt(UART_LINK_RADIO, (int32_t)sample->dropped_bytes);
    UartLink_Puts(UART_LINK_RADIO, ",AGE=");
    UartLink_PrintInt(UART_LINK_RADIO,
        sample->age_ms == UINT32_MAX ? -1 : (int32_t)sample->age_ms);
    UartLink_Puts(UART_LINK_RADIO, "\r\n");
}

void AppDisplay_Service50ms(AppState *state)
{
    X42FeedbackSample x42_sample = {0};
    VisionSample vision_sample = {0};
    bool x42_received = X42Feedback_GetSample(&x42_sample);
    bool vision_received =
        VisionProtocol_GetSample(&state->vision, &vision_sample);

    if (!state->running) return;
    if (state->active == MODE_IMU) return;
    if (state->active == MODE_PID_TUNE && state->pid_screen != PID_TUNE_SELECT &&
        ++state->pid_gain_telemetry_divider >= 10U) {
        state->pid_gain_telemetry_divider = 0U;
        Telemetry_SendPidParams(&state->params);
    }
    if (state->active == MODE_SELF_TEST) {
        if (state->self_test_step < 10U) {
            BoardIO_LedSet(0U, (state->self_test_step & 1U) == 0U);
            BoardIO_LedSet(1U, (state->self_test_step & 1U) != 0U);
            BoardIO_BuzzerSet(state->self_test_step < 2U);
            state->self_test_step++;
        } else {
            BoardIO_LedSet(0U, false); BoardIO_LedSet(1U, false);
            BoardIO_BuzzerSet(false);
        }
    } else if ((state->active == MODE_X42_UART ||
                state->active == MODE_X42_TEST) &&
               ++state->telemetry_divider >= 2U) {
        state->telemetry_divider = 0U;
        send_x42_feedback(&x42_sample);
    } else if (state->active == MODE_WIRELESS && ++state->telemetry_divider >= 2U) {
        state->telemetry_divider = 0U;
        UartLink_Puts(UART_LINK_RADIO, "T,");
        UartLink_PrintInt(UART_LINK_RADIO, (int32_t)state->chassis.left_mm_s);
        UartLink_Puts(UART_LINK_RADIO, ",");
        UartLink_PrintInt(UART_LINK_RADIO, (int32_t)state->chassis.right_mm_s);
        UartLink_Puts(UART_LINK_RADIO, ",");
        UartLink_PrintInt(UART_LINK_RADIO, BoardIO_LineBits(BOARD_LINE_SENSOR_COUNT));
        UartLink_Puts(UART_LINK_RADIO, ",");
        UartLink_PrintInt(UART_LINK_RADIO, (int32_t)UartLink_Dropped(UART_LINK_RADIO));
        UartLink_Puts(UART_LINK_RADIO, "\r\n");
    }

    if (++state->oled_refresh_divider < 5U) return;
    state->oled_refresh_divider = 0U;
    if (!OLED_AsyncIdle()) return;

    if (state->active == MODE_PID_TUNE) {
        if (state->pid_screen == PID_TUNE_SELECT) return;
        if (state->pid_screen == PID_TUNE_SPEED) {
            (void)OLED_QueuePrintIntLine(1U, "KP X1000:",
                (int32_t)(state->params.speed_kp * 1000.0f));
            (void)OLED_QueuePrintIntLine(6U, "AVG MM/S:",
                (int32_t)(0.5f * (state->chassis.left_mm_s + state->chassis.right_mm_s)));
        } else {
            (void)OLED_QueuePrintIntLine(1U, "AKP X100:",
                (int32_t)(state->params.yaw_angle_kp * 100.0f));
            (void)OLED_QueuePrintIntLine(6U, "YAW DEG:",
                (int32_t)(state->imu.yaw_deg - state->pid_yaw_origin));
        }
        (void)OLED_QueuePrintIntLine(4U, "UART RX:",
            (int32_t)UartLink_Received(UART_LINK_RADIO));
        return;
    }

    switch (state->active) {
        case MODE_SELF_TEST:
            (void)OLED_QueueLine(2U, state->oled_ok ? "OLED OK" : "OLED FAIL");
            (void)OLED_QueueLine(3U, state->imu_ok ? "IMU 47 OK" : "IMU FAIL");
            (void)OLED_QueuePrintIntLine(4U, "WHO:", ICM42688_WhoAmI());
            (void)OLED_QueuePrintIntLine(5U, "LINE:",
                BoardIO_LineBits(BOARD_LINE_SENSOR_COUNT));
            (void)OLED_QueueLine(6U, "UP DN OK BACK");
            break;
        case MODE_MOTOR_ENCODER:
            (void)OLED_QueuePrintIntLine(2U, "DUTY:", state->manual_duty);
            (void)OLED_QueuePrintIntLine(3U, "LEFT:", Encoder_Left());
            (void)OLED_QueuePrintIntLine(4U, "RIGHT:", Encoder_Right());
            break;
        case MODE_SPEED_LOOP:
            (void)OLED_QueuePrintIntLine(2U, "SET:", state->speed_target);
            (void)OLED_QueuePrintIntLine(3U, "LMM:", (int32_t)state->chassis.left_mm_s);
            (void)OLED_QueuePrintIntLine(4U, "RMM:", (int32_t)state->chassis.right_mm_s);
            break;
        case MODE_LINE_FAST: {
            AppQ2FastView view = AppQ2Fast_GetView();
            const char *stage = "READY";
            if (view.stage == APP_Q2_FAST_RUNNING) stage = "RUN";
            else if (view.stage == APP_Q2_FAST_FINISHED) stage = "FINISH";
            else if (view.stage == APP_Q2_FAST_FAULT) stage = "FAULT";
            (void)OLED_QueueLine(1U, stage);
            (void)OLED_QueuePrintIntLine(2U, "TIME X10:",
                (int32_t)(view.elapsed_s * 10.0f));
            (void)OLED_QueuePrintIntLine(3U, "YAW DEG:",
                (int32_t)view.yaw_progress_deg);
            (void)OLED_QueuePrintIntLine(4U, "LINE:", view.line_bits);
            (void)OLED_QueueLine(5U,
                view.stage == APP_Q2_FAST_FAULT ?
                    (view.fault == APP_Q2_FAST_FAULT_IMU ? "FAULT IMU" :
                     view.fault == APP_Q2_FAST_FAULT_LINE ? "FAULT LINE" :
                     view.fault == APP_Q2_FAST_FAULT_MOTOR ? "FAULT MOTOR" :
                     "FAULT") :
                    (view.imu_ready ? "IMU OK" : "IMU WAIT"));
            (void)OLED_QueueLine(6U,
                view.line_ready ? "LINE OK" : "LINE WAIT");
            (void)OLED_QueueLine(7U,
                view.stage == APP_Q2_FAST_READY ?
                    (view.motor_ready ? "OK START" : "MOTOR FAULT") :
                    "BACK E-STOP");
            break;
        }
        case MODE_LINE_BALANCE:
            (void)OLED_QueuePrintIntLine(2U, "LINE:",
                state->line_bits);
            (void)OLED_QueuePrintIntLine(3U, "ERR X100:",
                (int32_t)(state->line.error * 100.0f));
            (void)OLED_QueuePrintIntLine(4U, "SPEED:",
                (int32_t)state->line.base_speed_mm_s);
            (void)OLED_QueuePrintIntLine(5U, "TIME X10:",
                (int32_t)(10.0f * (state->line.lap_complete ?
                    state->line.lap_time_s : state->line.elapsed_s)));
            (void)OLED_QueueLine(6U,
                state->line_waiting_imu ?
                    ((!state->imu_ok || !state->imu_calibrated) ?
                        "IMU NOT READY" : "WAIT IMU") :
                state->line_imu_misses > 0U ? "IMU HOLD 100MS" :
                state->line.stop_required ? "LINE LOST STOP" :
                state->line.lap_complete ? "LAP COMPLETE" : "TRACKING");
            (void)OLED_QueuePrintIntLine(7U, "YAW:",
                (int32_t)state->line_yaw_progress_deg);
            break;
        case MODE_PENDULUM_FF:
            (void)OLED_QueueLine(1U,
                pendulum_stage_name(state->pendulum_stage));
            (void)OLED_QueuePrintIntLine(2U, "TGT MM/S:",
                state->pendulum_speed_target_mm_s);
            (void)OLED_QueuePrintIntLine(3U, "ACT MM/S:",
                (int32_t)(0.5f * (state->chassis.left_mm_s +
                                  state->chassis.right_mm_s)));
            (void)OLED_QueuePrintIntLine(4U, "AY X1000:",
                (int32_t)(state->pendulum_feedforward.zeroed_accel_g *
                          1000.0f));
            (void)OLED_QueuePrintIntLine(5U, "FILT X1000:",
                (int32_t)(state->pendulum_feedforward.filtered_accel_g *
                          1000.0f));
            (void)OLED_QueuePrintIntLine(6U, "PIPE X100:",
                angle_to_cdeg(
                    state->pendulum_feedforward.target_angle_deg));
            (void)OLED_QueueLine(7U,
                state->pendulum_level_pending ? "RETURN LEVEL" :
                X42Stepper_IsBusy() ? "X42 MOVING" :
                state->pendulum_control_running ? "BACK E-STOP" :
                "OK START");
            break;
        case MODE_BALL_TEST: {
            AppBallTestStatus status;

            (void)AppBallTest_GetStatus(state, &status);
            (void)OLED_QueueLine(1U, ball_stage_name(status.phase));
            (void)OLED_QueuePrintIntLine(2U, "TARGET X:",
                status.target_x);
            (void)OLED_QueuePrintIntLine(3U, "ACTUAL X:",
                status.actual_x);
            (void)OLED_QueuePrintIntLine(4U, "ERROR:",
                status.target_x - status.actual_x);
            (void)OLED_QueuePrintIntLine(5U, "PIPE X100:",
                state->ball_pipe_target_cdeg);
            (void)OLED_QueuePrintIntLine(6U, "TIME MS:",
                status.elapsed_ms);
            (void)OLED_QueueLine(7U,
                state->pendulum_level_pending ? "RETURN LEVEL" :
                status.running ? "BACK E-STOP" :
                status.phase == APP_BALL_TEST_READY ?
                    (status.ready_to_start ? "OK START" : "PLACE BALL O") :
                    "BACK EXIT");
            break;
        }
        case MODE_Q6_BALANCE:
            if (!state->q6_target_valid) {
                (void)OLED_QueueLine(1U,
                    state->q6_capture_active ?
                        "CAPTURE 0.5S" : "PLACE BALL ANY");
                (void)OLED_QueuePrintIntLine(2U, "BALL X:",
                    state->q4_actual_x);
                (void)OLED_QueuePrintIntLine(3U, "BIAS X100:",
                    state->balance_level_bias_cdeg);
                (void)OLED_QueuePrintIntLine(4U, "SAMPLES:",
                    state->q6_capture_sample_count);
                (void)OLED_QueuePrintIntLine(5U, "SPAN X:",
                    (int32_t)state->q6_capture_max_x -
                    (int32_t)state->q6_capture_min_x);
                (void)OLED_QueuePrintIntLine(6U, "CAP MS:",
                    state->q6_capture_elapsed_ms);
                (void)OLED_QueueLine(7U,
                    state->pendulum_level_pending ? "RETURN LEVEL" :
                    state->q6_capture_active ? "KEEP BALL STILL" :
                    "UP/DN LEVEL OK");
                break;
            }
            /* Q6 target captured: reuse the proven Q4/Q5 balance-drive view. */
        case MODE_Q4_BALANCE:
        case MODE_Q5_BALANCE:
            (void)OLED_QueueLine(1U, q4_stage_name(state));
            (void)OLED_QueuePrintIntLine(2U, "BALL X:",
                state->q4_actual_x);
            (void)OLED_QueuePrintIntLine(3U,
                state->active == MODE_Q6_BALANCE ?
                    "TARGET X:" : "DIST MM:",
                state->active == MODE_Q6_BALANCE ?
                    state->q6_target_x :
                    (int32_t)state->q4_distance_mm);
            (void)OLED_QueuePrintIntLine(4U, "SPD MM/S:",
                (int32_t)(0.5f * (state->chassis.left_mm_s +
                                  state->chassis.right_mm_s)));
            (void)OLED_QueuePrintIntLine(5U, "PIPE X100:",
                state->q4_pipe_target_cdeg);
            if (state->q4_stage == Q4_STAGE_CENTERING ||
                state->q4_stage == Q4_STAGE_READY) {
                (void)OLED_QueuePrintIntLine(6U, "BIAS X100:",
                    state->balance_level_bias_cdeg);
            } else {
                (void)OLED_QueuePrintIntLine(6U, "TIME MS:",
                    state->q4_passed_b ?
                        (int32_t)(state->q4_pass_time_s * 1000.0f) :
                        state->q4_elapsed_ms);
            }
            (void)OLED_QueueLine(7U,
                state->q4_ball_jammed ? "BALL JAM" :
                state->q4_ball_escape_active ? "BALL ESCAPE" :
                state->q4_stage == Q4_STAGE_READY ?
                    (state->active == MODE_Q6_BALANCE ?
                        "OK START" : "UP/DN OK START") :
                state->q4_stage == Q4_STAGE_CENTERING ?
                    (state->active == MODE_Q6_BALANCE ?
                        "WAIT STABLE" : "UP/DN BIAS") :
                state->q4_stage == Q4_STAGE_HOLD ? "BACK EXIT" :
                state->q4_stage == Q4_STAGE_FAULT ? "BACK EXIT" :
                state->q4_ball_settled ? "BALL HOLD" :
                "BALANCING");
            break;
        case MODE_X42_UART:
            (void)OLED_QueueLine(2U,
                !x42_received ? "UART WAIT" :
                x42_sample.fresh ? "UART OK" : "UART TIMEOUT");
            (void)OLED_QueuePrintIntLine(3U, "TX QRY:",
                (int32_t)x42_sample.query_count);
            (void)OLED_QueuePrintIntLine(4U, "RX BYTE:",
                (int32_t)x42_sample.received_bytes);
            (void)OLED_QueuePrintIntLine(5U, "FRAMES:",
                (int32_t)x42_sample.frame_count);
            (void)OLED_QueuePrintIntLine(6U, "ERR:",
                (int32_t)x42_sample.error_count);
            (void)OLED_QueuePrintIntLine(7U, "AGE MS:",
                x42_sample.age_ms == UINT32_MAX ?
                    -1 : (int32_t)x42_sample.age_ms);
            break;
        case MODE_VISION_UART:
            (void)OLED_QueueLine(2U,
                !vision_received ? "VISION WAIT" :
                !vision_sample.fresh ? "VISION TIMEOUT" :
                vision_sample.valid ? "BALL VALID" : "BALL LOST");
            (void)OLED_QueuePrintIntLine(3U, "X:",
                vision_sample.x);
            (void)OLED_QueuePrintIntLine(4U, "SEQ:",
                vision_sample.sequence);
            (void)OLED_QueuePrintIntLine(5U, "RX BYTE:",
                (int32_t)state->vision_bytes);
            (void)OLED_QueuePrintIntLine(6U, "ERR:",
                (int32_t)(vision_sample.crc_errors +
                          vision_sample.framing_errors +
                          vision_sample.invalid_frames));
            (void)OLED_QueuePrintIntLine(7U, "AGE MS:",
                vision_sample.age_ms == UINT16_MAX ?
                    -1 : (int32_t)vision_sample.age_ms);
            break;
        case MODE_WIRELESS:
            (void)OLED_QueueLine(2U, "115200 8N1");
            (void)OLED_QueuePrintIntLine(3U, "RX DROP:",
                UartLink_Dropped(UART_LINK_RADIO));
            (void)OLED_QueuePrintIntLine(4U, "TX DROP:",
                UartLink_TxDropped(UART_LINK_RADIO));
            break;
        case MODE_X42_TEST: {
            int32_t current_cdeg = 0;
            int32_t motor_pulses;
            int16_t pipe_cdeg;
            bool using_feedback = x42_received &&
                                  x42_sample.fresh &&
                                  x42_sample.reference_valid;
            motor_pulses = using_feedback ?
                X42Stepper_DegreesToPulses(
                    x42_sample.relative_motor_deg) :
                X42Stepper_Position();
            bool angle_ok = PendulumLut_PulsesToPipeCdeg(
                motor_pulses, &pipe_cdeg);
            if (angle_ok) {
                current_cdeg = pipe_cdeg;
            }
            (void)OLED_QueuePrintIntLine(2U, "CUR X100:",
                current_cdeg);
            (void)OLED_QueuePrintIntLine(3U, "TGT X100:",
                state->x42_target_cdeg);
            (void)OLED_QueuePrintIntLine(4U,
                using_feedback ? "FB FRAME:" : "PULSE:",
                using_feedback ? (int32_t)x42_sample.frame_count :
                                 X42Stepper_Position());
            (void)OLED_QueueLine(5U,
                X42Stepper_IsBusy() ? "MOVING" :
                !using_feedback ? "HOLD NO UART" :
                (angle_ok && state->x42_angle_valid) ?
                    "HOLD FB OK" : "ANGLE UNKNOWN");
            break;
        }
        case MODE_PARAMETERS:
            (void)OLED_QueueLine(4U, "BACK TO EXIT");
            break;
        default: break;
    }
}
