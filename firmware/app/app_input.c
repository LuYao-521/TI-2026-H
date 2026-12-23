#include "app_input.h"
#include "app_ball_test.h"
#include "app_commands.h"
#include "app_internal.h"
#include "app_pendulum_test.h"
#include "app_q2_fast.h"
#include "app_q4_balance.h"
#include "board_config.h"
#include "board_io.h"
#include "menu_ui.h"
#include "motor.h"
#include "oled.h"
#include "pendulum_lut.h"
#include "uart_link.h"
#include "vision_protocol.h"
#include "x42_stepper.h"

/**
************************************************************************
* @brief      请求 X42S 运动到指定水管倾角
* @param      state：应用层共享状态
* @param      target_cdeg：目标水管角度，单位 0.01°
* @retval     true 表示运动请求已接受，false 表示运动学不可达或驱动忙
* @details    将水管角度经四连杆运动学换算为电机角度和脉冲位置，函数不等待运动完成
************************************************************************
**/
static bool command_x42_angle(AppState *state, int16_t target_cdeg)
{
    int32_t target_pulses;

    if (!state->x42_angle_valid ||
        !PendulumLut_PipeCdegToPulses(target_cdeg, &target_pulses)) {
        return false;
    }
    if (!X42Stepper_MoveTo(target_pulses)) {
        return false;
    }
    state->x42_target_cdeg = target_cdeg;
    return true;
}

void AppInput_Service1ms(AppState *state)
{
    uint8_t byte;
    UartLink_Service1ms();
    OLED_Service1ms();
    AppCommands_Service(state);
    VisionProtocol_Service1ms(&state->vision);
    while (UartLink_Read(UART_LINK_VISION, &byte)) {
        state->vision_bytes++;
        (void)VisionProtocol_PushByte(&state->vision, byte);
    }

    /* BACK is the highest-priority hardware emergency stop. */
    if (BoardIO_BackRaw()) {
        Motor_EmergencyStop();
        X42Stepper_Stop();
    }
    if (!state->boot_complete || state->calibration_active) {
        return;
    }
    if (!state->running) {
        if (BoardIO_KeyLongPressed(BOARD_KEY_BACK)) {
            MenuUI_ToggleDebug(&state->selected);
        }
        /* Consume the short BACK event so it cannot exit the next mode. */
        (void)BoardIO_KeyPressed(BOARD_KEY_BACK);
        if (BoardIO_KeyPressed(BOARD_KEY_UP)) {
            state->selected = MenuUI_PreviousMode(state->selected);
            MenuUI_DrawMain(state->selected);
        }
        if (BoardIO_KeyPressed(BOARD_KEY_DOWN)) {
            state->selected = MenuUI_NextMode(state->selected);
            MenuUI_DrawMain(state->selected);
        }
        if (BoardIO_KeyPressed(BOARD_KEY_OK)) AppInternal_EnterMode(state, state->selected);
        return;
    }
    if (BoardIO_KeyPressed(BOARD_KEY_BACK)) {
        AppInternal_LeaveMode(state);
        return;
    }
    if (state->active == MODE_MOTOR_ENCODER) {
        if (BoardIO_KeyPressed(BOARD_KEY_UP) && state->manual_duty < 600) state->manual_duty += 50;
        if (BoardIO_KeyPressed(BOARD_KEY_DOWN) && state->manual_duty > -600) state->manual_duty -= 50;
        Motor_SetTarget(state->manual_duty, state->manual_duty);
    } else if (state->active == MODE_IMU) {
        bool duty_changed = false;
        if (BoardIO_KeyPressed(BOARD_KEY_UP) && state->imu_motor_duty < 600) {
            state->imu_motor_duty += 50; duty_changed = true;
        }
        if (BoardIO_KeyPressed(BOARD_KEY_DOWN) && state->imu_motor_duty > -600) {
            state->imu_motor_duty -= 50; duty_changed = true;
        }
        if (BoardIO_KeyPressed(BOARD_KEY_OK)) {
            state->imu_motor_duty = 0; duty_changed = true;
        }
        Motor_SetTarget(state->imu_motor_duty, state->imu_motor_duty);
        if (duty_changed) {
            (void)OLED_QueuePrintIntLine(2U, "DUTY:", state->imu_motor_duty);
        }
    } else if (state->active == MODE_PID_TUNE) {
        if (state->pid_screen == PID_TUNE_SELECT) {
            if (BoardIO_KeyPressed(BOARD_KEY_UP) || BoardIO_KeyPressed(BOARD_KEY_DOWN)) {
                state->pid_select ^= 1U;
                MenuUI_DrawPidSelect(state->pid_select);
            }
            if (BoardIO_KeyPressed(BOARD_KEY_OK)) {
                AppInternal_OpenPidTest(state,
                    state->pid_select == 0U ? PID_TUNE_SPEED : PID_TUNE_YAW);
            }
        } else {
            bool target_changed = false;
            if (state->pid_screen == PID_TUNE_SPEED) {
                if (BoardIO_KeyPressed(BOARD_KEY_UP) && state->pid_speed_target < 500) {
                    state->pid_speed_target += 10; target_changed = true;
                }
                if (BoardIO_KeyPressed(BOARD_KEY_DOWN) && state->pid_speed_target > -500) {
                    state->pid_speed_target -= 10; target_changed = true;
                }
            } else {
                if (BoardIO_KeyPressed(BOARD_KEY_UP) && state->pid_yaw_target < 180.0f) {
                    state->pid_yaw_target += 15.0f; target_changed = true;
                }
                if (BoardIO_KeyPressed(BOARD_KEY_DOWN) && state->pid_yaw_target > -180.0f) {
                    state->pid_yaw_target -= 15.0f; target_changed = true;
                }
            }
            if (target_changed) {
                if (state->pid_screen == PID_TUNE_SPEED) {
                    (void)OLED_QueuePrintIntLine(2U, "SET MM/S:", state->pid_speed_target);
                } else {
                    (void)OLED_QueuePrintIntLine(2U, "SET DEG:", (int32_t)state->pid_yaw_target);
                }
                (void)OLED_QueueLine(3U,
                    state->pid_control_running ? "RUNNING" : "STOPPED");
            }
            if (BoardIO_KeyPressed(BOARD_KEY_OK)) {
                AppInternal_SetPidRunning(state, !state->pid_control_running);
            }
        }
    } else if (state->active == MODE_SPEED_LOOP) {
        if (BoardIO_KeyPressed(BOARD_KEY_UP) && state->speed_target < 600) state->speed_target += 50;
        if (BoardIO_KeyPressed(BOARD_KEY_DOWN) && state->speed_target > -600) state->speed_target -= 50;
    } else if (state->active == MODE_PENDULUM_FF) {
        bool up_pressed = BoardIO_KeyPressed(BOARD_KEY_UP);
        bool down_pressed = BoardIO_KeyPressed(BOARD_KEY_DOWN);
        bool ok_pressed = BoardIO_KeyPressed(BOARD_KEY_OK);

        if (up_pressed || down_pressed) {
            AppPendulumTest_SetRunning(state, false);
        } else if (ok_pressed) {
            AppPendulumTest_SetRunning(
                state, !state->pendulum_control_running);
        }
    } else if (state->active == MODE_BALL_TEST) {
        if (BoardIO_KeyPressed(BOARD_KEY_OK)) {
            (void)AppBallTest_RequestStart(state);
        }
    } else if (state->active == MODE_Q6_BALANCE) {
        if (!state->q6_capture_active && !state->q6_target_valid) {
            if (BoardIO_KeyPressed(BOARD_KEY_UP)) {
                (void)AppQ4Balance_AdjustLevelBias(
                    state, BOARD_BALANCE_LEVEL_BIAS_STEP_CDEG);
            }
            if (BoardIO_KeyPressed(BOARD_KEY_DOWN)) {
                (void)AppQ4Balance_AdjustLevelBias(
                    state, -BOARD_BALANCE_LEVEL_BIAS_STEP_CDEG);
            }
        }
        if (BoardIO_KeyPressed(BOARD_KEY_OK)) {
            if (!state->q6_target_valid) {
                (void)AppQ4Balance_RequestQ6Capture(state);
            } else {
                (void)AppQ4Balance_RequestStart(state);
            }
        }
    } else if (state->active == MODE_Q4_BALANCE ||
               state->active == MODE_Q5_BALANCE) {
        if (BoardIO_KeyPressed(BOARD_KEY_UP)) {
            (void)AppQ4Balance_AdjustLevelBias(
                state, BOARD_BALANCE_LEVEL_BIAS_STEP_CDEG);
        }
        if (BoardIO_KeyPressed(BOARD_KEY_DOWN)) {
            (void)AppQ4Balance_AdjustLevelBias(
                state, -BOARD_BALANCE_LEVEL_BIAS_STEP_CDEG);
        }
        if (BoardIO_KeyPressed(BOARD_KEY_OK)) {
            (void)AppQ4Balance_RequestStart(state);
        }
    } else if (state->active == MODE_LINE_FAST) {
        if (BoardIO_KeyPressed(BOARD_KEY_OK)) {
            (void)AppQ2Fast_RequestStart(state);
        }
    } else if (state->active == MODE_LINE_BALANCE) {
        if (BoardIO_KeyPressed(BOARD_KEY_OK)) {
            AppInternal_SetLineRunning(state, !state->line_control_running);
        }
    } else if (state->active == MODE_X42_TEST) {
        bool up_pressed = BoardIO_KeyPressed(BOARD_KEY_UP);
        bool down_pressed = BoardIO_KeyPressed(BOARD_KEY_DOWN);
        bool ok_pressed = BoardIO_KeyPressed(BOARD_KEY_OK);

        if (X42Stepper_IsBusy() ||
            !state->x42_angle_valid) return;
        if (ok_pressed &&
            state->x42_target_cdeg !=
                BOARD_PENDULUM_LEVEL_CDEG) {
            (void)command_x42_angle(
                state, BOARD_PENDULUM_LEVEL_CDEG);
        } else if (up_pressed &&
                   state->x42_target_cdeg >=
                       BOARD_PENDULUM_MIN_CDEG &&
                   state->x42_target_cdeg <=
                       BOARD_PENDULUM_MAX_CDEG -
                       BOARD_PENDULUM_STEP_CDEG) {
            (void)command_x42_angle(state,
                (int16_t)(state->x42_target_cdeg +
                          BOARD_PENDULUM_STEP_CDEG));
        } else if (down_pressed &&
                   state->x42_target_cdeg <=
                       BOARD_PENDULUM_MAX_CDEG &&
                   state->x42_target_cdeg >=
                       BOARD_PENDULUM_MIN_CDEG +
                       BOARD_PENDULUM_STEP_CDEG) {
            (void)command_x42_angle(state,
                (int16_t)(state->x42_target_cdeg -
                          BOARD_PENDULUM_STEP_CDEG));
        }
    }
}
