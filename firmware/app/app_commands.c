#include "app_commands.h"
#include "app_internal.h"
#include "command.h"
#include "motor.h"
#include "oled.h"
#include "params.h"
#include "telemetry.h"
#include "uart_link.h"
#include "x42_stepper.h"

/**
************************************************************************
* @brief      检查一组 PID 参数是否位于允许范围
* @param      kp：比例系数
* @param      ki：积分系数
* @param      kd：微分系数
* @retval     true 表示三个参数均在 0 至 100 范围内
* @details    用于拒绝无线串口输入的异常控制参数
************************************************************************
**/
static bool gains_valid(float kp, float ki, float kd)
{
    return kp >= 0.0f && kp <= 100.0f &&
           ki >= 0.0f && ki <= 100.0f &&
           kd >= 0.0f && kd <= 100.0f;
}

/**
************************************************************************
* @brief      判断应用模式是否属于H题循迹运行
* @param      mode：待判断的应用模式
* @retval     true表示LINE FAST或LINE BALANCE
* @details    统一无线停止命令对两种循迹档案的处理
************************************************************************
**/
static bool is_line_mode(AppMode mode)
{
    return mode == MODE_LINE_FAST || mode == MODE_LINE_BALANCE;
}

void AppCommands_Service(AppState *state)
{
    Command cmd;
    if (!Command_Poll(&cmd)) return;
    if (!state->boot_complete || state->calibration_active) {
        if (cmd.type == COMMAND_STOP) {
            Motor_EmergencyStop();
            X42Stepper_Stop();
        }
        UartLink_Puts(UART_LINK_RADIO, "ERR SYSTEM BUSY\r\n");
        return;
    }
    switch (cmd.type) {
        case COMMAND_STOP:
            X42Stepper_Stop();
            if (state->running && is_line_mode(state->active)) {
                AppInternal_SetLineRunning(state, false);
            } else {
                Motor_EmergencyStop();
            }
            state->pid_control_running = false;
            if (state->running && state->active == MODE_PID_TUNE &&
                state->pid_screen != PID_TUNE_SELECT) {
                OLED_ClearPage(3U); OLED_Puts(3U, 0U, "STOPPED");
            }
            UartLink_Puts(UART_LINK_RADIO, "OK STOP\r\n"); break;
        case COMMAND_MOTOR:
            state->active = MODE_WIRELESS; state->running = true;
            Motor_ClearFault(); Motor_Enable(true);
            Motor_SetTarget((int16_t)cmd.a, (int16_t)cmd.b);
            UartLink_Puts(UART_LINK_RADIO, "OK MOTOR\r\n"); break;
        case COMMAND_MODE:
            if (cmd.a >= 0.0f && cmd.a < (float)MODE_COUNT) {
                state->selected = (AppMode)((int32_t)cmd.a);
                AppInternal_EnterMode(state, state->selected);
            }
            break;
        case COMMAND_SAVE:
            if (state->pid_control_running || state->line_control_running) {
                UartLink_Puts(UART_LINK_RADIO, "ERR STOP BEFORE SAVE\r\n");
            } else {
                UartLink_Puts(UART_LINK_RADIO,
                    Params_Save(&state->params) ? "OK SAVE\r\n" : "ERR SAVE\r\n");
            }
            break;
        case COMMAND_DEFAULTS:
            if (state->pid_control_running || state->line_control_running) {
                UartLink_Puts(UART_LINK_RADIO, "ERR STOP BEFORE DEFAULT\r\n");
            } else {
                Params_Default(&state->params);
                AppInternal_ReconfigureControl(state);
                UartLink_Puts(UART_LINK_RADIO, "OK DEFAULT\r\n");
                Telemetry_SendPidParams(&state->params);
                Telemetry_SendLineParams(&state->params);
            }
            break;
        case COMMAND_PID_SPEED:
            if (gains_valid(cmd.a, cmd.b, cmd.c)) {
                state->params.speed_kp = cmd.a;
                state->params.speed_ki = cmd.b;
                state->params.speed_kd = cmd.c;
                AppInternal_ReconfigureControl(state);
                UartLink_Puts(UART_LINK_RADIO, "OK PID SPEED\r\n");
                Telemetry_SendPidParams(&state->params);
            } else UartLink_Puts(UART_LINK_RADIO, "ERR PID RANGE\r\n");
            break;
        case COMMAND_PID_ANGLE:
            if (gains_valid(cmd.a, cmd.b, cmd.c)) {
                state->params.yaw_angle_kp = cmd.a;
                state->params.yaw_angle_ki = cmd.b;
                state->params.yaw_angle_kd = cmd.c;
                AppInternal_ReconfigureControl(state);
                UartLink_Puts(UART_LINK_RADIO, "OK PID ANGLE\r\n");
                Telemetry_SendPidParams(&state->params);
            } else UartLink_Puts(UART_LINK_RADIO, "ERR PID RANGE\r\n");
            break;
        case COMMAND_PID_RATE:
            if (gains_valid(cmd.a, cmd.b, cmd.c)) {
                state->params.yaw_rate_kp = cmd.a;
                state->params.yaw_rate_ki = cmd.b;
                state->params.yaw_rate_kd = cmd.c;
                AppInternal_ReconfigureControl(state);
                UartLink_Puts(UART_LINK_RADIO, "OK PID RATE\r\n");
                Telemetry_SendPidParams(&state->params);
            } else UartLink_Puts(UART_LINK_RADIO, "ERR PID RANGE\r\n");
            break;
        case COMMAND_TARGET_SPEED:
            if (cmd.a >= -500.0f && cmd.a <= 500.0f) {
                state->pid_speed_target = (int16_t)cmd.a;
                UartLink_Puts(UART_LINK_RADIO, "OK TARGET SPEED\r\n");
            } else UartLink_Puts(UART_LINK_RADIO, "ERR TARGET RANGE\r\n");
            break;
        case COMMAND_TARGET_YAW:
            if (cmd.a >= -180.0f && cmd.a <= 180.0f) {
                state->pid_yaw_target = cmd.a;
                UartLink_Puts(UART_LINK_RADIO, "OK TARGET YAW\r\n");
            } else UartLink_Puts(UART_LINK_RADIO, "ERR TARGET RANGE\r\n");
            break;
        case COMMAND_RUN_SPEED:
            if (!state->imu_calibrated) {
                UartLink_Puts(UART_LINK_RADIO, "ERR GYRO CAL REQD\r\n");
            } else {
                state->selected = MODE_PID_TUNE;
                AppInternal_EnterMode(state, MODE_PID_TUNE);
                AppInternal_OpenPidTest(state, PID_TUNE_SPEED);
                UartLink_Puts(UART_LINK_RADIO, "OK RUN SPEED ARMED\r\n");
            }
            break;
        case COMMAND_RUN_YAW:
            if (!state->imu_calibrated) {
                UartLink_Puts(UART_LINK_RADIO, "ERR GYRO CAL REQD\r\n");
            } else {
                state->selected = MODE_PID_TUNE;
                AppInternal_EnterMode(state, MODE_PID_TUNE);
                AppInternal_OpenPidTest(state, PID_TUNE_YAW);
                UartLink_Puts(UART_LINK_RADIO, "OK RUN YAW ARMED\r\n");
            }
            break;
        case COMMAND_START:
            if (state->running && state->active == MODE_PID_TUNE &&
                state->pid_screen != PID_TUNE_SELECT) {
                if (!state->pid_control_running) AppInternal_SetPidRunning(state, true);
                UartLink_Puts(UART_LINK_RADIO, "OK START\r\n");
            } else UartLink_Puts(UART_LINK_RADIO, "ERR PID NOT ARMED\r\n");
            break;
        case COMMAND_GYRO_CAL:
            AppInternal_CalibrateGyro(state); break;
        case COMMAND_LINE_START:
        case COMMAND_LINE_FAST:
            state->selected = MODE_LINE_FAST;
            AppInternal_EnterMode(state, MODE_LINE_FAST);
            UartLink_Puts(UART_LINK_RADIO, "OK LINE FAST\r\n");
            Telemetry_SendLineParams(&state->params);
            break;
        case COMMAND_LINE_BALANCE:
            state->selected = MODE_LINE_BALANCE;
            AppInternal_EnterMode(state, MODE_LINE_BALANCE);
            UartLink_Puts(UART_LINK_RADIO, "OK LINE BAL\r\n");
            Telemetry_SendLineParams(&state->params);
            break;
        case COMMAND_LINE_STOP:
            if (state->running && is_line_mode(state->active)) {
                AppInternal_SetLineRunning(state, false);
            } else {
                Motor_EmergencyStop();
            }
            UartLink_Puts(UART_LINK_RADIO, "OK LINE STOP\r\n");
            break;
        case COMMAND_LINE_PID:
            if (state->line_control_running) {
                UartLink_Puts(UART_LINK_RADIO, "ERR STOP LINE FIRST\r\n");
            } else if (cmd.a >= 0.0f && cmd.a <= 300.0f &&
                       cmd.b >= 0.0f && cmd.b <= 10.0f) {
                state->params.line_kp = cmd.a;
                state->params.line_kd = cmd.b;
                AppInternal_ReconfigureControl(state);
                UartLink_Puts(UART_LINK_RADIO, "OK LINE PID\r\n");
                Telemetry_SendLineParams(&state->params);
            } else {
                UartLink_Puts(UART_LINK_RADIO, "ERR LINE PID RANGE\r\n");
            }
            break;
        case COMMAND_LINE_SPEED:
            if (state->line_control_running) {
                UartLink_Puts(UART_LINK_RADIO, "ERR STOP LINE FIRST\r\n");
            } else if (cmd.a >= 100.0f && cmd.a <= 600.0f) {
                state->params.cruise_mm_s = (int16_t)cmd.a;
                AppInternal_ReconfigureControl(state);
                UartLink_Puts(UART_LINK_RADIO, "OK LINE SPEED\r\n");
                Telemetry_SendLineParams(&state->params);
            } else {
                UartLink_Puts(UART_LINK_RADIO, "ERR LINE SPEED RANGE\r\n");
            }
            break;
        case COMMAND_LINE_BALANCE_SPEED:
            if (state->line_control_running) {
                UartLink_Puts(UART_LINK_RADIO, "ERR STOP LINE FIRST\r\n");
            } else if (cmd.a >= 100.0f && cmd.a <= 500.0f) {
                state->params.balance_mm_s = (int16_t)cmd.a;
                AppInternal_ReconfigureControl(state);
                UartLink_Puts(UART_LINK_RADIO, "OK LINE BAL SPEED\r\n");
                Telemetry_SendLineParams(&state->params);
            } else {
                UartLink_Puts(UART_LINK_RADIO, "ERR LINE BAL RANGE\r\n");
            }
            break;
        case COMMAND_LINE_GET:
            Telemetry_SendLineParams(&state->params);
            UartLink_Puts(UART_LINK_RADIO, "OK LINE GET\r\n");
            break;
        case COMMAND_HELP:
            UartLink_Puts(UART_LINK_RADIO,
                "RUN SPEED|RUN YAW|START|STOP|TARGET SPEED N|TARGET YAW N\r\n");
            UartLink_Puts(UART_LINK_RADIO,
                "PID SPEED Kp Ki Kd|PID ANGLE Kp Ki Kd|PID RATE Kp Ki Kd\r\n");
            UartLink_Puts(UART_LINK_RADIO,
                "GYRO CAL|SAVE|DEFAULT|MOTOR L R|MODE N\r\n");
            UartLink_Puts(UART_LINK_RADIO,
                "LINE FAST|LINE BAL|LINE STOP|LINE PID Kp Kd\r\n");
            UartLink_Puts(UART_LINK_RADIO,
                "LINE SPEED N|LINE BAL SPEED N|LINE GET\r\n");
            break;
        default: break;
    }
}
