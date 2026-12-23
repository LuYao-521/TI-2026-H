#include "app.h"
#include "app_ball_test.h"
#include "app_commands.h"
#include "app_control.h"
#include "app_display.h"
#include "app_internal.h"
#include "app_input.h"
#include "app_modes.h"
#include "app_pendulum_test.h"
#include "app_q2_fast.h"
#include "app_q4_balance.h"
#include "app_state.h"
#include "board_config.h"
#include "board_io.h"
#include "chassis.h"
#include "command.h"
#include "encoder.h"
#include "icm42688.h"
#include "imu_health.h"
#include "line_control.h"
#include "menu_ui.h"
#include "motor.h"
#include "oled.h"
#include "params.h"
#include "pendulum_lut.h"
#include "speed_control.h"
#include "telemetry.h"
#include "timebase.h"
#include "uart_link.h"
#include "vision_protocol.h"
#include "x42_feedback.h"
#include "x42_stepper.h"
#include "yaw_control.h"

static AppState g_app;

/**
************************************************************************
* @brief      请求摆杆从机械起始位自动运动到水管水平位
* @param      state：应用层共享状态
* @retval     true 表示有限脉冲任务已启动，false 表示运动学或驱动请求失败
* @details    把 0° 水管目标换算为电机脉冲；本函数只发起任务，不等待电机到位
************************************************************************
**/
static bool start_boot_level(AppState *state)
{
    if (!PendulumLut_PipeCdegToPulses(
            BOARD_PENDULUM_LEVEL_CDEG,
            &state->boot_level_target_pulses)) {
        return false;
    }
    if (!X42Stepper_MoveTo(state->boot_level_target_pulses)) {
        return false;
    }
    state->x42_target_cdeg = BOARD_PENDULUM_LEVEL_CDEG;
    if (state->oled_ok) {
        OLED_Puts(5U, 0U, "LEVEL MOVING");
    }
    return true;
}

/**
************************************************************************
* @brief      结束上电启动流程并开放主菜单
* @param      state：应用层共享状态
* @retval     void
* @details    只有 IMU 流程结束且摆杆调平成功或明确失败后才允许按键进入菜单
************************************************************************
**/
static void complete_boot(AppState *state)
{
    state->boot_complete = true;
    state->boot_result_hold_ms = 0U;
    if (state->oled_ok) {
        MenuUI_DrawMain(state->selected);
    }
}

/**
************************************************************************
* @brief      执行上电预热与摆杆自动调平的 1 ms 状态机
* @param      state：应用层共享状态
* @retval     void
* @details    上电约 1 秒后启动调平，并行等待 IMU 预热校准；故障提示后仍开放菜单
************************************************************************
**/
static void service_boot(AppState *state)
{
    if (state->boot_complete) return;

    state->boot_elapsed_ms++;
    if (!state->boot_level_started &&
        state->boot_elapsed_ms >= BOARD_PENDULUM_LEVEL_DELAY_MS) {
        state->boot_level_started = true;
        if (BoardIO_BackRaw() || !start_boot_level(state)) {
            state->boot_level_failed = true;
            if (state->oled_ok) OLED_Puts(5U, 0U, "LEVEL START FAIL");
        }
    }

    if (state->boot_level_started &&
        !state->boot_level_complete &&
        !state->boot_level_failed &&
        !X42Stepper_IsBusy()) {
        if (X42Stepper_Position() ==
            state->boot_level_target_pulses) {
            state->boot_level_complete = true;
            state->x42_angle_valid = true;
            if (state->oled_ok) OLED_Puts(5U, 0U, "LEVEL OK");
        } else {
            state->boot_level_failed = true;
            state->x42_angle_valid = false;
            if (state->oled_ok) OLED_Puts(5U, 0U, "LEVEL STOP FAIL");
        }
    }

    if (!ImuHealth_IsComplete() ||
        (!state->boot_level_complete &&
         !state->boot_level_failed)) {
        return;
    }
    state->imu_calibrated = ImuHealth_Result();
    if (!state->boot_level_failed) {
        complete_boot(state);
        return;
    }

    if (state->boot_result_hold_ms == 0U) {
        state->boot_result_hold_ms = 1U;
        if (state->oled_ok) {
            OLED_Clear();
            OLED_Puts(1U, 0U, "LEVEL FAIL");
            OLED_Puts(3U, 0U, "MENU ENABLED");
        }
        return;
    }
    if (state->boot_result_hold_ms < 1000U) {
        state->boot_result_hold_ms++;
        return;
    }
    complete_boot(state);
}

/**
************************************************************************
* @brief      完成用户触发的非阻塞陀螺仪校准流程
* @param      state：应用层共享状态
* @retval     void
* @details    校准结束后更新使能条件、通过无线串口报告结果并返回主菜单
************************************************************************
**/
static void service_manual_calibration(AppState *state)
{
    if (!state->calibration_active ||
        !ImuHealth_IsComplete()) {
        return;
    }
    state->imu_calibrated = ImuHealth_Result();
    state->calibration_active = false;
    UartLink_Puts(UART_LINK_RADIO,
        state->imu_calibrated ? "OK GYRO CAL\r\n" :
                                "ERR GYRO CAL\r\n");
    if (state->oled_ok) MenuUI_DrawMain(state->selected);
}

void AppInternal_ReconfigureControl(AppState *state)
{
    SpeedControl_Configure(state->params.speed_kp, state->params.speed_ki,
                           state->params.speed_kd, (float)state->params.motor_limit);
    YawControl_Configure(state->params.yaw_angle_kp, state->params.yaw_angle_ki,
                         state->params.yaw_angle_kd, state->params.yaw_rate_kp,
                         state->params.yaw_rate_ki, state->params.yaw_rate_kd);
    LineControl_Configure(state->params.line_kp, state->params.line_kd,
                          (float)state->params.cruise_mm_s,
                          (float)state->params.balance_mm_s);
}

void AppInternal_ResetControl(AppState *state)
{
    SpeedControl_Reset();
    YawControl_Reset();
    LineControl_Reset();
    state->pid_speed_output = 0.0f;
    state->pid_yaw_rate_target = 0.0f;
    state->pid_yaw_diff_output = 0.0f;
}

void AppInternal_OpenPidTest(AppState *state, PidTuneScreen screen)
{
    if (!state->imu_calibrated) {
        OLED_Clear();
        OLED_Puts(1U, 0U, "GYRO CAL REQD");
        OLED_Puts(3U, 0U, "SEND GYRO CAL");
        OLED_Puts(7U, 0U, "BACK E-STOP");
        return;
    }
    state->pid_screen = screen;
    state->pid_control_running = false;
    state->pid_yaw_origin = state->imu.yaw_deg;
    AppInternal_ResetControl(state);
    Motor_SetTarget(0, 0);
    MenuUI_DrawPidTest(state->pid_screen, state->pid_speed_target, state->pid_yaw_target);
}

void AppInternal_SetPidRunning(AppState *state, bool running)
{
    if (running && !state->imu_calibrated) return;
    AppInternal_ResetControl(state);
    state->pid_yaw_origin = state->imu.yaw_deg;
    state->pid_imu_misses = 0U;
    state->pid_control_running = running;
    if (running) {
        Motor_ClearFault();
        Motor_Enable(true);
    } else {
        Motor_EmergencyStop();
    }
    (void)OLED_QueueLine(3U, running ? "RUNNING" : "STOPPED");
}

/**
************************************************************************
* @brief      请求启动或停止循迹闭环
* @param      state：应用层共享状态
* @param      running：true请求运行，false立即停止
* @retval     void
* @details    启动请求先停车等待有效IMU样本，实际电机使能由10ms控制服务完成
************************************************************************
**/
void AppInternal_SetLineRunning(AppState *state, bool running)
{
    AppInternal_ResetControl(state);
    state->line = (LineControlOutput){0};
    state->line_control_running = running;
    state->line_waiting_imu = running;
    state->line_imu_misses = 0U;
    state->line_yaw_origin_valid = false;
    state->line_slowdown_active = false;
    state->line_fast_stop_reached = false;
    state->line_yaw_origin_deg = state->imu.yaw_deg;
    state->line_yaw_progress_deg = 0.0f;
    state->line_start_left_distance_mm = state->chassis.left_distance_mm;
    state->line_start_right_distance_mm = state->chassis.right_distance_mm;
    if (running) {
        LineControl_Start(state->active == MODE_LINE_BALANCE ?
            LINE_PROFILE_BALANCE : LINE_PROFILE_FAST);
    }
    Motor_EmergencyStop();
    (void)OLED_QueueLine(6U, running ? "WAIT IMU" : "STOPPED");
}

void AppInternal_LeaveMode(AppState *state)
{
    Motor_EmergencyStop();
    state->pid_control_running = false;
    state->line_control_running = false;
    state->line_waiting_imu = false;
    state->line_imu_misses = 0U;
    state->line_yaw_origin_valid = false;
    state->line_slowdown_active = false;
    state->line_fast_stop_reached = false;
    if (state->active == MODE_PENDULUM_FF) {
        state->pendulum_control_running = false;
        state->pendulum_speed_target_mm_s = 0;
        state->pendulum_stage = PENDULUM_TEST_IDLE;
        AppPendulumTest_RequestLevel(state);
    }
    if (state->active == MODE_BALL_TEST) {
        AppBallTest_Shutdown(state);
    }
    if (state->active == MODE_Q4_BALANCE ||
        state->active == MODE_Q5_BALANCE ||
        state->active == MODE_Q6_BALANCE) {
        AppPendulumTest_RequestLevel(state);
    }
    X42Stepper_Stop();
    BoardIO_LedSet(0U, false); BoardIO_LedSet(1U, false);
    BoardIO_BuzzerSet(false);
    state->running = false;
    MenuUI_DrawMain(state->selected);
}

void AppInternal_EnterMode(AppState *state, AppMode mode)
{
    state->active = mode;
    state->running = true;
    Motor_EmergencyStop();
    OLED_Clear();
    OLED_Puts(0U, 0U, MenuUI_ModeName(mode));
    if (mode == MODE_MOTOR_ENCODER || mode == MODE_SPEED_LOOP ||
        mode == MODE_PID_TUNE) {
        Motor_ClearFault(); Motor_Enable(true);
    }
    if (mode == MODE_SELF_TEST) state->self_test_step = 0U;
    if (mode == MODE_PENDULUM_FF) {
        AppPendulumTest_Enter(state);
    }
    if (mode == MODE_BALL_TEST) {
        AppBallTest_Enter(state);
    }
    if (mode == MODE_Q4_BALANCE || mode == MODE_Q5_BALANCE ||
        mode == MODE_Q6_BALANCE) {
        AppQ4Balance_Enter(state);
        if (mode == MODE_Q6_BALANCE) {
            AppPendulumTest_RequestLevel(state);
        }
    }
    if (mode == MODE_X42_TEST) {
        int16_t pipe_cdeg;
        X42Stepper_Stop();
        state->x42_angle_valid = PendulumLut_PulsesToPipeCdeg(
            X42Stepper_Position(), &pipe_cdeg);
        if (state->x42_angle_valid) {
            state->x42_target_cdeg = pipe_cdeg;
        } else {
            state->x42_target_cdeg = BOARD_PENDULUM_LEVEL_CDEG;
        }
        OLED_Puts(1U, 0U, "RANGE -5 TO +5");
        OLED_Puts(6U, 0U, "UP/DN 0.1 OK=0");
        OLED_Puts(7U, 0U, "BACK E-STOP");
    }
    if (mode == MODE_IMU) {
        if (!state->imu_ok || !state->imu_calibrated) {
            OLED_Puts(2U, 0U, !state->imu_ok ? "IMU FAIL" : "GYRO CAL REQD");
            Timebase_DelayMs(1000U);
            state->running = false;
            MenuUI_DrawMain(state->selected);
            return;
        }
        state->imu_motor_duty = 0;
        Motor_ClearFault();
        Motor_Enable(true);
        Motor_SetTarget(0, 0);
        OLED_Clear();
        OLED_Puts(0U, 0U, "IMU VIB TEST");
        OLED_PrintInt(2U, 0U, "DUTY:", state->imu_motor_duty);
        OLED_Puts(3U, 0U, "UP DN SPEED");
        OLED_Puts(4U, 0U, "OK STOP");
        OLED_Puts(5U, 0U, "BACK EXIT");
        OLED_Puts(7U, 0U, "UART STREAM");
    }
    if (mode == MODE_PID_TUNE) {
        state->pid_select = 0U;
        state->pid_screen = PID_TUNE_SELECT;
        state->pid_control_running = false;
        state->oled_refresh_divider = 0U;
        state->pid_telemetry_divider = 0U;
        state->pid_gain_telemetry_divider = 0U;
        AppInternal_ResetControl(state);
        Motor_SetTarget(0, 0);
        MenuUI_DrawPidSelect(state->pid_select);
    }
    if (mode == MODE_LINE_FAST || mode == MODE_LINE_BALANCE) {
        state->line_telemetry_divider = 0U;
        if (mode == MODE_LINE_FAST) {
            AppQ2Fast_Enter(state);
        } else {
            OLED_Puts(1U, 0U, "S2 S3 TRACK");
            OLED_PrintInt(3U, 0U, "SET:",
                state->params.balance_mm_s);
            OLED_Puts(7U, 0U, "BACK E-STOP");
            AppInternal_SetLineRunning(state, true);
        }
    }
    if (mode == MODE_PARAMETERS) {
        bool ok = Params_Save(&state->params);
        OLED_Puts(2U, 0U, ok ? "FLASH SAVE OK" : "FLASH SAVE FAIL");
    }
}

void App_Init(void)
{
    const BallControlConfig ball_config = {
        .kp_deg_per_unit = BOARD_BALL_Q3_KP_DEG_PER_UNIT,
        .kd_deg_per_unit_per_s =
            BOARD_BALL_Q3_KD_DEG_PER_UNIT_PER_S,
        .velocity_filter_tau_s =
            BOARD_BALL_Q3_VELOCITY_FILTER_TAU_S,
        .maximum_angle_deg = BOARD_BALL_Q3_MAX_ANGLE_DEG,
        .response_delay_s = BOARD_BALL_Q3_RESPONSE_DELAY_S,
        .acceleration_unit_s2_per_deg =
            BOARD_BALL_Q3_ACCEL_UNIT_S2_PER_DEG,
        .safe_speed_ratio = BOARD_BALL_Q3_SAFE_SPEED_RATIO,
        .maximum_approach_speed_unit_s =
            BOARD_BALL_Q3_MAX_APPROACH_SPEED_UNIT_S,
        .minimum_effective_angle_deg =
            BOARD_BALL_Q3_MIN_EFFECTIVE_ANGLE_DEG,
        .stiction_enter_speed_unit_s =
            BOARD_BALL_Q3_STICTION_ENTER_SPEED,
        .stiction_exit_speed_unit_s =
            BOARD_BALL_Q3_STICTION_EXIT_SPEED,
        .stiction_enter_deadband_unit =
            BOARD_BALL_Q3_STICTION_ENTER_DEADBAND_UNIT,
        .stiction_release_deadband_unit =
            BOARD_BALL_Q3_STICTION_RELEASE_DEADBAND_UNIT,
        .stiction_boost_step_deg =
            BOARD_BALL_Q3_STICTION_BOOST_STEP_DEG,
        .stiction_boost_interval_s =
            BOARD_BALL_Q3_STICTION_BOOST_INTERVAL_S,
        .stiction_enabled = true,
        .escape = {
            .stall_detection_s =
                BOARD_BALL_Q3_ESCAPE_STALL_TIME_S,
            .stall_position_span_unit =
                BOARD_BALL_Q3_ESCAPE_POSITION_SPAN,
            .stall_min_error_unit =
                BOARD_BALL_Q3_ESCAPE_MIN_ERROR,
            .trigger_angle_deg =
                BOARD_BALL_Q3_ESCAPE_TRIGGER_ANGLE_DEG,
            .start_angle_deg =
                BOARD_BALL_Q3_ESCAPE_START_ANGLE_DEG,
            .boost_step_deg =
                BOARD_BALL_Q3_ESCAPE_STEP_DEG,
            .boost_interval_s =
                BOARD_BALL_Q3_ESCAPE_INTERVAL_S,
            .maximum_angle_deg =
                BOARD_BALL_Q3_ESCAPE_MAX_ANGLE_DEG,
            .release_motion_unit =
                BOARD_BALL_Q3_ESCAPE_RELEASE_MOTION,
            .release_blend_s =
                BOARD_BALL_Q3_ESCAPE_RELEASE_BLEND_S,
            .enabled = true
        },
        .motion = {
            .velocity_window_s =
                BOARD_BALL_Q3_VELOCITY_WINDOW_S,
            .velocity_min_span_s =
                BOARD_BALL_Q3_VELOCITY_MIN_SPAN_S,
            .velocity_filter_alpha =
                BOARD_BALL_Q3_VELOCITY_FILTER_ALPHA,
            .stationary_position_span_unit =
                BOARD_BALL_Q3_STATIONARY_SPAN,
            .brake_start_error_unit =
                BOARD_BALL_Q3_BRAKE_START_ERROR,
            .brake_full_error_unit =
                BOARD_BALL_Q3_BRAKE_FULL_ERROR,
            .brake_far_scale =
                BOARD_BALL_Q3_BRAKE_FAR_SCALE,
            .settled_enter_error_unit =
                BOARD_BALL_Q3_SETTLED_ENTER_ERROR,
            .settled_exit_error_unit =
                BOARD_BALL_Q3_SETTLED_EXIT_ERROR,
            .settled_max_speed_unit_s =
                BOARD_BALL_Q3_SETTLED_MAX_SPEED,
            .settled_confirm_s =
                BOARD_BALL_Q3_SETTLED_CONFIRM_S,
            .settled_fast_exit_speed_unit_s =
                BOARD_BALL_Q3_SETTLED_FAST_EXIT_SPEED,
            .settled_exit_confirm_s =
                BOARD_BALL_Q3_SETTLED_EXIT_CONFIRM_S,
            .settled_fast_exit_confirm_s =
                BOARD_BALL_Q3_SETTLED_FAST_CONFIRM_S,
            .settled_hold_angle_deg =
                BOARD_BALL_Q3_SETTLED_HOLD_ANGLE_DEG,
            .enabled = true
        }
    };
    const BallControlConfig q4_ball_config = {
        .kp_deg_per_unit = BOARD_Q4_BALL_KP_DEG_PER_UNIT,
        .kd_deg_per_unit_per_s =
            BOARD_Q4_BALL_KD_DEG_PER_UNIT_PER_S,
        .velocity_filter_tau_s =
            BOARD_BALL_Q3_VELOCITY_FILTER_TAU_S,
        .maximum_angle_deg = BOARD_Q4_BALL_MAX_ANGLE_DEG,
        .response_delay_s = BOARD_BALL_Q3_RESPONSE_DELAY_S,
        .acceleration_unit_s2_per_deg =
            BOARD_BALL_Q3_ACCEL_UNIT_S2_PER_DEG,
        .safe_speed_ratio = BOARD_BALL_Q3_SAFE_SPEED_RATIO,
        .maximum_approach_speed_unit_s =
            BOARD_Q4_BALL_MAX_APPROACH_SPEED,
        .minimum_effective_angle_deg =
            BOARD_Q4_BALL_MIN_EFFECTIVE_ANGLE_DEG,
        .stiction_enter_speed_unit_s =
            BOARD_Q4_BALL_STICTION_ENTER_SPEED,
        .stiction_exit_speed_unit_s =
            BOARD_Q4_BALL_STICTION_EXIT_SPEED,
        .stiction_enter_deadband_unit =
            BOARD_Q4_BALL_STICTION_DEADBAND_UNIT,
        .stiction_release_deadband_unit =
            BOARD_Q4_BALL_STICTION_RELEASE_DEADBAND_UNIT,
        .stiction_boost_step_deg =
            BOARD_Q4_BALL_STICTION_BOOST_STEP_DEG,
        .stiction_boost_interval_s =
            BOARD_Q4_BALL_STICTION_BOOST_INTERVAL_S,
        .stiction_enabled = true,
        .escape = {
            .stall_detection_s =
                BOARD_Q4_BALL_ESCAPE_STALL_TIME_S,
            .stall_position_span_unit =
                BOARD_Q4_BALL_ESCAPE_POSITION_SPAN,
            .stall_min_error_unit =
                BOARD_Q4_BALL_ESCAPE_MIN_ERROR,
            .trigger_angle_deg =
                BOARD_Q4_BALL_ESCAPE_TRIGGER_ANGLE_DEG,
            .start_angle_deg =
                BOARD_Q4_BALL_ESCAPE_START_ANGLE_DEG,
            .boost_step_deg =
                BOARD_Q4_BALL_ESCAPE_STEP_DEG,
            .boost_interval_s =
                BOARD_Q4_BALL_ESCAPE_INTERVAL_S,
            .maximum_angle_deg =
                BOARD_Q4_BALL_ESCAPE_MAX_ANGLE_DEG,
            .release_motion_unit =
                BOARD_Q4_BALL_ESCAPE_RELEASE_MOTION,
            .release_blend_s =
                BOARD_Q4_BALL_ESCAPE_RELEASE_BLEND_S,
            .enabled = true
        },
        .motion = {
            .velocity_window_s =
                BOARD_Q4_BALL_VELOCITY_WINDOW_S,
            .velocity_min_span_s =
                BOARD_Q4_BALL_VELOCITY_MIN_SPAN_S,
            .velocity_filter_alpha =
                BOARD_Q4_BALL_VELOCITY_FILTER_ALPHA,
            .stationary_position_span_unit =
                BOARD_Q4_BALL_STATIONARY_SPAN,
            .brake_start_error_unit =
                BOARD_Q4_BALL_BRAKE_START_ERROR,
            .brake_full_error_unit =
                BOARD_Q4_BALL_BRAKE_FULL_ERROR,
            .brake_far_scale =
                BOARD_Q4_BALL_BRAKE_FAR_SCALE,
            .settled_enter_error_unit =
                BOARD_Q4_BALL_SETTLED_ENTER_ERROR,
            .settled_exit_error_unit =
                BOARD_Q4_BALL_SETTLED_EXIT_ERROR,
            .settled_max_speed_unit_s =
                BOARD_Q4_BALL_SETTLED_MAX_SPEED,
            .settled_confirm_s =
                BOARD_Q4_BALL_SETTLED_CONFIRM_S,
            .settled_fast_exit_speed_unit_s =
                BOARD_Q4_BALL_SETTLED_FAST_EXIT_SPEED,
            .settled_exit_confirm_s =
                BOARD_Q4_BALL_SETTLED_EXIT_CONFIRM_S,
            .settled_fast_exit_confirm_s =
                BOARD_Q4_BALL_SETTLED_FAST_CONFIRM_S,
            .settled_hold_angle_deg =
                BOARD_Q4_BALL_SETTLED_HOLD_ANGLE_DEG,
            .enabled = true
        }
    };

    (void)Params_Load(&g_app.params);
    AppInternal_ReconfigureControl(&g_app);
    g_app.selected = MODE_LINE_FAST;
    g_app.manual_duty = 100;
    g_app.imu_motor_duty = 0;
    g_app.speed_target = 250;
    g_app.pid_speed_target = 100;
    g_app.pid_yaw_target = 90.0f;
    g_app.pid_screen = PID_TUNE_SELECT;
    g_app.pid_control_running = false;
    g_app.pendulum_control_running = false;
    g_app.pendulum_level_pending = false;
    g_app.pendulum_stage = PENDULUM_TEST_IDLE;
    g_app.ball_control_running = false;
    g_app.ball_timeout = false;
    g_app.ball_stage = BALL_TEST_IDLE;
    g_app.q4_stage = Q4_STAGE_CENTERING;
    g_app.x42_target_cdeg = BOARD_PENDULUM_START_CDEG;
    g_app.boot_complete = false;
    g_app.boot_level_started = false;
    g_app.boot_level_complete = false;
    g_app.boot_level_failed = false;
    g_app.calibration_active = false;
    g_app.x42_angle_valid = false;
    g_app.boot_elapsed_ms = 0U;
    g_app.boot_result_hold_ms = 0U;
    g_app.boot_level_target_pulses = 0;
    g_app.oled_ok = OLED_Init();
    g_app.imu_ok = ICM42688_Init();
    Command_Init();
    BallControl_Init(&g_app.ball_control, &ball_config);
    BallControl_Init(&g_app.q4_ball_control, &q4_ball_config);
    VisionProtocol_Init(&g_app.vision);
    ImuHealth_StartBoot(g_app.imu_ok, g_app.oled_ok);
}

void AppInternal_CalibrateGyro(AppState *state)
{
    Motor_EmergencyStop();
    state->pid_control_running = false;
    state->line_control_running = false;
    state->line_waiting_imu = false;
    state->line_imu_misses = 0U;
    state->pendulum_control_running = false;
    state->pendulum_speed_target_mm_s = 0;
    state->pendulum_stage = PENDULUM_TEST_IDLE;
    state->ball_control_running = false;
    state->ball_stage = BALL_TEST_IDLE;
    state->q4_stage = Q4_STAGE_FAULT;
    AppPendulumTest_RequestLevel(state);
    state->running = false;
    if (!state->imu_ok) {
        UartLink_Puts(UART_LINK_RADIO, "ERR IMU\r\n");
        MenuUI_DrawMain(state->selected);
        return;
    }
    if (!ImuHealth_StartCalibration(state->oled_ok)) {
        UartLink_Puts(UART_LINK_RADIO, "ERR GYRO CAL BUSY\r\n");
        if (state->oled_ok) MenuUI_DrawMain(state->selected);
        return;
    }
    state->calibration_active = true;
}

void App_Service1ms(void)
{
    X42Feedback_Service1ms();
    X42Stepper_Service1ms();
    ImuHealth_Service1ms();
    service_boot(&g_app);
    service_manual_calibration(&g_app);
    AppInput_Service1ms(&g_app);
    AppPendulumTest_ServiceLevel1ms(&g_app);
}

void App_Service10ms(int32_t left_delta, int32_t right_delta)
{
    AppControl_Service10ms(&g_app, left_delta, right_delta);
}

void App_Service50ms(void)
{
    AppDisplay_Service50ms(&g_app);
}
