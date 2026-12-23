#ifndef BALL_CONTROL_H
#define BALL_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

#define BALL_CONTROL_VELOCITY_SAMPLE_CAPACITY (8U)

typedef struct {
    float velocity_window_s;
    float velocity_min_span_s;
    float velocity_filter_alpha;
    float stationary_position_span_unit;
    float brake_start_error_unit;
    float brake_full_error_unit;
    float brake_far_scale;
    float settled_enter_error_unit;
    float settled_exit_error_unit;
    float settled_max_speed_unit_s;
    float settled_confirm_s;
    float settled_fast_exit_speed_unit_s;
    float settled_exit_confirm_s;
    float settled_fast_exit_confirm_s;
    float settled_hold_angle_deg;
    bool enabled;
} BallControlMotionConfig;

typedef struct {
    float stall_detection_s;
    float stall_position_span_unit;
    float stall_min_error_unit;
    float trigger_angle_deg;
    float start_angle_deg;
    float boost_step_deg;
    float boost_interval_s;
    float maximum_angle_deg;
    float release_motion_unit;
    float release_blend_s;
    bool enabled;
} BallControlEscapeConfig;

typedef struct {
    float kp_deg_per_unit;
    float kd_deg_per_unit_per_s;
    float velocity_filter_tau_s;
    float maximum_angle_deg;
    float response_delay_s;
    float acceleration_unit_s2_per_deg;
    float safe_speed_ratio;
    float maximum_approach_speed_unit_s;
    float minimum_effective_angle_deg;
    float stiction_enter_speed_unit_s;
    float stiction_exit_speed_unit_s;
    float stiction_enter_deadband_unit;
    float stiction_release_deadband_unit;
    float stiction_boost_step_deg;
    float stiction_boost_interval_s;
    bool stiction_enabled;
    BallControlEscapeConfig escape;
    BallControlMotionConfig motion;
} BallControlConfig;

typedef struct {
    BallControlConfig config;
    float filtered_velocity_unit_s;
    float target_angle_deg;
    float target_velocity_unit_s;
    float safe_velocity_unit_s;
    float error;
    float previous_x;
    float stiction_angle_sign;
    float stiction_elapsed_s;
    float stall_min_x;
    float stall_max_x;
    float stall_elapsed_s;
    float escape_start_distance_unit;
    float escape_elapsed_s;
    float escape_release_elapsed_s;
    float escape_release_start_angle_deg;
    float escape_angle_sign;
    float escape_command_angle_deg;
    float velocity_sample_time_s[
        BALL_CONTROL_VELOCITY_SAMPLE_CAPACITY];
    float velocity_sample_x[
        BALL_CONTROL_VELOCITY_SAMPLE_CAPACITY];
    float velocity_clock_s;
    float settled_elapsed_s;
    float settled_exit_elapsed_s;
    float settled_fast_exit_elapsed_s;
    uint8_t velocity_sample_count;
    bool velocity_initialized;
    bool stiction_active;
    bool stall_tracking;
    bool escape_active;
    bool escape_release_active;
    bool escape_jammed;
    bool settled_active;
} BallControl;

typedef struct {
    float error;
    float velocity_unit_s;
    float target_angle_deg;
    bool escape_active;
    bool escape_jammed;
    bool settled_active;
} BallControlOutput;

/**
************************************************************************
* @brief      初始化钢球位置外环控制器
* @param      control：钢球位置控制器上下文
* @param      config：位置比例、速度阻尼、滤波时间常数和角度限幅
* @retval     void
* @details    正水管角会使视觉X减小，因此控制器内部固定采用反向位置增益
************************************************************************
**/
void BallControl_Init(BallControl *control,
                      const BallControlConfig *config);

/**
************************************************************************
* @brief      清除钢球位置外环的速度估计和历史输出
* @param      control：钢球位置控制器上下文
* @retval     void
* @details    每次开始新的滚球测试或视觉重新捕获后调用，避免旧微分量冲击水管
************************************************************************
**/
void BallControl_Reset(BallControl *control);

/**
************************************************************************
* @brief      根据新视觉帧更新钢球位置与速度串级控制
* @param      control：钢球位置控制器上下文
* @param      target_x：目标视觉位置，中心为0，左侧电机端为正
* @param      actual_x：当前视觉位置
* @param      dt_s：相邻有效视觉帧时间，单位s
* @retval     包含位置误差、滤波速度和水管目标角度的控制输出
* @details    位置误差先转换为安全目标速度，速度误差生成水管角；低速静止且误差超限时用带迟滞的最小有效倾角克服静摩擦
************************************************************************
**/
BallControlOutput BallControl_Update(BallControl *control,
                                     float target_x,
                                     float actual_x,
                                     float dt_s);

#endif
