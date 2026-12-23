#include "ball_control.h"

#include <math.h>
#include <stddef.h>

static void reset_stall_window(BallControl *control);

/**
************************************************************************
* @brief      将浮点数限制在指定闭区间
* @param      value：待限制数值
* @param      minimum：允许的最小值
* @param      maximum：允许的最大值
* @retval     限幅后的浮点数
* @details    供微分滤波系数和最终水管角度共同使用
************************************************************************
**/
static float clamp_float(float value, float minimum, float maximum)
{
    if (value < minimum) {
        return minimum;
    }
    if (value > maximum) {
        return maximum;
    }
    return value;
}

/**
************************************************************************
* @brief      清除窗口线性回归测速历史
* @param      control：钢球位置控制器上下文
* @retval     void
* @details    视觉首帧、长时间断帧或控制器复位后调用，避免旧样本污染新速度
************************************************************************
**/
static void reset_velocity_window(BallControl *control)
{
    control->velocity_sample_count = 0U;
    control->velocity_clock_s = 0.0f;
    control->filtered_velocity_unit_s = 0.0f;
}

/**
************************************************************************
* @brief      使用短窗口线性回归估算钢球速度
* @param      control：钢球位置控制器上下文
* @param      actual_x：当前视觉位置
* @param      dt_s：相邻有效视觉帧时间，单位秒
* @retval     滤波后的钢球速度，单位为视觉单位每秒
* @details    固定容量窗口兼容不等帧间隔；窗口位置极差不超过量化阈值时速度归零
************************************************************************
**/
static float update_regression_velocity(BallControl *control,
                                        float actual_x,
                                        float dt_s)
{
    const BallControlMotionConfig *config =
        &control->config.motion;
    uint8_t index;
    uint8_t sample_count;
    float maximum_gap_s = config->velocity_window_s;
    float mean_time = 0.0f;
    float mean_x = 0.0f;
    float denominator = 0.0f;
    float numerator = 0.0f;
    float minimum_x;
    float maximum_x;
    float regression_velocity;

    if (maximum_gap_s < 0.15f) {
        maximum_gap_s = 0.15f;
    }
    if (!control->velocity_initialized || dt_s > maximum_gap_s) {
        reset_velocity_window(control);
        control->velocity_initialized = true;
    } else {
        control->velocity_clock_s += dt_s;
    }

    if (control->velocity_sample_count >=
        BALL_CONTROL_VELOCITY_SAMPLE_CAPACITY) {
        for (index = 1U;
             index < BALL_CONTROL_VELOCITY_SAMPLE_CAPACITY;
             index++) {
            control->velocity_sample_time_s[index - 1U] =
                control->velocity_sample_time_s[index];
            control->velocity_sample_x[index - 1U] =
                control->velocity_sample_x[index];
        }
        control->velocity_sample_count--;
    }
    index = control->velocity_sample_count;
    control->velocity_sample_time_s[index] =
        control->velocity_clock_s;
    control->velocity_sample_x[index] = actual_x;
    control->velocity_sample_count++;

    while (control->velocity_sample_count > 2U &&
           control->velocity_sample_time_s[0] <
               control->velocity_clock_s -
                   config->velocity_window_s) {
        for (index = 1U;
             index < control->velocity_sample_count;
             index++) {
            control->velocity_sample_time_s[index - 1U] =
                control->velocity_sample_time_s[index];
            control->velocity_sample_x[index - 1U] =
                control->velocity_sample_x[index];
        }
        control->velocity_sample_count--;
    }

    sample_count = control->velocity_sample_count;
    if (sample_count < 3U ||
        control->velocity_sample_time_s[sample_count - 1U] -
            control->velocity_sample_time_s[0] <
                config->velocity_min_span_s) {
        control->previous_x = actual_x;
        return control->filtered_velocity_unit_s;
    }
    minimum_x = control->velocity_sample_x[0];
    maximum_x = minimum_x;
    for (index = 0U; index < sample_count; index++) {
        mean_time += control->velocity_sample_time_s[index];
        mean_x += control->velocity_sample_x[index];
        if (control->velocity_sample_x[index] < minimum_x) {
            minimum_x = control->velocity_sample_x[index];
        }
        if (control->velocity_sample_x[index] > maximum_x) {
            maximum_x = control->velocity_sample_x[index];
        }
    }
    mean_time /= (float)sample_count;
    mean_x /= (float)sample_count;
    for (index = 0U; index < sample_count; index++) {
        float centered_time =
            control->velocity_sample_time_s[index] - mean_time;
        denominator += centered_time * centered_time;
        numerator += centered_time *
            (control->velocity_sample_x[index] - mean_x);
    }
    if (denominator <= 1.0e-12f ||
        maximum_x - minimum_x <=
            config->stationary_position_span_unit) {
        regression_velocity = 0.0f;
    } else {
        regression_velocity = numerator / denominator;
    }
    control->filtered_velocity_unit_s +=
        config->velocity_filter_alpha *
        (regression_velocity -
         control->filtered_velocity_unit_s);
    control->previous_x = actual_x;
    return control->filtered_velocity_unit_s;
}

/**
************************************************************************
* @brief      计算朝目标滚动时的距离分段速度阻尼比例
* @param      control：钢球位置控制器上下文
* @param      distance：目标位置误差绝对值
* @retval     速度阻尼比例，范围为远端比例至1
* @details    远离目标且方向正确时减少提前刹车，接近目标或运动方向错误时使用完整阻尼
************************************************************************
**/
static float target_brake_scale(const BallControl *control,
                                float distance)
{
    const BallControlMotionConfig *config =
        &control->config.motion;
    float approach_fraction;

    if (!config->enabled ||
        control->error * control->filtered_velocity_unit_s <= 0.0f) {
        return 1.0f;
    }
    if (distance >= config->brake_start_error_unit) {
        return config->brake_far_scale;
    }
    if (distance <= config->brake_full_error_unit) {
        return 1.0f;
    }
    approach_fraction =
        (config->brake_start_error_unit - distance) /
        (config->brake_start_error_unit -
         config->brake_full_error_unit);
    return config->brake_far_scale +
        (1.0f - config->brake_far_scale) *
        approach_fraction;
}

/**
************************************************************************
* @brief      执行中心稳定保持及迟滞退出状态机
* @param      control：钢球位置控制器上下文
* @param      distance：目标位置误差绝对值
* @param      absolute_velocity：钢球速度绝对值
* @param      normal_angle_deg：连续闭环输出角度
* @param      dt_s：相邻有效视觉帧时间，单位秒
* @retval     稳定保持处理后的反馈角度
* @details    中心低速持续满足条件后保持中性角；真实偏移或快速运动持续确认后恢复闭环
************************************************************************
**/
static float apply_settled_hold(BallControl *control,
                                float distance,
                                float absolute_velocity,
                                float normal_angle_deg,
                                float dt_s)
{
    const BallControlMotionConfig *config =
        &control->config.motion;
    bool fast_exit;

    if (!config->enabled) {
        control->settled_active = false;
        control->settled_elapsed_s = 0.0f;
        control->settled_exit_elapsed_s = 0.0f;
        control->settled_fast_exit_elapsed_s = 0.0f;
        return normal_angle_deg;
    }

    if (control->settled_active) {
        fast_exit = absolute_velocity >=
            config->settled_fast_exit_speed_unit_s;
        if (distance <= config->settled_exit_error_unit &&
            !fast_exit) {
            control->settled_exit_elapsed_s = 0.0f;
            control->settled_fast_exit_elapsed_s = 0.0f;
            return config->settled_hold_angle_deg;
        }
        if (fast_exit) {
            control->settled_fast_exit_elapsed_s += dt_s;
            control->settled_exit_elapsed_s = 0.0f;
            if (control->settled_fast_exit_elapsed_s <
                config->settled_fast_exit_confirm_s) {
                return config->settled_hold_angle_deg;
            }
        } else {
            control->settled_exit_elapsed_s += dt_s;
            control->settled_fast_exit_elapsed_s = 0.0f;
            if (control->settled_exit_elapsed_s <
                config->settled_exit_confirm_s) {
                return config->settled_hold_angle_deg;
            }
        }
        control->settled_active = false;
        control->settled_elapsed_s = 0.0f;
        control->settled_exit_elapsed_s = 0.0f;
        control->settled_fast_exit_elapsed_s = 0.0f;
    }

    if (!control->escape_active &&
        !control->escape_release_active &&
        distance <= config->settled_enter_error_unit &&
        absolute_velocity <= config->settled_max_speed_unit_s) {
        control->settled_elapsed_s += dt_s;
        if (control->settled_elapsed_s >=
            config->settled_confirm_s) {
            control->settled_active = true;
            control->stiction_active = false;
            control->stiction_elapsed_s = 0.0f;
            control->escape_jammed = false;
            reset_stall_window(control);
            return config->settled_hold_angle_deg;
        }
    } else {
        control->settled_elapsed_s = 0.0f;
    }
    return normal_angle_deg;
}

/**
************************************************************************
* @brief      清除钢球静止检测窗口
* @param      control：钢球位置控制器上下文
* @retval     void
* @details    清空窗口极值和累计时间，使下一帧视觉位置成为新窗口起点
************************************************************************
**/
static void reset_stall_window(BallControl *control)
{
    control->stall_min_x = 0.0f;
    control->stall_max_x = 0.0f;
    control->stall_elapsed_s = 0.0f;
    control->stall_tracking = false;
}

/**
************************************************************************
* @brief      执行非阻塞钢球脱困状态机
* @param      control：钢球位置控制器上下文
* @param      actual_x：当前视觉位置
* @param      distance：目标位置误差绝对值
* @param      normal_angle_deg：常规位置速度串级控制器输出角度
* @param      dt_s：相邻有效视觉帧时间，单位秒
* @retval     脱困处理后的水管目标角度，单位度
* @details    常规输出饱和且钢球持续不动时逐级增加倾角；确认向目标移动后平滑退回常规控制
************************************************************************
**/
static float apply_escape_control(BallControl *control,
                                  float actual_x,
                                  float distance,
                                  float normal_angle_deg,
                                  float dt_s)
{
    const BallControlEscapeConfig *config =
        &control->config.escape;
    float angle_magnitude;
    float boost_steps;
    float progress;
    float alpha;
    float normal_magnitude;
    bool trigger_ready;

    if (!config->enabled) {
        control->escape_active = false;
        control->escape_release_active = false;
        control->escape_jammed = false;
        control->escape_command_angle_deg = 0.0f;
        reset_stall_window(control);
        return normal_angle_deg;
    }

    if (control->escape_active) {
        progress = control->escape_start_distance_unit - distance;
        if (progress >= config->release_motion_unit ||
            (control->error >= 0.0f ? -1.0f : 1.0f) !=
                control->escape_angle_sign) {
            control->escape_active = false;
            control->escape_jammed = false;
            control->escape_release_active = true;
            control->escape_release_elapsed_s = 0.0f;
            control->escape_release_start_angle_deg =
                control->escape_command_angle_deg;
            reset_stall_window(control);
        } else {
            control->escape_elapsed_s += dt_s;
            boost_steps = floorf(control->escape_elapsed_s /
                                 config->boost_interval_s);
            angle_magnitude = config->start_angle_deg +
                boost_steps * config->boost_step_deg;
            if (angle_magnitude >= config->maximum_angle_deg) {
                angle_magnitude = config->maximum_angle_deg;
                control->escape_jammed = true;
            }
            control->escape_command_angle_deg =
                control->escape_angle_sign * angle_magnitude;
            return control->escape_command_angle_deg;
        }
    }

    if (control->escape_release_active) {
        control->escape_release_elapsed_s += dt_s;
        alpha = clamp_float(control->escape_release_elapsed_s /
                            config->release_blend_s, 0.0f, 1.0f);
        normal_angle_deg =
            control->escape_release_start_angle_deg +
            alpha * (normal_angle_deg -
                     control->escape_release_start_angle_deg);
        if (alpha >= 1.0f) {
            control->escape_release_active = false;
        }
        return normal_angle_deg;
    }

    normal_magnitude = normal_angle_deg >= 0.0f ?
        normal_angle_deg : -normal_angle_deg;
    trigger_ready = normal_magnitude >=
        config->trigger_angle_deg;
    if (distance > config->stall_min_error_unit &&
        trigger_ready) {
        if (!control->stall_tracking) {
            control->stall_min_x = actual_x;
            control->stall_max_x = actual_x;
            control->stall_elapsed_s = 0.0f;
            control->stall_tracking = true;
        } else {
            if (actual_x < control->stall_min_x) {
                control->stall_min_x = actual_x;
            }
            if (actual_x > control->stall_max_x) {
                control->stall_max_x = actual_x;
            }
            if (control->stall_max_x - control->stall_min_x >
                config->stall_position_span_unit) {
                control->stall_min_x = actual_x;
                control->stall_max_x = actual_x;
                control->stall_elapsed_s = 0.0f;
            } else {
                control->stall_elapsed_s += dt_s;
            }
        }
        if (control->stall_elapsed_s >= config->stall_detection_s) {
            control->escape_active = true;
            control->escape_jammed = false;
            control->escape_elapsed_s = 0.0f;
            control->escape_start_distance_unit = distance;
            control->escape_angle_sign =
                control->error >= 0.0f ? -1.0f : 1.0f;
            reset_stall_window(control);
            control->escape_command_angle_deg =
                control->escape_angle_sign *
                config->start_angle_deg;
            return control->escape_command_angle_deg;
        }
    } else {
        reset_stall_window(control);
    }
    return normal_angle_deg;
}

/**
************************************************************************
* @brief      判断钢球控制器配置是否可以安全使用
* @param      config：待检查的控制器配置
* @retval     true表示参数有效，false表示存在负增益或无效限幅
* @details    基础控制参数始终校验；只有启用静摩擦补偿时才要求补偿参数有效
************************************************************************
**/
static bool config_is_valid(const BallControlConfig *config)
{
    bool basic_valid = config != NULL &&
        config->kp_deg_per_unit >= 0.0f &&
        config->kd_deg_per_unit_per_s > 0.0f &&
        config->velocity_filter_tau_s > 0.0f &&
        config->maximum_angle_deg > 0.0f &&
        config->response_delay_s >= 0.0f &&
        config->acceleration_unit_s2_per_deg > 0.0f &&
        config->safe_speed_ratio > 0.0f &&
        config->safe_speed_ratio <= 1.0f &&
        config->maximum_approach_speed_unit_s > 0.0f;

    if (!basic_valid) {
        return false;
    }
    if (config->stiction_enabled &&
        !(config->minimum_effective_angle_deg > 0.0f &&
          config->minimum_effective_angle_deg <=
              config->maximum_angle_deg &&
          config->stiction_enter_speed_unit_s >= 0.0f &&
          config->stiction_exit_speed_unit_s >
              config->stiction_enter_speed_unit_s &&
          config->stiction_enter_deadband_unit >= 0.0f &&
          config->stiction_release_deadband_unit >= 0.0f &&
          config->stiction_release_deadband_unit <=
              config->stiction_enter_deadband_unit &&
          config->stiction_boost_step_deg > 0.0f &&
          config->stiction_boost_interval_s > 0.0f)) {
        return false;
    }
    if (config->escape.enabled &&
        !(config->escape.stall_detection_s > 0.0f &&
          config->escape.stall_position_span_unit >= 0.0f &&
          config->escape.stall_min_error_unit >= 0.0f &&
          config->escape.trigger_angle_deg > 0.0f &&
          config->escape.trigger_angle_deg <=
              config->escape.start_angle_deg &&
          config->escape.start_angle_deg >
              config->maximum_angle_deg &&
          config->escape.boost_step_deg > 0.0f &&
          config->escape.boost_interval_s > 0.0f &&
          config->escape.maximum_angle_deg >=
              config->escape.start_angle_deg &&
          config->escape.release_motion_unit > 0.0f &&
          config->escape.release_blend_s > 0.0f)) {
        return false;
    }
    if (config->motion.enabled &&
        !(config->motion.velocity_window_s > 0.0f &&
          config->motion.velocity_min_span_s > 0.0f &&
          config->motion.velocity_min_span_s <=
              config->motion.velocity_window_s &&
          config->motion.velocity_filter_alpha > 0.0f &&
          config->motion.velocity_filter_alpha <= 1.0f &&
          config->motion.stationary_position_span_unit >= 0.0f &&
          config->motion.brake_start_error_unit >
              config->motion.brake_full_error_unit &&
          config->motion.brake_full_error_unit >= 0.0f &&
          config->motion.brake_far_scale > 0.0f &&
          config->motion.brake_far_scale <= 1.0f &&
          config->motion.settled_enter_error_unit >= 0.0f &&
          config->motion.settled_exit_error_unit >=
              config->motion.settled_enter_error_unit &&
          config->motion.settled_max_speed_unit_s >= 0.0f &&
          config->motion.settled_confirm_s > 0.0f &&
          config->motion.settled_fast_exit_speed_unit_s >
              config->motion.settled_max_speed_unit_s &&
          config->motion.settled_exit_confirm_s > 0.0f &&
          config->motion.settled_fast_exit_confirm_s > 0.0f &&
          config->motion.settled_hold_angle_deg <=
              config->maximum_angle_deg &&
          config->motion.settled_hold_angle_deg >=
              -config->maximum_angle_deg)) {
        return false;
    }
    return true;
}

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
                      const BallControlConfig *config)
{
    if (control == NULL) {
        return;
    }
    *control = (BallControl){0};
    if (config_is_valid(config)) {
        control->config = *config;
    }
}

/**
************************************************************************
* @brief      清除钢球位置外环的速度估计和历史输出
* @param      control：钢球位置控制器上下文
* @retval     void
* @details    每次开始新的滚球测试或视觉重新捕获后调用，避免旧微分量冲击水管
************************************************************************
**/
void BallControl_Reset(BallControl *control)
{
    BallControlConfig config;

    if (control == NULL) {
        return;
    }
    config = control->config;
    *control = (BallControl){0};
    control->config = config;
}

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
                                     float dt_s)
{
    BallControlOutput output = {0};
    float raw_velocity;
    float alpha;
    float distance;
    float maximum_acceleration;
    float delayed_velocity;
    float position_velocity;
    float safe_velocity;
    float target_velocity_magnitude;
    float absolute_velocity;
    float stiction_angle_sign;
    float stiction_boost_steps;
    float stiction_angle_magnitude;
    float brake_scale;

    if (control == NULL || !config_is_valid(&control->config) ||
        dt_s <= 0.0f) {
        return output;
    }

    control->error = target_x - actual_x;
    if (control->config.motion.enabled) {
        (void)update_regression_velocity(
            control, actual_x, dt_s);
    } else if (!control->velocity_initialized) {
        control->previous_x = actual_x;
        control->filtered_velocity_unit_s = 0.0f;
        control->velocity_initialized = true;
    } else {
        raw_velocity = (actual_x - control->previous_x) / dt_s;
        alpha = clamp_float(
            dt_s / (control->config.velocity_filter_tau_s + dt_s),
            0.0f, 1.0f);
        control->filtered_velocity_unit_s += alpha *
            (raw_velocity - control->filtered_velocity_unit_s);
        control->previous_x = actual_x;
    }

    distance = control->error >= 0.0f ?
        control->error : -control->error;
    maximum_acceleration =
        control->config.acceleration_unit_s2_per_deg *
        control->config.maximum_angle_deg;
    delayed_velocity =
        maximum_acceleration * control->config.response_delay_s;
    safe_velocity = sqrtf(
        delayed_velocity * delayed_velocity +
        2.0f * maximum_acceleration * distance) -
        delayed_velocity;
    safe_velocity *= control->config.safe_speed_ratio;
    position_velocity =
        (control->config.kp_deg_per_unit /
         control->config.kd_deg_per_unit_per_s) * distance;
    target_velocity_magnitude = position_velocity;
    if (target_velocity_magnitude > safe_velocity) {
        target_velocity_magnitude = safe_velocity;
    }
    if (target_velocity_magnitude >
        control->config.maximum_approach_speed_unit_s) {
        target_velocity_magnitude =
            control->config.maximum_approach_speed_unit_s;
    }
    control->safe_velocity_unit_s = safe_velocity;
    control->target_velocity_unit_s = control->error >= 0.0f ?
        target_velocity_magnitude : -target_velocity_magnitude;
    brake_scale = target_brake_scale(control, distance);
    control->target_angle_deg =
        control->config.kd_deg_per_unit_per_s *
        (brake_scale * control->filtered_velocity_unit_s -
         control->target_velocity_unit_s);
    absolute_velocity = control->filtered_velocity_unit_s >= 0.0f ?
        control->filtered_velocity_unit_s :
        -control->filtered_velocity_unit_s;
    if (control->config.stiction_enabled) {
        stiction_angle_sign =
            control->error >= 0.0f ? -1.0f : 1.0f;
        if (control->stiction_active &&
            (distance <=
                 control->config.stiction_release_deadband_unit ||
             absolute_velocity >=
                 control->config.stiction_exit_speed_unit_s ||
             stiction_angle_sign !=
                 control->stiction_angle_sign)) {
            control->stiction_active = false;
            control->stiction_elapsed_s = 0.0f;
        }
        if (!control->stiction_active &&
            distance >
                control->config.stiction_enter_deadband_unit &&
            absolute_velocity <=
                control->config.stiction_enter_speed_unit_s &&
            control->target_angle_deg <
                control->config.minimum_effective_angle_deg &&
            control->target_angle_deg >
                -control->config.minimum_effective_angle_deg) {
            control->stiction_active = true;
            control->stiction_angle_sign = stiction_angle_sign;
            control->stiction_elapsed_s = 0.0f;
        }
    } else {
        control->stiction_active = false;
        control->stiction_elapsed_s = 0.0f;
    }
    if (control->stiction_active) {
        control->stiction_elapsed_s += dt_s;
        stiction_boost_steps = floorf(
            control->stiction_elapsed_s /
            control->config.stiction_boost_interval_s);
        stiction_angle_magnitude =
            control->config.minimum_effective_angle_deg +
            stiction_boost_steps *
                control->config.stiction_boost_step_deg;
        if (stiction_angle_magnitude >
            control->config.maximum_angle_deg) {
            stiction_angle_magnitude =
                control->config.maximum_angle_deg;
        }
        control->target_angle_deg =
            control->stiction_angle_sign *
            stiction_angle_magnitude;
    }
    control->target_angle_deg = clamp_float(
        control->target_angle_deg,
        -control->config.maximum_angle_deg,
        control->config.maximum_angle_deg);
    control->target_angle_deg = apply_settled_hold(
        control, distance, absolute_velocity,
        control->target_angle_deg, dt_s);
    control->target_angle_deg = apply_escape_control(
        control, actual_x, distance, control->target_angle_deg, dt_s);

    output.error = control->error;
    output.velocity_unit_s = control->filtered_velocity_unit_s;
    output.target_angle_deg = control->target_angle_deg;
    output.escape_active = control->escape_active;
    output.escape_jammed = control->escape_jammed;
    output.settled_active = control->settled_active;
    return output;
}
