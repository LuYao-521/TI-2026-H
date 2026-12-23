#include "pendulum_feedforward.h"

#include <math.h>
#include <stddef.h>

#define PENDULUM_FF_DEG_PER_G          (57.2957795f)
#define PENDULUM_FF_FILTER_TAU_S       (0.08f)
#define PENDULUM_FF_ACCEL_DEADBAND_G   (0.003f)
#define PENDULUM_FF_TARGET_TAU_S       (0.12f)
#define PENDULUM_FF_TARGET_SLEW_DEG_S  (2.0f)

/**
************************************************************************
* @brief      将浮点数限制在指定闭区间内
* @param      value：待限制的输入值
* @param      minimum：允许的最小值
* @param      maximum：允许的最大值
* @retval     限幅后的浮点数
* @details    供前馈低通系数和最终水管目标角度共用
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
* @brief      重置摆杆加速度前馈算法状态
* @param      feedforward：摆杆前馈算法上下文
* @retval     void
* @details    清除加速度零偏、滤波值和目标角度，供每次测试开始前调用
************************************************************************
**/
void PendulumFeedforward_Reset(PendulumFeedforward *feedforward)
{
    if (feedforward == NULL) {
        return;
    }
    *feedforward = (PendulumFeedforward){0};
}

/**
************************************************************************
* @brief      累加一帧静止状态下的前向加速度样本
* @param      feedforward：摆杆前馈算法上下文
* @param      longitudinal_accel_g：车体纵向加速度，单位 g
* @retval     void
* @details    只在车轮停止且车体静止的零偏采样阶段调用
************************************************************************
**/
void PendulumFeedforward_AddBiasSample(PendulumFeedforward *feedforward,
                                       float longitudinal_accel_g)
{
    if (feedforward == NULL || feedforward->bias_samples == UINT16_MAX) {
        return;
    }
    feedforward->bias_sum_g += longitudinal_accel_g;
    feedforward->bias_samples++;
}

/**
************************************************************************
* @brief      结束静止采样并计算本次测试的前向加速度零偏
* @param      feedforward：摆杆前馈算法上下文
* @retval     true 表示至少收到一个样本并成功建立零偏，false 表示无有效样本
* @details    零偏用于消除传感器安装倾斜和常值偏置，避免匀速时水管长期偏转
************************************************************************
**/
bool PendulumFeedforward_FinishBias(PendulumFeedforward *feedforward)
{
    if (feedforward == NULL || feedforward->bias_samples == 0U) {
        return false;
    }
    feedforward->bias_g =
        feedforward->bias_sum_g / (float)feedforward->bias_samples;
    feedforward->zeroed_accel_g = 0.0f;
    feedforward->filtered_accel_g = 0.0f;
    feedforward->target_angle_deg = 0.0f;
    feedforward->bias_valid = true;
    return true;
}

/**
************************************************************************
* @brief      根据前向加速度更新水管补偿目标角度
* @param      feedforward：摆杆前馈算法上下文
* @param      longitudinal_accel_g：经安装方向和符号修正后的纵向加速度，单位 g
* @param      dt_s：本次更新时间，单位 s
* @param      feedforward_gain：加速度前馈增益，标定初值为 0.5
* @param      max_angle_deg：本次测试允许的最大绝对水管角度
* @retval     经过零偏、低通、死区和限幅后的水管目标角度，单位 °
* @details    使用小角度线性换算生成原始前馈角，再通过目标低通和变化率限制抑制水管追逐振动
************************************************************************
**/
float PendulumFeedforward_Update(PendulumFeedforward *feedforward,
                                 float longitudinal_accel_g,
                                 float dt_s,
                                 float feedforward_gain,
                                 float max_angle_deg)
{
    float alpha;
    float filtered;
    float raw_target;
    float target_alpha;
    float low_pass_target;
    float target_delta;
    float maximum_delta;

    if (feedforward == NULL || !feedforward->bias_valid ||
        dt_s <= 0.0f || feedforward_gain < 0.0f ||
        max_angle_deg <= 0.0f) {
        return 0.0f;
    }

    feedforward->zeroed_accel_g =
        longitudinal_accel_g - feedforward->bias_g;
    alpha = clamp_float(
        dt_s / (PENDULUM_FF_FILTER_TAU_S + dt_s), 0.0f, 1.0f);
    feedforward->filtered_accel_g +=
        alpha * (feedforward->zeroed_accel_g -
                 feedforward->filtered_accel_g);
    filtered = feedforward->filtered_accel_g;
    if (fabsf(filtered) < PENDULUM_FF_ACCEL_DEADBAND_G) {
        filtered = 0.0f;
    }

    raw_target = clamp_float(
        filtered * PENDULUM_FF_DEG_PER_G * feedforward_gain,
        -max_angle_deg,
        max_angle_deg);
    target_alpha = clamp_float(
        dt_s / (PENDULUM_FF_TARGET_TAU_S + dt_s), 0.0f, 1.0f);
    low_pass_target = feedforward->target_angle_deg +
        target_alpha *
        (raw_target - feedforward->target_angle_deg);
    maximum_delta = PENDULUM_FF_TARGET_SLEW_DEG_S * dt_s;
    target_delta = clamp_float(
        low_pass_target - feedforward->target_angle_deg,
        -maximum_delta,
        maximum_delta);
    feedforward->target_angle_deg = clamp_float(
        feedforward->target_angle_deg + target_delta,
        -max_angle_deg,
        max_angle_deg);
    return feedforward->target_angle_deg;
}
