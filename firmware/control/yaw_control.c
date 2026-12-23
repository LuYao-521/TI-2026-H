#include "yaw_control.h"
#include "pid.h"

#include <math.h>

#define YAW_RATE_TARGET_LIMIT_DPS (120.0f)
#define YAW_DIFFERENTIAL_LIMIT_MM_S (250.0f)
#define STRAIGHT_CORRECTION_RATIO (0.8f)
#define STRAIGHT_CORRECTION_MIN_MM_S (30.0f)
#define STRAIGHT_CORRECTION_MAX_MM_S (120.0f)
#define TURN_DEADBAND_DEG (1.0f)

static PID g_angle;
static PID g_rate;

/**
************************************************************************
* @brief      对称限制浮点数绝对值
* @param      value：待限制数值
* @param      limit：允许的正负绝对值上限
* @retval     限制到 [-limit, limit] 后的数值
* @details    用于约束直线航向差速修正量
************************************************************************
**/
static float clamp(float value, float limit)
{
    if (value > limit) return limit;
    if (value < -limit) return -limit;
    return value;
}

void YawControl_Configure(float angle_kp, float angle_ki, float angle_kd,
                          float rate_kp, float rate_ki, float rate_kd)
{
    PID_Init(&g_angle, angle_kp, angle_ki, angle_kd, YAW_RATE_TARGET_LIMIT_DPS);
    PID_Init(&g_rate, rate_kp, rate_ki, rate_kd, YAW_DIFFERENTIAL_LIMIT_MM_S);
}

void YawControl_Reset(void)
{
    PID_Reset(&g_angle);
    PID_Reset(&g_rate);
}

YawControlOutput YawControl_UpdateStraight(float base_speed, float actual_yaw,
                                           float yaw_rate, float dt_s)
{
    YawControlOutput output;
    float correction_limit = fabsf(base_speed) * STRAIGHT_CORRECTION_RATIO;
    output.rate_target = PID_Update(&g_angle, 0.0f, actual_yaw, dt_s);
    output.differential = PID_Update(&g_rate, output.rate_target, yaw_rate, dt_s);
    if (correction_limit < STRAIGHT_CORRECTION_MIN_MM_S) {
        correction_limit = STRAIGHT_CORRECTION_MIN_MM_S;
    }
    if (correction_limit > STRAIGHT_CORRECTION_MAX_MM_S) {
        correction_limit = STRAIGHT_CORRECTION_MAX_MM_S;
    }
    output.differential = clamp(output.differential, correction_limit);
    return output;
}

/**
************************************************************************
* @brief      跟踪外部算法给出的目标航向角速度
* @param      target_rate：目标航向角速度，单位 deg/s
* @param      actual_rate：ICM42688P 实测航向角速度，单位 deg/s
* @param      differential_limit：允许的左右轮差速修正上限，单位 mm/s
* @param      dt_s：控制周期，单位 s
* @retval     限幅后的目标角速度和左右轮差速修正
* @details    仅使用角速度 PID，适合作为灰度循迹外环的陀螺仪内环
************************************************************************
**/
YawControlOutput YawControl_UpdateRate(float target_rate, float actual_rate,
                                       float differential_limit, float dt_s)
{
    YawControlOutput output;
    output.rate_target = clamp(target_rate, YAW_RATE_TARGET_LIMIT_DPS);
    differential_limit = fabsf(differential_limit);
    if (differential_limit > YAW_DIFFERENTIAL_LIMIT_MM_S) {
        differential_limit = YAW_DIFFERENTIAL_LIMIT_MM_S;
    }
    output.differential = PID_Update(
        &g_rate, output.rate_target, actual_rate, dt_s);
    output.differential = clamp(output.differential, differential_limit);
    return output;
}

YawControlOutput YawControl_UpdateTurn(float target_yaw, float actual_yaw,
                                       float yaw_rate, float dt_s)
{
    YawControlOutput output;
    float yaw_error = target_yaw - actual_yaw;
    if (fabsf(yaw_error) <= TURN_DEADBAND_DEG) {
        output.rate_target = 0.0f;
        PID_Reset(&g_angle);
        PID_Reset(&g_rate);
    } else {
        output.rate_target = PID_Update(&g_angle, target_yaw, actual_yaw, dt_s);
    }
    output.differential = PID_Update(&g_rate, output.rate_target, yaw_rate, dt_s);
    return output;
}
