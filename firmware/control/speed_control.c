#include "speed_control.h"
#include "pid.h"

static PID g_left;
static PID g_right;

void SpeedControl_Configure(float kp, float ki, float kd, float output_limit)
{
    PID_Init(&g_left, kp, ki, kd, output_limit);
    PID_Init(&g_right, kp, ki, kd, output_limit);
}

void SpeedControl_Reset(void)
{
    PID_Reset(&g_left);
    PID_Reset(&g_right);
}

SpeedControlOutput SpeedControl_Update(float left_target, float right_target,
                                       float left_speed, float right_speed,
                                       float dt_s)
{
    SpeedControlOutput output;
    output.left = PID_Update(&g_left, left_target, left_speed, dt_s);
    output.right = PID_Update(&g_right, right_target, right_speed, dt_s);
    return output;
}
