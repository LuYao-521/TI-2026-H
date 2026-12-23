#include "pid.h"

void PID_Init(PID *pid, float kp, float ki, float kd, float limit)
{
    pid->kp = kp; pid->ki = ki; pid->kd = kd;
    pid->integral = 0.0f; pid->previous = 0.0f; pid->output_limit = limit;
}

float PID_Update(PID *pid, float target, float measured, float dt_s)
{
    float error = target - measured;
    float derivative = (dt_s > 0.0f) ? (error - pid->previous) / dt_s : 0.0f;
    float output;
    pid->integral += error * dt_s;
    output = pid->kp * error + pid->ki * pid->integral + pid->kd * derivative;
    if (output > pid->output_limit) {
        output = pid->output_limit;
        if (error > 0.0f) pid->integral -= error * dt_s;
    } else if (output < -pid->output_limit) {
        output = -pid->output_limit;
        if (error < 0.0f) pid->integral -= error * dt_s;
    }
    pid->previous = error;
    return output;
}

void PID_Reset(PID *pid)
{
    pid->integral = 0.0f;
    pid->previous = 0.0f;
}
