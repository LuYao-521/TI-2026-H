#ifndef PENDULUM_FEEDFORWARD_H
#define PENDULUM_FEEDFORWARD_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float bias_sum_g;
    float bias_g;
    float zeroed_accel_g;
    float filtered_accel_g;
    float target_angle_deg;
    uint16_t bias_samples;
    bool bias_valid;
} PendulumFeedforward;

/**
************************************************************************
* @brief      重置摆杆加速度前馈算法状态
* @param      feedforward：摆杆前馈算法上下文
* @retval     void
* @details    清除加速度零偏、滤波值和目标角度，供每次测试开始前调用
************************************************************************
**/
void PendulumFeedforward_Reset(PendulumFeedforward *feedforward);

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
                                       float longitudinal_accel_g);

/**
************************************************************************
* @brief      结束静止采样并计算本次测试的前向加速度零偏
* @param      feedforward：摆杆前馈算法上下文
* @retval     true 表示至少收到一个样本并成功建立零偏，false 表示无有效样本
* @details    零偏用于消除传感器安装倾斜和常值偏置，避免匀速时水管长期偏转
************************************************************************
**/
bool PendulumFeedforward_FinishBias(PendulumFeedforward *feedforward);

/**
************************************************************************
* @brief      根据前向加速度更新水管补偿目标角度
* @param      feedforward：摆杆前馈算法上下文
* @param      longitudinal_accel_g：经安装方向和符号修正后的纵向加速度，单位 g
* @param      dt_s：本次更新时间，单位 s
* @param      feedforward_gain：加速度前馈增益，标定初值为 0.5
* @param      max_angle_deg：本次测试允许的最大绝对水管角度
* @retval     经过零偏、低通、死区和限幅后的水管目标角度，单位 °
* @details    使用小角度线性换算、目标低通和变化率限制生成平滑前馈角
************************************************************************
**/
float PendulumFeedforward_Update(PendulumFeedforward *feedforward,
                                 float longitudinal_accel_g,
                                 float dt_s,
                                 float feedforward_gain,
                                 float max_angle_deg);

#endif
