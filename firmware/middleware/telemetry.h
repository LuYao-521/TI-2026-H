#ifndef TELEMETRY_H
#define TELEMETRY_H

#include "icm42688.h"
#include "params.h"

typedef struct {
    float target_speed_mm_s;
    float left_speed_mm_s;
    float right_speed_mm_s;
    float speed_output_permille;
    float target_yaw_deg;
    float actual_yaw_deg;
    float target_yaw_rate_dps;
    float yaw_differential_mm_s;
} PidTelemetry;

typedef struct {
    float line_bits;
    float error;
    float correction_mm_s;
    float left_speed_mm_s;
    float right_speed_mm_s;
    float state_code;
    float target_yaw_rate_dps;
    float actual_yaw_rate_dps;
} LineTelemetry;

typedef struct {
    float stage_code;
    float target_speed_mm_s;
    float actual_speed_mm_s;
    float longitudinal_accel_raw_g;
    float longitudinal_accel_zeroed_g;
    float longitudinal_accel_filtered_g;
    float pipe_target_deg;
    float pipe_estimate_deg;
} PendulumControlTelemetry;

typedef struct {
    float stage_code;
    float target_x;
    float actual_x;
    float error;
    float velocity_unit_s;
    float pipe_target_deg;
    float elapsed_s;
    float result_code;
} BallControlTelemetry;

typedef struct {
    float stage_code;
    float distance_mm;
    float planned_speed_mm_s;
    float actual_speed_mm_s;
    float planned_accel_mm_s2;
    float imu_accel_g;
    float ball_x;
    float ball_velocity_unit_s;
    float feedforward_angle_deg;
    float feedback_angle_deg;
    float pipe_target_deg;
    float elapsed_s;
    float control_exec_max_us;
    float control_overrun_count;
    float imu_miss_count;
    float uart_tx_dropped_bytes;
    float line_bits;
    float line_error;
    float line_correction_mm_s;
    float target_yaw_rate_dps;
    float actual_yaw_rate_dps;
    float left_speed_mm_s;
    float right_speed_mm_s;
} Q4BalanceTelemetry;

typedef struct {
    Q4BalanceTelemetry balance;
    float q6_phase_code;
    float target_x;
    float error;
    float level_bias_deg;
} Q6BalanceTelemetry;

/**
************************************************************************
* @brief      发送八通道 IMU JustFloat 数据帧
* @param      imu：待发送的 IMU 数据
* @retval     void
* @details    通道顺序为三轴加速度、三轴角速度、温度和航向角
************************************************************************
**/
void Telemetry_SendImu(const ImuData *imu);

/**
************************************************************************
* @brief      发送八通道 PID JustFloat 数据帧
* @param      telemetry：待发送的 PID 目标、反馈和输出
* @retval     void
* @details    帧尾固定为 00 00 80 7F，可由 VOFA+ JustFloat 直接解析
************************************************************************
**/
void Telemetry_SendPid(const PidTelemetry *telemetry);

/**
************************************************************************
* @brief      发送八通道循迹 JustFloat 数据帧
* @param      telemetry：循迹位图、轮速、状态和角速度反馈
* @retval     void
* @details    保持36字节帧，使用角速度替换可由巡航速度与修正量推算的左右目标速度
************************************************************************
**/
void Telemetry_SendLine(const LineTelemetry *telemetry);

/**
************************************************************************
* @brief      发送八通道摆杆加速度前馈 JustFloat 数据帧
* @param      telemetry：测试阶段、车速、前向加速度和水管角度快照
* @retval     void
* @details    通道顺序固定，发送周期由应用层限制为 25 Hz，便于 VOFA+ 绘图和保存
************************************************************************
**/
void Telemetry_SendPendulumControl(
    const PendulumControlTelemetry *telemetry);

/**
************************************************************************
* @brief      发送八通道H题第三问滚球控制JustFloat数据帧
* @param      telemetry：阶段、目标位置、实际位置、速度、水管角度、时间和结果
* @retval     void
* @details    发送周期由应用层限制为25Hz，供Tools/BALL实时显示并保存CSV
************************************************************************
**/
void Telemetry_SendBallControl(
    const BallControlTelemetry *telemetry);

/**
************************************************************************
* @brief      发送二十三通道H题第四问平衡行驶JustFloat数据帧
* @param      telemetry：平衡、运行时间和循迹串级控制诊断快照
* @retval     void
* @details    十六路平衡数据后追加灰度误差、角速度目标与左右轮速等七路只读诊断量
************************************************************************
**/
void Telemetry_SendQ4Balance(
    const Q4BalanceTelemetry *telemetry);

/**
************************************************************************
* @brief      发送二十七通道H题第六问任意位置平衡循迹数据
* @param      telemetry：Q4/Q5基础诊断量及Q6阶段、目标位置、误差和机械基准
* @retval     void
* @details    仅Q6使用，不改变Q4/Q5既有二十三通道JustFloat协议
************************************************************************
**/
void Telemetry_SendQ6Balance(
    const Q6BalanceTelemetry *telemetry);

/**
************************************************************************
* @brief      发送当前九个 PID 参数文本帧
* @param      params：当前整车参数
* @retval     void
* @details    参数放大 1000 倍，以 P 开头的 CSV 文本格式发送
************************************************************************
**/
void Telemetry_SendPidParams(const AppParams *params);

/**
************************************************************************
* @brief      发送当前循迹参数文本帧
* @param      params：当前整车参数
* @retval     void
* @details    格式为L,Kp乘1000,Kd乘1000,FAST速度,BALANCE速度
************************************************************************
**/
void Telemetry_SendLineParams(const AppParams *params);

#endif
