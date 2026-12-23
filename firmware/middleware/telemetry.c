#include "telemetry.h"
#include "uart_link.h"

#include <stdint.h>

#define TELEMETRY_MAX_CHANNELS (27U)

/**
************************************************************************
* @brief      发送一至二十七通道 VOFA+ JustFloat 数据帧
* @param      values：待发送的单精度浮点通道数组
* @param      count：有效通道数量，范围一至二十七
* @retval     void
* @details    按 MCU 小端字节序发送有效载荷并追加标准 JustFloat 帧尾
************************************************************************
**/
static void send_justfloat(const float *values, uint8_t count)
{
    union {
        float values[TELEMETRY_MAX_CHANNELS];
        uint8_t bytes[TELEMETRY_MAX_CHANNELS * sizeof(float)];
    } payload;
    static const uint8_t tail[4] = {0x00U, 0x00U, 0x80U, 0x7FU};
    uint8_t frame[sizeof(payload.bytes) + sizeof(tail)];
    uint8_t i;
    uint8_t byte_index;
    uint8_t payload_bytes;

    if (values == NULL || count == 0U ||
        count > TELEMETRY_MAX_CHANNELS) {
        return;
    }
    payload_bytes = (uint8_t)(count * sizeof(float));
    for (i = 0U; i < count; i++) payload.values[i] = values[i];
    for (byte_index = 0U;
         byte_index < payload_bytes;
         byte_index++) {
        frame[byte_index] = payload.bytes[byte_index];
    }
    for (byte_index = 0U; byte_index < sizeof(tail); byte_index++) {
        frame[payload_bytes + byte_index] = tail[byte_index];
    }
    (void)UartLink_WriteAtomic(
        UART_LINK_RADIO, frame, payload_bytes + sizeof(tail));
}

void Telemetry_SendImu(const ImuData *imu)
{
    const float values[8] = {
        imu->accel_x_g, imu->accel_y_g, imu->accel_z_g,
        imu->gyro_x_dps, imu->gyro_y_dps, imu->gyro_z_dps,
        imu->temperature_c, imu->yaw_deg
    };
    send_justfloat(values, 8U);
}

void Telemetry_SendPid(const PidTelemetry *telemetry)
{
    const float values[8] = {
        telemetry->target_speed_mm_s,
        telemetry->left_speed_mm_s,
        telemetry->right_speed_mm_s,
        telemetry->speed_output_permille,
        telemetry->target_yaw_deg,
        telemetry->actual_yaw_deg,
        telemetry->target_yaw_rate_dps,
        telemetry->yaw_differential_mm_s
    };
    send_justfloat(values, 8U);
}

void Telemetry_SendLine(const LineTelemetry *telemetry)
{
    const float values[8] = {
        telemetry->line_bits,
        telemetry->error,
        telemetry->correction_mm_s,
        telemetry->left_speed_mm_s,
        telemetry->right_speed_mm_s,
        telemetry->state_code,
        telemetry->target_yaw_rate_dps,
        telemetry->actual_yaw_rate_dps
    };
    send_justfloat(values, 8U);
}

/**
************************************************************************
* @brief      发送八通道摆杆加速度前馈 JustFloat 数据帧
* @param      telemetry：测试阶段、车速、前向加速度和水管角度快照
* @retval     void
* @details    通道为阶段、目标/实际速度、原始/去零偏/滤波加速度、目标/当前水管角度
************************************************************************
**/
void Telemetry_SendPendulumControl(
    const PendulumControlTelemetry *telemetry)
{
    const float values[8] = {
        telemetry->stage_code,
        telemetry->target_speed_mm_s,
        telemetry->actual_speed_mm_s,
        telemetry->longitudinal_accel_raw_g,
        telemetry->longitudinal_accel_zeroed_g,
        telemetry->longitudinal_accel_filtered_g,
        telemetry->pipe_target_deg,
        telemetry->pipe_estimate_deg
    };
    send_justfloat(values, 8U);
}

/**
************************************************************************
* @brief      发送八通道H题第三问滚球控制JustFloat数据帧
* @param      telemetry：阶段、目标位置、实际位置、速度、水管角度、时间和结果
* @retval     void
* @details    通道依次为阶段、目标X、实际X、误差、X速度、水管角、秒数和结果码
************************************************************************
**/
void Telemetry_SendBallControl(
    const BallControlTelemetry *telemetry)
{
    const float values[8] = {
        telemetry->stage_code,
        telemetry->target_x,
        telemetry->actual_x,
        telemetry->error,
        telemetry->velocity_unit_s,
        telemetry->pipe_target_deg,
        telemetry->elapsed_s,
        telemetry->result_code
    };
    send_justfloat(values, 8U);
}

/**
************************************************************************
* @brief      发送二十三通道H题第四问平衡行驶JustFloat数据帧
* @param      telemetry：平衡、运行时间和循迹串级控制诊断快照
* @retval     void
* @details    十六路平衡数据后追加灰度误差、角速度目标与左右轮速等七路只读诊断量
************************************************************************
**/
void Telemetry_SendQ4Balance(
    const Q4BalanceTelemetry *telemetry)
{
    const float values[23] = {
        telemetry->stage_code,
        telemetry->distance_mm,
        telemetry->planned_speed_mm_s,
        telemetry->actual_speed_mm_s,
        telemetry->planned_accel_mm_s2,
        telemetry->imu_accel_g,
        telemetry->ball_x,
        telemetry->ball_velocity_unit_s,
        telemetry->feedforward_angle_deg,
        telemetry->feedback_angle_deg,
        telemetry->pipe_target_deg,
        telemetry->elapsed_s,
        telemetry->control_exec_max_us,
        telemetry->control_overrun_count,
        telemetry->imu_miss_count,
        telemetry->uart_tx_dropped_bytes,
        telemetry->line_bits,
        telemetry->line_error,
        telemetry->line_correction_mm_s,
        telemetry->target_yaw_rate_dps,
        telemetry->actual_yaw_rate_dps,
        telemetry->left_speed_mm_s,
        telemetry->right_speed_mm_s
    };
    send_justfloat(values, 23U);
}

/**
************************************************************************
* @brief      发送二十七通道H题第六问任意位置平衡循迹数据
* @param      telemetry：Q4/Q5基础诊断量及Q6阶段、目标位置、误差和机械基准
* @retval     void
* @details    前二十三通道与Q4一致，末尾追加Q6阶段、目标X、位置误差和基准偏置
************************************************************************
**/
void Telemetry_SendQ6Balance(
    const Q6BalanceTelemetry *telemetry)
{
    const Q4BalanceTelemetry *balance = &telemetry->balance;
    const float values[27] = {
        balance->stage_code,
        balance->distance_mm,
        balance->planned_speed_mm_s,
        balance->actual_speed_mm_s,
        balance->planned_accel_mm_s2,
        balance->imu_accel_g,
        balance->ball_x,
        balance->ball_velocity_unit_s,
        balance->feedforward_angle_deg,
        balance->feedback_angle_deg,
        balance->pipe_target_deg,
        balance->elapsed_s,
        balance->control_exec_max_us,
        balance->control_overrun_count,
        balance->imu_miss_count,
        balance->uart_tx_dropped_bytes,
        balance->line_bits,
        balance->line_error,
        balance->line_correction_mm_s,
        balance->target_yaw_rate_dps,
        balance->actual_yaw_rate_dps,
        balance->left_speed_mm_s,
        balance->right_speed_mm_s,
        telemetry->q6_phase_code,
        telemetry->target_x,
        telemetry->error,
        telemetry->level_bias_deg
    };

    send_justfloat(values, 27U);
}

void Telemetry_SendPidParams(const AppParams *params)
{
    const float gains[9] = {
        params->speed_kp, params->speed_ki, params->speed_kd,
        params->yaw_angle_kp, params->yaw_angle_ki, params->yaw_angle_kd,
        params->yaw_rate_kp, params->yaw_rate_ki, params->yaw_rate_kd
    };
    uint8_t i;
    UartLink_Puts(UART_LINK_RADIO, "P");
    for (i = 0U; i < 9U; i++) {
        UartLink_Puts(UART_LINK_RADIO, ",");
        UartLink_PrintInt(UART_LINK_RADIO, (int32_t)(gains[i] * 1000.0f));
    }
    UartLink_Puts(UART_LINK_RADIO, "\r\n");
}

void Telemetry_SendLineParams(const AppParams *params)
{
    UartLink_Puts(UART_LINK_RADIO, "L,");
    UartLink_PrintInt(UART_LINK_RADIO, (int32_t)(params->line_kp * 1000.0f));
    UartLink_Puts(UART_LINK_RADIO, ",");
    UartLink_PrintInt(UART_LINK_RADIO, (int32_t)(params->line_kd * 1000.0f));
    UartLink_Puts(UART_LINK_RADIO, ",");
    UartLink_PrintInt(UART_LINK_RADIO, params->cruise_mm_s);
    UartLink_Puts(UART_LINK_RADIO, ",");
    UartLink_PrintInt(UART_LINK_RADIO, params->balance_mm_s);
    UartLink_Puts(UART_LINK_RADIO, "\r\n");
}
