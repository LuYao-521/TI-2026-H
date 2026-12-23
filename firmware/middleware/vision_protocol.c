#include "vision_protocol.h"

#include <stddef.h>

#define VISION_HEAD_0_INDEX       (0U)
#define VISION_HEAD_1_INDEX       (1U)
#define VISION_VALID_INDEX        (2U)
#define VISION_SEQUENCE_L_INDEX   (3U)
#define VISION_SEQUENCE_H_INDEX   (4U)
#define VISION_X_L_INDEX          (5U)
#define VISION_X_H_INDEX          (6U)
#define VISION_CRC_INDEX          (7U)
#define VISION_TAIL_0_INDEX       (8U)
#define VISION_TAIL_1_INDEX       (9U)
#define VISION_HEAD_0             (0xAAU)
#define VISION_HEAD_1             (0x55U)
#define VISION_TAIL_0             (0x0DU)
#define VISION_TAIL_1             (0x0AU)
#define VISION_CRC8_POLYNOMIAL    (0x07U)
#define VISION_CRC_FIRST_INDEX    (VISION_VALID_INDEX)
#define VISION_CRC_BYTE_COUNT     (5U)

/**
************************************************************************
* @brief      计算视觉协议载荷的CRC-8/ATM校验值
* @param      data：从VALID开始的待校验字节
* @param      length：待校验字节数
* @retval     多项式0x07、初值0x00计算得到的8位CRC
* @details    算法与MaixCAM serial_uart.py完全一致，不包含帧头、CRC自身和帧尾
************************************************************************
**/
static uint8_t crc8_atm(const uint8_t *data, uint8_t length)
{
    uint8_t crc = 0U;
    uint8_t byte_index;
    uint8_t bit_index;

    for (byte_index = 0U; byte_index < length; byte_index++) {
        crc ^= data[byte_index];
        for (bit_index = 0U; bit_index < 8U; bit_index++) {
            crc = (crc & 0x80U) != 0U ?
                (uint8_t)((uint8_t)(crc << 1U) ^
                          VISION_CRC8_POLYNOMIAL) :
                (uint8_t)(crc << 1U);
        }
    }
    return crc;
}

/**
************************************************************************
* @brief      清空当前未完成视觉帧并保留统计和最近测量
* @param      protocol：视觉协议上下文
* @retval     void
* @details    帧错误后只重置组帧长度，避免破坏上一次仍可用于显示的诊断快照
************************************************************************
**/
static void reset_partial_frame(VisionProtocol *protocol)
{
    protocol->frame_length = 0U;
}

/**
************************************************************************
* @brief      记录一帧视觉数据的序号连续性
* @param      protocol：视觉协议上下文
* @param      sequence：本帧16位循环序号
* @retval     void
* @details    正向小跨度计为丢帧，重复序号单独统计，大跨度反向变化视为视觉程序重启
************************************************************************
**/
static void update_sequence_statistics(VisionProtocol *protocol,
                                       uint16_t sequence)
{
    uint16_t delta;

    if (!protocol->have_sequence) {
        protocol->have_sequence = true;
        protocol->last_sequence = sequence;
        return;
    }

    delta = (uint16_t)(sequence - protocol->last_sequence);
    if (delta == 0U) {
        protocol->sample.duplicate_frames++;
    } else if (delta < 0x8000U) {
        protocol->sample.dropped_frames += (uint32_t)(delta - 1U);
    } else {
        protocol->sample.sequence_resets++;
    }
    protocol->last_sequence = sequence;
}

/**
************************************************************************
* @brief      校验并发布已经收满的10字节视觉帧
* @param      protocol：视觉协议上下文
* @retval     true表示帧合法并已更新测量，false表示帧错误且只更新错误统计
* @details    X采用有符号int16小端格式；VALID=0时强制要求X=0以发现协议不一致
************************************************************************
**/
static bool validate_and_publish(VisionProtocol *protocol)
{
    uint8_t expected_crc;
    uint8_t valid_byte;
    uint16_t sequence;
    int16_t x;

    if (protocol->frame[VISION_TAIL_0_INDEX] != VISION_TAIL_0 ||
        protocol->frame[VISION_TAIL_1_INDEX] != VISION_TAIL_1) {
        protocol->sample.framing_errors++;
        return false;
    }

    expected_crc = crc8_atm(
        &protocol->frame[VISION_CRC_FIRST_INDEX],
        VISION_CRC_BYTE_COUNT);
    if (protocol->frame[VISION_CRC_INDEX] != expected_crc) {
        protocol->sample.crc_errors++;
        return false;
    }

    valid_byte = protocol->frame[VISION_VALID_INDEX];
    x = (int16_t)(
        (uint16_t)protocol->frame[VISION_X_L_INDEX] |
        ((uint16_t)protocol->frame[VISION_X_H_INDEX] << 8U));
    if (valid_byte > 1U || (valid_byte == 0U && x != 0)) {
        protocol->sample.invalid_frames++;
        return false;
    }

    sequence = (uint16_t)(
        (uint16_t)protocol->frame[VISION_SEQUENCE_L_INDEX] |
        ((uint16_t)protocol->frame[VISION_SEQUENCE_H_INDEX] << 8U));
    update_sequence_statistics(protocol, sequence);
    /* 本车以电机驱动端为正，固定铰点端为负。相机 X 在这里取反一次。 */
    protocol->sample.x = -x;
    protocol->sample.sequence = sequence;
    protocol->sample.age_ms = 0U;
    protocol->sample.received = true;
    protocol->sample.valid = valid_byte == 1U;
    protocol->sample.fresh = true;
    protocol->sample.frame_count++;
    return true;
}

/**
************************************************************************
* @brief      初始化 MaixCAM 视觉串口协议解析器
* @param      protocol：视觉协议上下文
* @retval     void
* @details    清空解析缓冲、测量结果和统计量，并把数据年龄置为无效最大值
************************************************************************
**/
void VisionProtocol_Init(VisionProtocol *protocol)
{
    if (protocol == NULL) {
        return;
    }
    *protocol = (VisionProtocol){0};
    protocol->sample.age_ms = UINT16_MAX;
}

/**
************************************************************************
* @brief      向视觉协议解析器输入一个 UART 字节
* @param      protocol：视觉协议上下文
* @param      byte：从视觉 UART 环形队列取出的字节
* @retval     true 表示本字节完成并接受了一帧，false 表示仍在等待或本帧无效
* @details    校验帧头、帧尾、VALID、CRC8和漏检帧X必须为0的协议约束
************************************************************************
**/
bool VisionProtocol_PushByte(VisionProtocol *protocol, uint8_t byte)
{
    bool accepted;

    if (protocol == NULL) {
        return false;
    }

    if (protocol->frame_length == 0U) {
        if (byte == VISION_HEAD_0) {
            protocol->frame[0] = byte;
            protocol->frame_length = 1U;
        } else {
            protocol->sample.resync_bytes++;
        }
        return false;
    }

    if (protocol->frame_length == 1U) {
        if (byte == VISION_HEAD_1) {
            protocol->frame[1] = byte;
            protocol->frame_length = 2U;
        } else {
            protocol->sample.framing_errors++;
            if (byte == VISION_HEAD_0) {
                protocol->frame[0] = byte;
                protocol->frame_length = 1U;
            } else {
                reset_partial_frame(protocol);
            }
        }
        return false;
    }

    protocol->frame[protocol->frame_length++] = byte;
    if (protocol->frame_length < VISION_PROTOCOL_FRAME_LENGTH) {
        return false;
    }

    accepted = validate_and_publish(protocol);
    reset_partial_frame(protocol);
    return accepted;
}

/**
************************************************************************
* @brief      更新视觉测量的数据年龄和超时状态
* @param      protocol：视觉协议上下文
* @retval     void
* @details    由应用1 ms调度调用；超过150 ms未收到完整帧后fresh自动变为false
************************************************************************
**/
void VisionProtocol_Service1ms(VisionProtocol *protocol)
{
    if (protocol == NULL || !protocol->sample.received) {
        return;
    }
    if (protocol->sample.age_ms < UINT16_MAX) {
        protocol->sample.age_ms++;
    }
    protocol->sample.fresh =
        protocol->sample.age_ms <= VISION_PROTOCOL_TIMEOUT_MS;
}

/**
************************************************************************
* @brief      获取最近一次视觉测量及通信统计快照
* @param      protocol：视觉协议上下文
* @param      sample：用于接收快照的输出指针
* @retval     true 表示至少接收过一帧合法协议帧，false 表示尚未收到
* @details    小球位置只有在sample->fresh与sample->valid同时为true时才允许用于控制
************************************************************************
**/
bool VisionProtocol_GetSample(const VisionProtocol *protocol,
                              VisionSample *sample)
{
    if (protocol == NULL || sample == NULL) {
        return false;
    }
    *sample = protocol->sample;
    return protocol->sample.received;
}
