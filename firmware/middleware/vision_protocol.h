#ifndef VISION_PROTOCOL_H
#define VISION_PROTOCOL_H

#include <stdbool.h>
#include <stdint.h>

#define VISION_PROTOCOL_FRAME_LENGTH       (10U)
#define VISION_PROTOCOL_TIMEOUT_MS         (150U)

typedef struct {
    int16_t x;
    uint16_t sequence;
    uint16_t age_ms;
    bool received;
    bool valid;
    bool fresh;
    uint32_t frame_count;
    uint32_t crc_errors;
    uint32_t framing_errors;
    uint32_t invalid_frames;
    uint32_t dropped_frames;
    uint32_t duplicate_frames;
    uint32_t sequence_resets;
    uint32_t resync_bytes;
} VisionSample;

typedef struct {
    uint8_t frame[VISION_PROTOCOL_FRAME_LENGTH];
    uint8_t frame_length;
    bool have_sequence;
    uint16_t last_sequence;
    VisionSample sample;
} VisionProtocol;

/**
************************************************************************
* @brief      初始化 MaixCAM 视觉串口协议解析器
* @param      protocol：视觉协议上下文
* @retval     void
* @details    清空解析缓冲、测量结果和统计量，并把数据年龄置为无效最大值
************************************************************************
**/
void VisionProtocol_Init(VisionProtocol *protocol);

/**
************************************************************************
* @brief      向视觉协议解析器输入一个 UART 字节
* @param      protocol：视觉协议上下文
* @param      byte：从视觉 UART 环形队列取出的字节
* @retval     true 表示本字节完成并接受了一帧，false 表示仍在等待或本帧无效
* @details    校验帧头、帧尾、VALID、CRC8和漏检帧X必须为0的协议约束
************************************************************************
**/
bool VisionProtocol_PushByte(VisionProtocol *protocol, uint8_t byte);

/**
************************************************************************
* @brief      更新视觉测量的数据年龄和超时状态
* @param      protocol：视觉协议上下文
* @retval     void
* @details    由应用1 ms调度调用；超过150 ms未收到完整帧后fresh自动变为false
************************************************************************
**/
void VisionProtocol_Service1ms(VisionProtocol *protocol);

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
                              VisionSample *sample);

#endif
