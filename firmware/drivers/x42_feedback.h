#ifndef X42_FEEDBACK_H
#define X42_FEEDBACK_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    bool valid;
    bool fresh;
    bool reference_valid;
    int32_t raw_position;
    int32_t relative_position;
    float absolute_motor_deg;
    float relative_motor_deg;
    uint32_t query_count;
    uint32_t received_bytes;
    uint32_t frame_count;
    uint32_t error_count;
    uint32_t dropped_bytes;
    uint32_t age_ms;
} X42FeedbackSample;

/**
************************************************************************
* @brief      初始化 X42S 串口角度反馈驱动
* @param      void
* @retval     void
* @details    配置 UART1 接收队列和中断状态，并准备首次 0x36 位置查询；
*             PA8 为主控 TX，PA9 为主控 RX，串口参数为 115200 8N1
************************************************************************
**/
void X42Feedback_Init(void);

/**
************************************************************************
* @brief      执行 X42S 串口反馈的 1 ms 非阻塞服务
* @param      void
* @retval     void
* @details    解析接收队列、推进三字节查询帧，并按固定周期请求实时位置；
*             函数不等待串口发送完成，也不在中断中解析协议
************************************************************************
**/
void X42Feedback_Service1ms(void);

/**
************************************************************************
* @brief      读取最近一次有效的 X42S 角度反馈快照
* @param      sample：用于接收反馈数据的结构体指针
* @retval     true 表示已经收到过合法位置帧，false 表示指针为空或尚无合法帧
* @details    fresh 根据最近帧年龄和板级超时阈值计算；relative_motor_deg
*             以本次上电收到的第一帧为机械起始位零点
************************************************************************
**/
bool X42Feedback_GetSample(X42FeedbackSample *sample);

#endif
