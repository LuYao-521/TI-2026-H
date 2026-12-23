#include "x42_feedback.h"

#include "board_config.h"
#include "ti_msp_dl_config.h"

#include <limits.h>
#include <stddef.h>

#define X42_RX_RING_SIZE       (32U)
#define X42_POSITION_FRAME_LEN (8U)
#define X42_POSITION_CODE      (0x36U)
#define X42_FIXED_CHECK        (0x6BU)
#define X42_COUNTS_PER_REV     (65536.0f)

typedef struct {
    volatile uint8_t head;
    volatile uint8_t tail;
    volatile uint32_t dropped;
    uint8_t bytes[X42_RX_RING_SIZE];
} X42RxRing;

static X42RxRing g_rx;
static uint8_t g_frame[X42_POSITION_FRAME_LEN];
static uint8_t g_frame_index;
static uint8_t g_tx_frame[3];
static uint8_t g_tx_index;
static uint8_t g_tx_length;
static uint32_t g_query_elapsed_ms;
static uint32_t g_age_ms;
static uint32_t g_query_count;
static volatile uint32_t g_received_bytes;
static uint32_t g_frame_count;
static uint32_t g_error_count;
static int32_t g_raw_position;
static int32_t g_reference_position;
static bool g_valid;
static bool g_reference_valid;

/**
************************************************************************
* @brief      将一个 UART1 接收字节压入 X42S 环形队列
* @param      byte：UART1 硬件接收到的字节
* @retval     void
* @details    队列满时丢弃新字节并累计 dropped，ISR 中只执行固定时间操作
************************************************************************
**/
static void rx_push(uint8_t byte)
{
    uint8_t next = (uint8_t)((g_rx.head + 1U) &
                             (X42_RX_RING_SIZE - 1U));

    g_received_bytes++;
    if (next == g_rx.tail) {
        g_rx.dropped++;
        return;
    }
    g_rx.bytes[g_rx.head] = byte;
    g_rx.head = next;
}

/**
************************************************************************
* @brief      将 UART1 硬件接收 FIFO 搬入 X42S 软件队列
* @param      void
* @retval     void
* @details    可由接收中断和 1 ms 补充轮询共同调用，不执行协议解析
************************************************************************
**/
static void drain_hardware_rx(void)
{
    while (!DL_UART_Main_isRXFIFOEmpty(X42_UART_INST)) {
        rx_push((uint8_t)DL_UART_Main_receiveData(X42_UART_INST));
    }
}

/**
************************************************************************
* @brief      从 X42S 软件接收队列弹出一个字节
* @param      byte：用于接收弹出字节的指针
* @retval     true 表示成功弹出，false 表示指针为空或队列为空
* @details    仅在主循环 1 ms 服务中调用，ISR 只修改队列头指针
************************************************************************
**/
static bool rx_pop(uint8_t *byte)
{
    if (byte == NULL || g_rx.head == g_rx.tail) {
        return false;
    }
    *byte = g_rx.bytes[g_rx.tail];
    g_rx.tail = (uint8_t)((g_rx.tail + 1U) &
                          (X42_RX_RING_SIZE - 1U));
    return true;
}

/**
************************************************************************
* @brief      接受并换算一个完整的 X42S 0x36 实时位置帧
* @param      void
* @retval     void
* @details    Emm5.0 固件每圈对应 65536 计数；符号字节为 00/01，
*             四字节位置按高字节在前解析，第一帧锁定为机械上电起始位
************************************************************************
**/
static void accept_position_frame(void)
{
    uint32_t magnitude =
        ((uint32_t)g_frame[3] << 24) |
        ((uint32_t)g_frame[4] << 16) |
        ((uint32_t)g_frame[5] << 8) |
        (uint32_t)g_frame[6];
    int32_t signed_position;

    if (g_frame[0] != BOARD_X42_UART_ADDRESS ||
        g_frame[1] != X42_POSITION_CODE ||
        g_frame[2] > 1U ||
        g_frame[7] != X42_FIXED_CHECK ||
        magnitude > (uint32_t)INT32_MAX) {
        g_error_count++;
        return;
    }
    signed_position = (g_frame[2] == 0U) ?
        (int32_t)magnitude : -(int32_t)magnitude;
    g_raw_position = signed_position;
    if (!g_reference_valid) {
        g_reference_position = signed_position;
        g_reference_valid = true;
    }
    g_valid = true;
    g_age_ms = 0U;
    g_frame_count++;
}

/**
************************************************************************
* @brief      向 X42S 位置帧状态机输入一个接收字节
* @param      byte：待解析的串口字节
* @retval     void
* @details    按地址和功能码重新同步，凑齐八字节后校验固定帧尾并更新快照
************************************************************************
**/
static void parse_byte(uint8_t byte)
{
    if (g_frame_index == 0U) {
        if (byte == BOARD_X42_UART_ADDRESS) {
            g_frame[0] = byte;
            g_frame_index = 1U;
        }
        return;
    }
    if (g_frame_index == 1U && byte != X42_POSITION_CODE) {
        g_frame_index = 0U;
        if (byte == BOARD_X42_UART_ADDRESS) {
            g_frame[0] = byte;
            g_frame_index = 1U;
        }
        return;
    }
    g_frame[g_frame_index++] = byte;
    if (g_frame_index >= X42_POSITION_FRAME_LEN) {
        g_frame_index = 0U;
        accept_position_frame();
    }
}

/**
************************************************************************
* @brief      把一次实时位置查询加入 X42S 发送状态机
* @param      void
* @retval     void
* @details    查询帧固定为 Addr、0x36、0x6B；已有待发送帧时不会覆盖
************************************************************************
**/
static void queue_position_query(void)
{
    if (g_tx_index < g_tx_length) {
        return;
    }
    g_tx_frame[0] = BOARD_X42_UART_ADDRESS;
    g_tx_frame[1] = X42_POSITION_CODE;
    g_tx_frame[2] = X42_FIXED_CHECK;
    g_tx_index = 0U;
    g_tx_length = 3U;
}

/**
************************************************************************
* @brief      将待发送查询字节推进 UART1 硬件 FIFO
* @param      void
* @retval     void
* @details    只写入当前可用的 FIFO 空间，FIFO 满时立即返回而不忙等
************************************************************************
**/
static void service_tx(void)
{
    while (g_tx_index < g_tx_length &&
           !DL_UART_Main_isTXFIFOFull(X42_UART_INST)) {
        DL_UART_Main_transmitData(
            X42_UART_INST, g_tx_frame[g_tx_index++]);
        if (g_tx_index == g_tx_length) {
            g_query_count++;
        }
    }
}

/**
************************************************************************
* @brief      初始化 X42S 串口角度反馈驱动
* @param      void
* @retval     void
* @details    配置 UART1 接收队列和中断状态，并准备首次 0x36 位置查询；
*             PA8 为主控 TX，PA9 为主控 RX，串口参数为 115200 8N1
************************************************************************
**/
void X42Feedback_Init(void)
{
    g_rx.head = 0U;
    g_rx.tail = 0U;
    g_rx.dropped = 0U;
    g_frame_index = 0U;
    g_tx_index = 0U;
    g_tx_length = 0U;
    g_query_elapsed_ms = BOARD_X42_QUERY_PERIOD_MS;
    g_age_ms = UINT32_MAX;
    g_query_count = 0U;
    g_received_bytes = 0U;
    g_frame_count = 0U;
    g_error_count = 0U;
    g_raw_position = 0;
    g_reference_position = 0;
    g_valid = false;
    g_reference_valid = false;

    DL_UART_Main_setRXFIFOThreshold(
        X42_UART_INST, DL_UART_RX_FIFO_LEVEL_ONE_ENTRY);
    NVIC_ClearPendingIRQ(X42_UART_INST_INT_IRQN);
    NVIC_EnableIRQ(X42_UART_INST_INT_IRQN);
}

/**
************************************************************************
* @brief      执行 X42S 串口反馈的 1 ms 非阻塞服务
* @param      void
* @retval     void
* @details    解析接收队列、推进三字节查询帧，并按固定周期请求实时位置；
*             函数不等待串口发送完成，也不在中断中解析协议
************************************************************************
**/
void X42Feedback_Service1ms(void)
{
    uint8_t byte;

    if (g_age_ms != UINT32_MAX) {
        g_age_ms++;
    }
    NVIC_DisableIRQ(X42_UART_INST_INT_IRQN);
    drain_hardware_rx();
    NVIC_EnableIRQ(X42_UART_INST_INT_IRQN);
    while (rx_pop(&byte)) {
        parse_byte(byte);
    }

    if (g_query_elapsed_ms >= BOARD_X42_QUERY_PERIOD_MS) {
        g_query_elapsed_ms = 0U;
        queue_position_query();
    } else {
        g_query_elapsed_ms++;
    }
    service_tx();
}

/**
************************************************************************
* @brief      读取最近一次有效的 X42S 角度反馈快照
* @param      sample：用于接收反馈数据的结构体指针
* @retval     true 表示已经收到过合法位置帧，false 表示指针为空或尚无合法帧
* @details    fresh 根据最近帧年龄和板级超时阈值计算；relative_motor_deg
*             以本次上电收到的第一帧为机械起始位零点
************************************************************************
**/
bool X42Feedback_GetSample(X42FeedbackSample *sample)
{
    int64_t relative_position;

    if (sample == NULL) {
        return false;
    }
    relative_position = (int64_t)g_raw_position -
                        (int64_t)g_reference_position;
    if (relative_position > INT32_MAX) {
        relative_position = INT32_MAX;
    } else if (relative_position < INT32_MIN) {
        relative_position = INT32_MIN;
    }
    sample->valid = g_valid;
    sample->fresh = g_age_ms <= BOARD_X42_FEEDBACK_TIMEOUT_MS;
    sample->reference_valid = g_reference_valid;
    sample->raw_position = g_raw_position;
    sample->relative_position = (int32_t)relative_position;
    sample->absolute_motor_deg =
        (float)g_raw_position * (360.0f / X42_COUNTS_PER_REV);
    sample->relative_motor_deg =
        (float)relative_position * (360.0f / X42_COUNTS_PER_REV);
    sample->query_count = g_query_count;
    sample->received_bytes = g_received_bytes;
    sample->frame_count = g_frame_count;
    sample->error_count = g_error_count;
    sample->dropped_bytes = g_rx.dropped;
    sample->age_ms = g_age_ms;
    return g_valid;
}

/**
************************************************************************
* @brief      X42S UART1 接收中断处理函数
* @param      void
* @retval     void
* @details    收到 RX 中断时仅将硬件 FIFO 搬入固定容量环形队列
************************************************************************
**/
void X42_UART_INST_IRQHandler(void)
{
    switch (DL_UART_Main_getPendingInterrupt(X42_UART_INST)) {
        case DL_UART_MAIN_IIDX_RX:
            drain_hardware_rx();
            break;
        default:
            break;
    }
}
