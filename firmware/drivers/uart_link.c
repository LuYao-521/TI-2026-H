#include "uart_link.h"
#include "ti_msp_dl_config.h"

#define UART_RX_RING_SIZE (256U)
#define UART_TX_RING_SIZE (512U)

typedef struct {
    volatile uint16_t head;
    volatile uint16_t tail;
    volatile uint32_t dropped;
    volatile uint32_t received;
    uint8_t data[UART_RX_RING_SIZE];
} RxRing;

typedef struct {
    volatile uint16_t head;
    volatile uint16_t tail;
    volatile uint32_t dropped;
    uint8_t data[UART_TX_RING_SIZE];
} TxRing;

static RxRing g_radio_rx;
static RxRing g_vision_rx;
static TxRing g_radio_tx;
static TxRing g_vision_tx;

/**
************************************************************************
* @brief      将一个接收字节压入 RX 环形队列
* @param      ring：目标接收环形队列
* @param      byte：接收到的字节
* @retval     void
* @details    队列满时丢弃新字节，同时累计 received 和 dropped
************************************************************************
**/
static void rx_push(RxRing *ring, uint8_t byte)
{
    uint16_t next = (uint16_t)((ring->head + 1U) & (UART_RX_RING_SIZE - 1U));
    ring->received++;
    if (next == ring->tail) ring->dropped++;
    else { ring->data[ring->head] = byte; ring->head = next; }
}

/**
************************************************************************
* @brief      将硬件 RX FIFO 全部搬入软件环形队列
* @param      ring：目标接收环形队列
* @param      inst：对应 UART 外设实例
* @retval     void
* @details    可在接收中断或 1 ms 补充轮询中调用
************************************************************************
**/
static void rx_drain(RxRing *ring, UART_Regs *inst)
{
    while (!DL_UART_Main_isRXFIFOEmpty(inst)) {
        rx_push(ring, (uint8_t)DL_UART_Main_receiveData(inst));
    }
}

/**
************************************************************************
* @brief      将数据压入 TX 环形队列
* @param      ring：目标发送环形队列
* @param      data：待入队数据
* @param      length：数据长度
* @retval     void
* @details    队列满时丢弃无法容纳的字节并累计 dropped
************************************************************************
**/
static void tx_push(TxRing *ring, const uint8_t *data, size_t length)
{
    size_t i;
    for (i = 0U; i < length; i++) {
        uint16_t next = (uint16_t)((ring->head + 1U) & (UART_TX_RING_SIZE - 1U));
        if (next == ring->tail) {
            ring->dropped++;
        } else {
            ring->data[ring->head] = data[i];
            ring->head = next;
        }
    }
}

/**
************************************************************************
* @brief      计算发送环形队列当前还能容纳的字节数
* @param      ring：目标发送环形队列
* @retval     不覆盖队尾前提下可安全写入的字节数
* @details    环形队列固定保留一个空槽，用于区分队列为空和队列已满
************************************************************************
**/
static size_t tx_free_space(const TxRing *ring)
{
    return (size_t)((ring->tail - ring->head - 1U) &
                    (UART_TX_RING_SIZE - 1U));
}

/**
************************************************************************
* @brief      尝试把一整帧数据原子压入发送环形队列
* @param      ring：目标发送环形队列
* @param      data：完整帧起始地址
* @param      length：完整帧字节数
* @retval     true 表示整帧入队，false 表示空间不足且没有写入任何字节
* @details    拒绝时按整帧长度累计 dropped，避免下一帧从错误字节边界继续发送
************************************************************************
**/
static bool tx_push_atomic(TxRing *ring,
                           const uint8_t *data,
                           size_t length)
{
    size_t i;

    if (length > tx_free_space(ring)) {
        ring->dropped += (uint32_t)length;
        return false;
    }
    for (i = 0U; i < length; i++) {
        ring->data[ring->head] = data[i];
        ring->head = (uint16_t)((ring->head + 1U) &
                               (UART_TX_RING_SIZE - 1U));
    }
    return true;
}

/**
************************************************************************
* @brief      将 TX 软件队列推进到 UART 硬件 FIFO
* @param      ring：来源发送环形队列
* @param      inst：对应 UART 外设实例
* @retval     void
* @details    只填充当前硬件 FIFO 可用空间，不阻塞等待发送结束
************************************************************************
**/
static void tx_service(TxRing *ring, UART_Regs *inst)
{
    while ((ring->tail != ring->head) && !DL_UART_Main_isTXFIFOFull(inst)) {
        DL_UART_Main_transmitData(inst, ring->data[ring->tail]);
        ring->tail = (uint16_t)((ring->tail + 1U) & (UART_TX_RING_SIZE - 1U));
    }
}

/**
************************************************************************
* @brief      启动指定串口的发送空中断
* @param      link：无线串口或视觉串口链路
* @retval     void
* @details    数据入环形队列后仅使能TX中断，由中断逐步搬运到硬件且不阻塞主循环
************************************************************************
**/
static void tx_start(UartLink link)
{
    UART_Regs *inst = (link == UART_LINK_RADIO) ?
        RADIO_UART_INST : VISION_UART_INST;

    DL_UART_Main_enableInterrupt(inst, DL_UART_MAIN_INTERRUPT_TX);
}

/**
************************************************************************
* @brief      初始化无线与视觉串口的软件收发队列
* @param      void
* @retval     void
* @details    清零队列、关闭空队列TX中断并使能两个UART的NVIC中断
************************************************************************
**/
void UartLink_Init(void)
{
    g_radio_rx.head = g_radio_rx.tail = 0U;
    g_radio_rx.dropped = g_radio_rx.received = 0U;
    g_vision_rx.head = g_vision_rx.tail = 0U;
    g_vision_rx.dropped = g_vision_rx.received = 0U;
    g_radio_tx.head = g_radio_tx.tail = 0U;
    g_radio_tx.dropped = 0U;
    g_vision_tx.head = g_vision_tx.tail = 0U;
    g_vision_tx.dropped = 0U;
    DL_UART_Main_disableInterrupt(
        RADIO_UART_INST, DL_UART_MAIN_INTERRUPT_TX);
    DL_UART_Main_disableInterrupt(
        VISION_UART_INST, DL_UART_MAIN_INTERRUPT_TX);
    DL_UART_Main_setRXFIFOThreshold(RADIO_UART_INST, DL_UART_RX_FIFO_LEVEL_ONE_ENTRY);
    DL_UART_Main_setRXFIFOThreshold(VISION_UART_INST, DL_UART_RX_FIFO_LEVEL_ONE_ENTRY);
    NVIC_ClearPendingIRQ(RADIO_UART_INST_INT_IRQN);
    NVIC_EnableIRQ(RADIO_UART_INST_INT_IRQN);
    NVIC_ClearPendingIRQ(VISION_UART_INST_INT_IRQN);
    NVIC_EnableIRQ(VISION_UART_INST_INT_IRQN);
}

/**
************************************************************************
* @brief      执行串口链路1ms接收维护
* @param      void
* @retval     void
* @details    仅轮询补充RX数据，TX数据由发送空中断异步搬运
************************************************************************
**/
void UartLink_Service1ms(void)
{
    NVIC_DisableIRQ(RADIO_UART_INST_INT_IRQN);
    rx_drain(&g_radio_rx, RADIO_UART_INST);
    NVIC_EnableIRQ(RADIO_UART_INST_INT_IRQN);
    NVIC_DisableIRQ(VISION_UART_INST_INT_IRQN);
    rx_drain(&g_vision_rx, VISION_UART_INST);
    NVIC_EnableIRQ(VISION_UART_INST_INT_IRQN);
}

/**
************************************************************************
* @brief      无线串口收发中断处理函数
* @param      void
* @retval     void
* @details    RX中断搬运接收数据，TX中断排空发送队列并在完成后自动关闭
************************************************************************
**/
void RADIO_UART_INST_IRQHandler(void)
{
    switch (DL_UART_Main_getPendingInterrupt(RADIO_UART_INST)) {
        case DL_UART_MAIN_IIDX_RX:
            rx_drain(&g_radio_rx, RADIO_UART_INST);
            break;
        case DL_UART_MAIN_IIDX_TX:
            tx_service(&g_radio_tx, RADIO_UART_INST);
            if (g_radio_tx.tail == g_radio_tx.head) {
                DL_UART_Main_disableInterrupt(
                    RADIO_UART_INST,
                    DL_UART_MAIN_INTERRUPT_TX);
            }
            break;
        default: break;
    }
}

/**
************************************************************************
* @brief      视觉串口收发中断处理函数
* @param      void
* @retval     void
* @details    RX中断搬运接收数据，TX中断排空发送队列并在完成后自动关闭
************************************************************************
**/
void VISION_UART_INST_IRQHandler(void)
{
    switch (DL_UART_Main_getPendingInterrupt(VISION_UART_INST)) {
        case DL_UART_MAIN_IIDX_RX:
            rx_drain(&g_vision_rx, VISION_UART_INST);
            break;
        case DL_UART_MAIN_IIDX_TX:
            tx_service(&g_vision_tx, VISION_UART_INST);
            if (g_vision_tx.tail == g_vision_tx.head) {
                DL_UART_Main_disableInterrupt(
                    VISION_UART_INST,
                    DL_UART_MAIN_INTERRUPT_TX);
            }
            break;
        default: break;
    }
}

bool UartLink_Read(UartLink link, uint8_t *byte)
{
    RxRing *ring = (link == UART_LINK_RADIO) ? &g_radio_rx : &g_vision_rx;
    if ((byte == NULL) || ring->head == ring->tail) return false;
    *byte = ring->data[ring->tail];
    ring->tail = (uint16_t)((ring->tail + 1U) & (UART_RX_RING_SIZE - 1U));
    return true;
}

void UartLink_Write(UartLink link, const uint8_t *data, size_t length)
{
    TxRing *ring = (link == UART_LINK_RADIO) ? &g_radio_tx : &g_vision_tx;
    if (data == NULL || length == 0U) return;
    tx_push(ring, data, length);
    tx_start(link);
}

/**
************************************************************************
* @brief      将一整帧数据原子加入指定串口发送队列
* @param      link：无线或视觉串口
* @param      data：待发送的完整帧
* @param      length：完整帧字节数
* @retval     true 表示整帧已入队，false 表示空间不足且整帧均未入队
* @details    用于二进制定长协议，防止队列拥堵时只发送部分数据而破坏接收端帧同步
************************************************************************
**/
bool UartLink_WriteAtomic(UartLink link,
                          const uint8_t *data,
                          size_t length)
{
    TxRing *ring = (link == UART_LINK_RADIO) ?
        &g_radio_tx : &g_vision_tx;

    if (data == NULL || length == 0U ||
        length >= UART_TX_RING_SIZE) {
        return false;
    }
    if (!tx_push_atomic(ring, data, length)) {
        return false;
    }
    tx_start(link);
    return true;
}

void UartLink_Puts(UartLink link, const char *text)
{
    if (text == NULL) return;
    while (*text != '\0') {
        uint8_t c = (uint8_t)*text++;
        UartLink_Write(link, &c, 1U);
    }
}

void UartLink_PrintInt(UartLink link, int32_t value)
{
    char reversed[12];
    uint8_t count = 0U;
    uint32_t magnitude;
    if (value < 0) {
        uint8_t minus = '-';
        UartLink_Write(link, &minus, 1U);
        magnitude = (uint32_t)(-(value + 1)) + 1U;
    } else {
        magnitude = (uint32_t)value;
    }
    do {
        reversed[count++] = (char)('0' + (magnitude % 10U));
        magnitude /= 10U;
    } while ((magnitude != 0U) && (count < sizeof(reversed)));
    while (count != 0U) {
        uint8_t c = (uint8_t)reversed[--count];
        UartLink_Write(link, &c, 1U);
    }
}

uint32_t UartLink_Dropped(UartLink link)
{
    return (link == UART_LINK_RADIO) ? g_radio_rx.dropped : g_vision_rx.dropped;
}

uint32_t UartLink_Received(UartLink link)
{
    return (link == UART_LINK_RADIO) ? g_radio_rx.received : g_vision_rx.received;
}

uint32_t UartLink_TxDropped(UartLink link)
{
    return (link == UART_LINK_RADIO) ? g_radio_tx.dropped : g_vision_tx.dropped;
}
