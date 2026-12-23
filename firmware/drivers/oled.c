#include "oled.h"
#include "board_config.h"
#include "i2c_bus.h"
#include "timebase.h"
#include "ti_msp_dl_config.h"

static uint8_t g_address;
static bool g_present;

#define OLED_ASYNC_QUEUE_SIZE (256U)
#define OLED_ASYNC_LINE_MESSAGES (22U)

typedef struct {
    uint8_t length;
    uint8_t data[8];
} OledMessage;

static OledMessage g_async_queue[OLED_ASYNC_QUEUE_SIZE];
static uint8_t g_async_head;
static uint8_t g_async_tail;
static bool g_async_active;

/**
************************************************************************
* @brief      计算 OLED 异步消息队列剩余槽位
* @param      void
* @retval     当前可继续入队的消息数量
* @details    队列保留一个槽位用于区分空和满
************************************************************************
**/
static uint8_t async_free(void)
{
    uint8_t used = (uint8_t)(g_async_head - g_async_tail);
    return (uint8_t)(255U - used);
}

/**
************************************************************************
* @brief      将一条短 I2C 消息加入 OLED 异步队列
* @param      data：消息字节
* @param      length：消息长度，范围 1 至 8
* @retval     true 表示入队成功，false 表示参数错误或队列已满
* @details    只复制消息，不在调用处启动阻塞式 I2C 传输
************************************************************************
**/
static bool async_enqueue(const uint8_t *data, uint8_t length)
{
    uint8_t next = (uint8_t)(g_async_head + 1U);
    uint8_t i;
    if (next == g_async_tail || data == NULL || length == 0U || length > 8U) return false;
    g_async_queue[g_async_head].length = length;
    for (i = 0U; i < length; i++) g_async_queue[g_async_head].data[i] = data[i];
    g_async_head = next;
    return true;
}

/**
************************************************************************
* @brief      将一个 SSD1306 命令加入异步队列
* @param      command：SSD1306 命令字节
* @retval     true 表示命令入队成功，false 表示队列已满
* @details    自动添加控制字节 0x00
************************************************************************
**/
static bool async_command(uint8_t command)
{
    uint8_t packet[2] = {0x00U, command};
    return async_enqueue(packet, sizeof(packet));
}

void OLED_Service1ms(void)
{
    OledMessage *message;
    uint32_t status;
    if (!g_present) return;
    status = DL_I2C_getControllerStatus(OLED_I2C_INST);
    if (g_async_active) {
        if ((status & DL_I2C_CONTROLLER_STATUS_BUSY) != 0U) return;
        g_async_active = false;
        if ((status & DL_I2C_CONTROLLER_STATUS_ERROR) != 0U) {
            DL_I2C_resetControllerTransfer(OLED_I2C_INST);
        }
    }
    if (g_async_tail == g_async_head) return;
    if ((DL_I2C_getControllerStatus(OLED_I2C_INST) & DL_I2C_CONTROLLER_STATUS_IDLE) == 0U) return;
    message = &g_async_queue[g_async_tail];
    DL_I2C_resetControllerTransfer(OLED_I2C_INST);
    DL_I2C_flushControllerTXFIFO(OLED_I2C_INST);
    DL_I2C_fillControllerTXFIFO(OLED_I2C_INST, message->data, message->length);
    DL_I2C_startControllerTransfer(OLED_I2C_INST, g_address,
        DL_I2C_CONTROLLER_DIRECTION_TX, message->length);
    g_async_tail = (uint8_t)(g_async_tail + 1U);
    g_async_active = true;
}

bool OLED_AsyncIdle(void)
{
    return !g_async_active && g_async_head == g_async_tail;
}

void OLED_AsyncCancel(void)
{
    g_async_head = g_async_tail;
}

/**
************************************************************************
* @brief      同步写入一个 SSD1306 命令
* @param      command：SSD1306 命令字节
* @retval     true 表示 I2C 写入成功，false 表示传输失败
* @details    自动添加命令控制字节 0x00
************************************************************************
**/
static bool write_command(uint8_t command)
{
    uint8_t packet[2] = {0x00U, command};
    return I2C_Write(OLED_I2C_INST, g_address, packet, sizeof(packet));
}

/**
************************************************************************
* @brief      同步写入一段 SSD1306 显存数据
* @param      data：像素数据
* @param      length：像素字节数
* @retval     true 表示全部分块发送成功，false 表示任一传输失败
* @details    自动按 I2C FIFO 容量拆成每次最多 7 个数据字节
************************************************************************
**/
static bool write_data(const uint8_t *data, uint8_t length)
{
    uint8_t packet[8];
    uint8_t offset = 0U;
    while (offset < length) {
        uint8_t chunk = (uint8_t)(length - offset);
        uint8_t i;
        if (chunk > 7U) chunk = 7U;
        packet[0] = 0x40U;
        for (i = 0U; i < chunk; i++) packet[i + 1U] = data[offset + i];
        if (!I2C_Write(OLED_I2C_INST, g_address, packet, (size_t)chunk + 1U)) return false;
        offset = (uint8_t)(offset + chunk);
    }
    return true;
}

/**
************************************************************************
* @brief      设置 SSD1306 当前写入页和列
* @param      page：显示页，低 3 位有效
* @param      column：像素列地址
* @retval     void
* @details    连续写入页地址、列低四位和列高四位命令
************************************************************************
**/
static void set_position(uint8_t page, uint8_t column)
{
    (void)write_command((uint8_t)(0xB0U | (page & 7U)));
    (void)write_command((uint8_t)(column & 0x0FU));
    (void)write_command((uint8_t)(0x10U | (column >> 4)));
}

/**
************************************************************************
* @brief      查询字符对应的 5x7 字模
* @param      c：待显示 ASCII 字符
* @retval     指向 5 字节只读字模的指针
* @details    支持数字、英文字母和少量符号，未知字符返回空白
************************************************************************
**/
static const uint8_t *font5x7(char c)
{
    static const uint8_t blank[5] = {0,0,0,0,0};
    static const uint8_t colon[5] = {0,0x36,0x36,0,0};
    static const uint8_t minus[5] = {8,8,8,8,8};
    static const uint8_t dot[5] = {0,0x60,0x60,0,0};
    static const uint8_t gt[5] = {0x41,0x22,0x14,8,0};
    static const uint8_t digits[10][5] = {
        {0x3E,0x51,0x49,0x45,0x3E},{0,0x42,0x7F,0x40,0},
        {0x42,0x61,0x51,0x49,0x46},{0x21,0x41,0x45,0x4B,0x31},
        {0x18,0x14,0x12,0x7F,0x10},{0x27,0x45,0x45,0x45,0x39},
        {0x3C,0x4A,0x49,0x49,0x30},{1,0x71,9,5,3},
        {0x36,0x49,0x49,0x49,0x36},{6,0x49,0x49,0x29,0x1E}
    };
    static const uint8_t letters[26][5] = {
        {0x7E,0x11,0x11,0x11,0x7E},{0x7F,0x49,0x49,0x49,0x36},
        {0x3E,0x41,0x41,0x41,0x22},{0x7F,0x41,0x41,0x22,0x1C},
        {0x7F,0x49,0x49,0x49,0x41},{0x7F,9,9,9,1},
        {0x3E,0x41,0x49,0x49,0x7A},{0x7F,8,8,8,0x7F},
        {0,0x41,0x7F,0x41,0},{0x20,0x40,0x41,0x3F,1},
        {0x7F,8,0x14,0x22,0x41},{0x7F,0x40,0x40,0x40,0x40},
        {0x7F,2,0x0C,2,0x7F},{0x7F,4,8,0x10,0x7F},
        {0x3E,0x41,0x41,0x41,0x3E},{0x7F,9,9,9,6},
        {0x3E,0x41,0x51,0x21,0x5E},{0x7F,9,0x19,0x29,0x46},
        {0x46,0x49,0x49,0x49,0x31},{1,1,0x7F,1,1},
        {0x3F,0x40,0x40,0x40,0x3F},{0x1F,0x20,0x40,0x20,0x1F},
        {0x7F,0x20,0x18,0x20,0x7F},{0x63,0x14,8,0x14,0x63},
        {7,8,0x70,8,7},{0x61,0x51,0x49,0x45,0x43}
    };
    if ((c >= '0') && (c <= '9')) return digits[c - '0'];
    if ((c >= 'a') && (c <= 'z')) c = (char)(c - 'a' + 'A');
    if ((c >= 'A') && (c <= 'Z')) return letters[c - 'A'];
    if (c == ':') return colon;
    if (c == '-') return minus;
    if (c == '.') return dot;
    if (c == '>') return gt;
    return blank;
}

bool OLED_QueueLine(uint8_t page, const char *text)
{
    uint8_t pixels[128];
    uint8_t column = 0U;
    uint8_t offset;
    if (!g_present || page >= 8U || async_free() < OLED_ASYNC_LINE_MESSAGES) return false;
    while (column < sizeof(pixels)) {
        uint8_t i;
        const uint8_t *glyph;
        char c = (text != NULL && *text != '\0') ? *text++ : ' ';
        glyph = font5x7(c);
        for (i = 0U; i < 5U && column < sizeof(pixels); i++) pixels[column++] = glyph[i];
        if (column < sizeof(pixels)) pixels[column++] = 0U;
    }
    if (!async_command((uint8_t)(0xB0U | (page & 7U))) ||
        !async_command(0x00U) || !async_command(0x10U)) return false;
    for (offset = 0U; offset < sizeof(pixels);) {
        uint8_t packet[8];
        uint8_t chunk = (uint8_t)(sizeof(pixels) - offset);
        uint8_t i;
        if (chunk > 7U) chunk = 7U;
        packet[0] = 0x40U;
        for (i = 0U; i < chunk; i++) packet[i + 1U] = pixels[offset + i];
        if (!async_enqueue(packet, (uint8_t)(chunk + 1U))) return false;
        offset = (uint8_t)(offset + chunk);
    }
    return true;
}

bool OLED_QueuePrintIntLine(uint8_t page, const char *label, int32_t value)
{
    char text[22];
    char digits[12];
    uint8_t n = 0U, p = 0U, i;
    uint32_t magnitude;
    while ((label != NULL) && (*label != '\0') && p < 9U) text[p++] = *label++;
    if (value < 0) { text[p++] = '-'; magnitude = (uint32_t)(-(value + 1)) + 1U; }
    else magnitude = (uint32_t)value;
    do { digits[n++] = (char)('0' + (magnitude % 10U)); magnitude /= 10U; }
    while ((magnitude != 0U) && (n < sizeof(digits)));
    for (i = 0U; i < n && p < sizeof(text) - 1U; i++) text[p++] = digits[n - 1U - i];
    text[p] = '\0';
    return OLED_QueueLine(page, text);
}

bool OLED_Init(void)
{
    static const uint8_t init[] = {0xAE,0x20,0x00,0xB0,0xC8,0x00,0x10,0x40,
        0x81,0x7F,0xA1,0xA6,0xA8,0x3F,0xA4,0xD3,0x00,0xD5,0x80,0xD9,0xF1,
        0xDA,0x12,0xDB,0x40,0x8D,0x14,0xAF};
    uint32_t i;
    g_async_head = g_async_tail = 0U;
    g_async_active = false;
    Timebase_DelayMs(50U);
    g_address = BOARD_OLED_ADDRESS_PRIMARY;
    g_present = I2C_Probe(OLED_I2C_INST, g_address);
    if (!g_present) {
        g_address = BOARD_OLED_ADDRESS_SECONDARY;
        g_present = I2C_Probe(OLED_I2C_INST, g_address);
    }
    if (!g_present) return false;
    for (i = 0U; i < sizeof(init); i++) if (!write_command(init[i])) return false;
    OLED_Clear();
    return true;
}

bool OLED_IsPresent(void) { return g_present; }

void OLED_ClearPage(uint8_t page)
{
    static const uint8_t zero[16] = {0};
    uint8_t i;
    if (!g_present || page >= 8U) return;
    set_position(page, 0U);
    for (i = 0U; i < 8U; i++) (void)write_data(zero, sizeof(zero));
}

void OLED_Clear(void)
{
    uint8_t page;
    OLED_AsyncCancel();
    for (page = 0U; page < 8U; page++) OLED_ClearPage(page);
}

void OLED_Puts(uint8_t page, uint8_t column, const char *text)
{
    if (!g_present || text == NULL || page >= 8U) return;
    set_position(page, column);
    while ((*text != '\0') && column <= 122U) {
        uint8_t out[6];
        uint8_t i;
        const uint8_t *glyph = font5x7(*text++);
        for (i = 0U; i < 5U; i++) out[i] = glyph[i];
        out[5] = 0U;
        (void)write_data(out, sizeof(out));
        column = (uint8_t)(column + 6U);
    }
}

void OLED_PrintInt(uint8_t page, uint8_t column, const char *label, int32_t value)
{
    char text[20];
    char digits[12];
    uint8_t n = 0U, p = 0U, i;
    uint32_t magnitude;
    while ((label != NULL) && (*label != '\0') && p < 8U) text[p++] = *label++;
    if (value < 0) { text[p++] = '-'; magnitude = (uint32_t)(-(value + 1)) + 1U; }
    else magnitude = (uint32_t)value;
    do { digits[n++] = (char)('0' + (magnitude % 10U)); magnitude /= 10U; } while (magnitude && n < sizeof(digits));
    for (i = 0U; i < n; i++) text[p++] = digits[n - 1U - i];
    text[p] = '\0';
    OLED_Puts(page, column, text);
}
