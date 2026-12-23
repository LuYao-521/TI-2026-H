#include "board_io.h"
#include "board_config.h"
#include "ti_msp_dl_config.h"

typedef struct {
    GPIO_Regs *port;
    uint32_t pin;
} IoPin;

typedef struct {
    uint16_t stable_ms;
    uint16_t held_ms;
    bool stable;
    bool pressed_event;
    bool long_event;
} KeyState;

static const IoPin g_keys[BOARD_KEY_COUNT] = {
    /* 实车面板方向与丝印逻辑相反：交换 PA30 与 PB11 的软件功能。 */
    {GPIO_KEYS_DOWN_PORT, GPIO_KEYS_DOWN_PIN},
    {GPIO_KEYS_UP_PORT, GPIO_KEYS_UP_PIN},
    {GPIO_KEYS_OK_PORT, GPIO_KEYS_OK_PIN},
    {GPIO_KEYS_BACK_PORT, GPIO_KEYS_BACK_PIN}
};

static const IoPin g_lines[8] = {
    {GPIO_LINE_S0_PORT, GPIO_LINE_S0_PIN}, {GPIO_LINE_S1_PORT, GPIO_LINE_S1_PIN},
    {GPIO_LINE_S2_PORT, GPIO_LINE_S2_PIN}, {GPIO_LINE_S3_PORT, GPIO_LINE_S3_PIN},
    {GPIO_LINE_S4_PORT, GPIO_LINE_S4_PIN}, {GPIO_LINE_S5_PORT, GPIO_LINE_S5_PIN},
    {GPIO_LINE_S6_PORT, GPIO_LINE_S6_PIN}, {GPIO_LINE_S7_PORT, GPIO_LINE_S7_PIN}
};

static KeyState g_key_state[BOARD_KEY_COUNT];

/**
************************************************************************
* @brief      读取指定按键的原始有效状态
* @param      key：板级按键编号
* @retval     true 表示按键当前为低电平按下
* @details    不进行消抖，仅供按键状态机和 BACK 急停使用
************************************************************************
**/
static bool key_raw(BoardKey key)
{
    return (DL_GPIO_readPins(g_keys[key].port, g_keys[key].pin) == 0U);
}

void BoardIO_Init(void)
{
    /* 按键内部上拉由 SysConfig 配置，按下时读到低电平。 */
    BoardIO_LedSet(0U, false);
    BoardIO_LedSet(1U, false);
    BoardIO_BuzzerSet(false);
}

void BoardIO_Service1ms(void)
{
    uint32_t i;
    for (i = 0U; i < BOARD_KEY_COUNT; i++) {
        bool raw = key_raw((BoardKey)i);
        KeyState *s = &g_key_state[i];
        if (raw == s->stable) {
            s->stable_ms = 0U;
        } else if (++s->stable_ms >= BOARD_KEY_DEBOUNCE_MS) {
            s->stable = raw;
            s->stable_ms = 0U;
            s->held_ms = 0U;
            if (raw) {
                s->pressed_event = true;
            }
        }
        if (s->stable && s->held_ms < 0xFFFFU) {
            s->held_ms++;
            if (s->held_ms == BOARD_KEY_LONG_PRESS_MS) {
                s->long_event = true;
            }
        }
    }
}

bool BoardIO_KeyPressed(BoardKey key)
{
    bool event = g_key_state[key].pressed_event;
    g_key_state[key].pressed_event = false;
    return event;
}

bool BoardIO_KeyLongPressed(BoardKey key)
{
    bool event = g_key_state[key].long_event;
    g_key_state[key].long_event = false;
    return event;
}

bool BoardIO_BackRaw(void)
{
    return key_raw(BOARD_KEY_BACK);
}

void BoardIO_LedSet(uint8_t index, bool on)
{
    GPIO_Regs *port = (index == 0U) ? GPIO_MISC_LED1_PORT : GPIO_MISC_LED2_PORT;
    uint32_t pin = (index == 0U) ? GPIO_MISC_LED1_PIN : GPIO_MISC_LED2_PIN;
    /* 原理图 LED 阳极接 VCC，MCU 低电平灌电流点亮。 */
    if (on) DL_GPIO_clearPins(port, pin); else DL_GPIO_setPins(port, pin);
}

void BoardIO_BuzzerSet(bool on)
{
    if (on) DL_GPIO_setPins(GPIO_MISC_BUZZER_PORT, GPIO_MISC_BUZZER_PIN);
    else DL_GPIO_clearPins(GPIO_MISC_BUZZER_PORT, GPIO_MISC_BUZZER_PIN);
}

uint8_t BoardIO_LineBits(uint8_t count)
{
    uint8_t i;
    uint8_t bits = 0U;
    if (count > 8U) count = 8U;
    for (i = 0U; i < count; i++) {
        bool high = (DL_GPIO_readPins(g_lines[i].port, g_lines[i].pin) != 0U);
        bool active = (BOARD_LINE_ACTIVE_LOW != 0U) ? !high : high;
        if (active) bits |= (uint8_t)(1U << i);
    }
    return bits;
}
