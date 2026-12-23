#include "encoder.h"
#include "board_config.h"
#include "ti_msp_dl_config.h"

static volatile int32_t g_left_count;
static volatile int32_t g_right_count;
static volatile uint8_t g_left_state;
static volatile uint8_t g_right_state;

/* 四倍频正交查表；非法跳变计作 0，可抑制毛刺导致的双步错误。 */
static const int8_t g_quad[16] = {
     0, -1,  1,  0,  1,  0,  0, -1,
    -1,  0,  0,  1,  0,  1, -1,  0
};

/**
************************************************************************
* @brief      读取左编码器当前 AB 二位状态
* @param      void
* @retval     bit1 为 A 相、bit0 为 B 相的二位状态
* @details    供初始化和 GPIO 中断内的四倍频查表使用
************************************************************************
**/
static uint8_t read_left(void)
{
    uint32_t p = DL_GPIO_readPins(GPIO_ENCODER_PORT,
        GPIO_ENCODER_LEFT_A_PIN | GPIO_ENCODER_LEFT_B_PIN);
    return (uint8_t)(((p & GPIO_ENCODER_LEFT_A_PIN) ? 2U : 0U) |
                     ((p & GPIO_ENCODER_LEFT_B_PIN) ? 1U : 0U));
}

/**
************************************************************************
* @brief      读取右编码器当前 AB 二位状态
* @param      void
* @retval     bit1 为 A 相、bit0 为 B 相的二位状态
* @details    供初始化和 GPIO 中断内的四倍频查表使用
************************************************************************
**/
static uint8_t read_right(void)
{
    uint32_t p = DL_GPIO_readPins(GPIO_ENCODER_PORT,
        GPIO_ENCODER_RIGHT_A_PIN | GPIO_ENCODER_RIGHT_B_PIN);
    return (uint8_t)(((p & GPIO_ENCODER_RIGHT_A_PIN) ? 2U : 0U) |
                     ((p & GPIO_ENCODER_RIGHT_B_PIN) ? 1U : 0U));
}

void Encoder_Init(void)
{
    g_left_count = 0;
    g_right_count = 0;
    g_left_state = read_left();
    g_right_state = read_right();
    DL_GPIO_clearInterruptStatus(GPIO_ENCODER_PORT,
        GPIO_ENCODER_LEFT_A_PIN | GPIO_ENCODER_LEFT_B_PIN |
        GPIO_ENCODER_RIGHT_A_PIN | GPIO_ENCODER_RIGHT_B_PIN);
    NVIC_ClearPendingIRQ(GPIO_ENCODER_INT_IRQN);
    NVIC_EnableIRQ(GPIO_ENCODER_INT_IRQN);
}

/**
************************************************************************
* @brief      编码器 GPIO 组中断处理函数
* @param      void
* @retval     void
* @details    读取左右 AB 状态并通过四倍频查表更新累计计数
************************************************************************
**/
void GROUP1_IRQHandler(void)
{
    uint8_t now_left;
    uint8_t now_right;
    switch (DL_Interrupt_getPendingGroup(DL_INTERRUPT_GROUP_1)) {
        case GPIO_ENCODER_INT_IIDX:
            now_left = read_left();
            now_right = read_right();
            g_left_count += BOARD_ENCODER_LEFT_SIGN *
                g_quad[(g_left_state << 2) | now_left];
            g_right_count += BOARD_ENCODER_RIGHT_SIGN *
                g_quad[(g_right_state << 2) | now_right];
            g_left_state = now_left;
            g_right_state = now_right;
            break;
        default:
            break;
    }
}

int32_t Encoder_Left(void) { return g_left_count; }
int32_t Encoder_Right(void) { return g_right_count; }

void Encoder_Reset(void)
{
    __disable_irq();
    g_left_count = 0;
    g_right_count = 0;
    __enable_irq();
}
