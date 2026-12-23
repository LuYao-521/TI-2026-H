#include "x42_pulse_bsp.h"

#include "ti_msp_dl_config.h"

#define X42_PULSE_MIN_FREQUENCY_HZ (200U)
#define X42_PULSE_MAX_FREQUENCY_HZ (10000U)

static volatile uint32_t g_remaining_pulses;
static volatile uint32_t g_completed_pulses;
static volatile bool g_busy;

/**
************************************************************************
* @brief      将脉冲频率换算为 TIMA0 周期计数
* @param      frequency_hz：请求的脉冲频率，单位 Hz
* @retval     限幅后的定时器周期计数，最小为 2
* @details    统一处理零频率和上下限，避免启动与运行时使用不同周期
************************************************************************
**/
static uint32_t frequency_to_period(uint32_t frequency_hz)
{
    uint32_t period_ticks;

    if (frequency_hz < X42_PULSE_MIN_FREQUENCY_HZ) {
        frequency_hz = X42_PULSE_MIN_FREQUENCY_HZ;
    }
    if (frequency_hz > X42_PULSE_MAX_FREQUENCY_HZ) {
        frequency_hz = X42_PULSE_MAX_FREQUENCY_HZ;
    }
    period_ticks = X42_PULSE_INST_CLK_FREQ / frequency_hz;
    return period_ticks < 2U ? 2U : period_ticks;
}

/**
************************************************************************
* @brief      将目标频率换算并写入 TIMA0 周期寄存器
* @param      frequency_hz：目标脉冲频率，单位 Hz
* @retval     void
* @details    频率限制在板级安全范围内，PB8 始终保持 50% 占空比
************************************************************************
**/
static void apply_frequency(uint32_t frequency_hz)
{
    uint32_t period_ticks = frequency_to_period(frequency_hz);

    DL_TimerA_setLoadValue(X42_PULSE_INST, period_ticks - 1U);
    DL_TimerA_setCaptureCompareValue(
        X42_PULSE_INST, period_ticks / 2U, GPIO_X42_PULSE_C0_IDX);
}

/**
************************************************************************
* @brief      初始化 X42S 板级脉冲输出资源
* @param      void
* @retval     void
* @details    关闭 TIMA0、清零计数状态并使能零点中断，PB8/PB9 的复用由 SysConfig 完成
************************************************************************
**/
void X42PulseBsp_Init(void)
{
    DL_TimerA_stopCounter(X42_PULSE_INST);
    DL_GPIO_clearPins(GPIO_X42_DIR_PORT, GPIO_X42_DIR_DIR_PIN);
    g_remaining_pulses = 0U;
    g_completed_pulses = 0U;
    g_busy = false;
    DL_TimerA_clearInterruptStatus(
        X42_PULSE_INST, DL_TIMER_INTERRUPT_ZERO_EVENT);
    DL_TimerA_enableInterrupt(
        X42_PULSE_INST, DL_TIMER_INTERRUPT_ZERO_EVENT);
    NVIC_ClearPendingIRQ(X42_PULSE_INST_INT_IRQN);
    NVIC_EnableIRQ(X42_PULSE_INST_INT_IRQN);
}

/**
************************************************************************
* @brief      启动一次有限脉冲运动
* @param      direction_high：PB9 Dir 引脚需要输出的电平
* @param      pulse_count：本次需要产生的脉冲总数
* @param      frequency_hz：起始脉冲频率，单位 Hz
* @retval     true 表示成功启动，false 表示参数无效或已有运动正在执行
* @details    PB8 由 TIMA0 硬件产生 50% 占空比脉冲，中断只统计已完成周期并在计数到零时停表
************************************************************************
**/
bool X42PulseBsp_Start(bool direction_high, uint32_t pulse_count,
                       uint32_t frequency_hz)
{
    uint32_t period_ticks;

    if (g_busy || pulse_count == 0U) {
        return false;
    }
    DL_TimerA_stopCounter(X42_PULSE_INST);
    if (direction_high) {
        DL_GPIO_setPins(GPIO_X42_DIR_PORT, GPIO_X42_DIR_DIR_PIN);
    } else {
        DL_GPIO_clearPins(GPIO_X42_DIR_PORT, GPIO_X42_DIR_DIR_PIN);
    }
    apply_frequency(frequency_hz);
    period_ticks = frequency_to_period(frequency_hz);
    DL_TimerA_setTimerCount(X42_PULSE_INST, period_ticks - 1U);
    DL_TimerA_clearInterruptStatus(
        X42_PULSE_INST, DL_TIMER_INTERRUPT_ZERO_EVENT);
    g_completed_pulses = 0U;
    g_remaining_pulses = pulse_count;
    g_busy = true;
    DL_TimerA_startCounter(X42_PULSE_INST);
    return true;
}

/**
************************************************************************
* @brief      修改正在运行的 X42S 脉冲频率
* @param      frequency_hz：新的脉冲频率，单位 Hz
* @retval     void
* @details    同步更新 TIMA0 周期和 50% 比较值，供上层每 1 ms 实现非阻塞加减速
************************************************************************
**/
void X42PulseBsp_SetFrequency(uint32_t frequency_hz)
{
    if (g_busy) {
        apply_frequency(frequency_hz);
    }
}

/**
************************************************************************
* @brief      在线修改当前脉冲运动尚未完成的脉冲数
* @param      pulse_count：从当前时刻到新目标仍需输出的脉冲数
* @retval     true表示运行中的剩余量已更新，false表示当前未运行或参数为0
* @details    临界区只保护一个32位计数写入，不改变定时器方向、频率或已完成计数
************************************************************************
**/
bool X42PulseBsp_SetRemaining(uint32_t pulse_count)
{
    if (!g_busy || pulse_count == 0U) {
        return false;
    }
    NVIC_DisableIRQ(X42_PULSE_INST_INT_IRQN);
    g_remaining_pulses = pulse_count;
    NVIC_EnableIRQ(X42_PULSE_INST_INT_IRQN);
    return true;
}

/**
************************************************************************
* @brief      立即停止 X42S 脉冲输出
* @param      void
* @retval     void
* @details    只停止 PB8 脉冲；驱动器 En=Hold 时电机仍保持当前位置和保持电流
************************************************************************
**/
void X42PulseBsp_Stop(void)
{
    DL_TimerA_stopCounter(X42_PULSE_INST);
    g_remaining_pulses = 0U;
    g_busy = false;
}

/**
************************************************************************
* @brief      查询板级脉冲发生器是否正在运行
* @param      void
* @retval     true 表示仍在输出脉冲，false 表示空闲
* @details    状态由 TIMA0 零点中断更新，可在主循环安全读取
************************************************************************
**/
bool X42PulseBsp_IsBusy(void)
{
    return g_busy;
}

/**
************************************************************************
* @brief      读取本次运动已经完成的脉冲数
* @param      void
* @retval     已完成的脉冲周期数量
* @details    该值由 TIMA0 中断递增，用于驱动层维护软件位置估计
************************************************************************
**/
uint32_t X42PulseBsp_Completed(void)
{
    return g_completed_pulses;
}

/**
************************************************************************
* @brief      读取本次运动尚未完成的脉冲数
* @param      void
* @retval     剩余脉冲周期数量
* @details    该值可用于驱动层计算减速距离，读取为 0 表示运动结束
************************************************************************
**/
uint32_t X42PulseBsp_Remaining(void)
{
    return g_remaining_pulses;
}

/**
************************************************************************
* @brief      TIMA0 脉冲周期完成中断
* @param      void
* @retval     void
* @details    每完成一个 PB8 脉冲仅更新计数，到达目标后立即停止定时器，不在中断中执行运动学计算
************************************************************************
**/
void X42_PULSE_INST_IRQHandler(void)
{
    if (DL_TimerA_getPendingInterrupt(X42_PULSE_INST) ==
        DL_TIMER_IIDX_ZERO) {
        if (g_busy && g_remaining_pulses > 0U) {
            g_remaining_pulses--;
            g_completed_pulses++;
            if (g_remaining_pulses == 0U) {
                DL_TimerA_stopCounter(X42_PULSE_INST);
                g_busy = false;
            }
        }
    }
}
