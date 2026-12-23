#include "timebase.h"
#include "ti_msp_dl_config.h"

static volatile uint32_t g_time_ms;

void Timebase_Init(void)
{
    g_time_ms = 0U;
    SysTick->LOAD = (CPUCLK_FREQ / 1000U) - 1U;
    SysTick->VAL  = 0U;
    SysTick->CTRL = SysTick_CTRL_CLKSOURCE_Msk |
                    SysTick_CTRL_TICKINT_Msk |
                    SysTick_CTRL_ENABLE_Msk;
}

/**
************************************************************************
* @brief      SysTick 1 ms 中断处理函数
* @param      void
* @retval     void
* @details    中断中只递增毫秒计数，所有任务调度均留在主循环
************************************************************************
**/
void SysTick_Handler(void)
{
    g_time_ms++;
}

uint32_t Timebase_Millis(void)
{
    return g_time_ms;
}

uint32_t Timebase_Micros(void)
{
    uint32_t ms_before;
    uint32_t ms_after;
    uint32_t ticks;
    do {
        ms_before = g_time_ms;
        ticks = SysTick->VAL;
        ms_after = g_time_ms;
    } while (ms_before != ms_after);
    return (ms_before * 1000U) +
           (((CPUCLK_FREQ / 1000U) - 1U - ticks) / (CPUCLK_FREQ / 1000000U));
}

bool Timebase_Elapsed(uint32_t start_ms, uint32_t interval_ms)
{
    return ((uint32_t)(Timebase_Millis() - start_ms) >= interval_ms);
}

void Timebase_DelayUs(uint32_t us)
{
    uint32_t start = Timebase_Micros();
    while ((uint32_t)(Timebase_Micros() - start) < us) {
        __NOP();
    }
}

void Timebase_DelayMs(uint32_t ms)
{
    uint32_t start = Timebase_Millis();
    while (!Timebase_Elapsed(start, ms)) {
        __WFI();
    }
}
