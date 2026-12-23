#include "app.h"
#include "board_io.h"
#include "chassis.h"
#include "encoder.h"
#include "motor.h"
#include "timebase.h"
#include "uart_link.h"
#include "x42_feedback.h"
#include "x42_stepper.h"
#include "ti_msp_dl_config.h"

/**
************************************************************************
* @brief      固件主入口
* @param      void
* @retval     理论返回值为 int，正常运行时永不返回
* @details    完成各层初始化，并按 1 ms 基准调度 1/10/50 ms 周期任务
************************************************************************
**/
int main(void)
{
    uint32_t last_ms = 0U;
    int32_t last_left = 0;
    int32_t last_right = 0;

    SYSCFG_DL_init();
    BoardIO_Init();
    Encoder_Init();
    Motor_Init();
    X42Stepper_Init();
    X42Feedback_Init();
    UartLink_Init();
    Chassis_Init();
    Timebase_Init();
    __enable_irq();
    App_Init();
    last_ms = Timebase_Millis();
    last_left = Encoder_Left();
    last_right = Encoder_Right();

    while (1) {
        uint32_t now = Timebase_Millis();
        if ((uint32_t)(now - last_ms) > 50U) {
            last_ms = now;
            last_left = Encoder_Left();
            last_right = Encoder_Right();
        }
        while (last_ms != now) {
            int32_t left, right;
            last_ms++;
            BoardIO_Service1ms();
            App_Service1ms();
            if ((last_ms % 10U) == 0U) {
                left = Encoder_Left(); right = Encoder_Right();
                App_Service10ms(left - last_left, right - last_right);
                last_left = left; last_right = right;
            }
            if ((last_ms % 50U) == 0U) App_Service50ms();
        }
        __WFI();
    }
}
