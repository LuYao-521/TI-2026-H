#include "hcsr04.h"

#include <stddef.h>

/**
************************************************************************
* @brief      返回 HC-SR04 已停用状态
* @param      distance_mm：可选的距离输出指针
* @retval     始终返回 false
* @details    原超声波接口 PA8/PA9 已永久复用为 X42S UART1，因此保留本兼容
*             接口仅用于避免旧调用方失效，不再产生触发脉冲或读取回波
************************************************************************
**/
bool HCSR04_MeasureMm(uint16_t *distance_mm)
{
    if (distance_mm != NULL) {
        *distance_mm = 0U;
    }
    return false;
}
