#ifndef HCSR04_H
#define HCSR04_H

#include <stdbool.h>
#include <stdint.h>

/**
************************************************************************
* @brief      触发一次 HC-SR04 测距并返回毫米距离
* @param      distance_mm：用于接收测距结果的指针
* @retval     true 表示测量成功，false 表示参数错误或 30 ms 超时
* @details    本函数包含 ECHO 忙等待，只能放在低速后台任务中调用
************************************************************************
**/
bool HCSR04_MeasureMm(uint16_t *distance_mm);

#endif
