#ifndef APP_CONTROL_H
#define APP_CONTROL_H

#include "app_state.h"

#include <stdint.h>

/**
************************************************************************
* @brief      执行一次应用层 10 ms 闭环控制
* @param      state：应用层共享状态
* @param      left_delta：本周期左编码器增量
* @param      right_delta：本周期右编码器增量
* @retval     void
* @details    更新底盘和 IMU 数据，运行活动模式控制，最后刷新电机输出
************************************************************************
**/
void AppControl_Service10ms(AppState *state, int32_t left_delta,
                            int32_t right_delta);

#endif
