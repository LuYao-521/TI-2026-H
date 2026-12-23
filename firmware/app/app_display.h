#ifndef APP_DISPLAY_H
#define APP_DISPLAY_H

#include "app_state.h"

/**
************************************************************************
* @brief      执行一次应用层 50 ms 显示与后台任务
* @param      state：应用层共享状态
* @retval     void
* @details    更新自检、超声波、无线遥测和 OLED 页面，不参与快速闭环
************************************************************************
**/
void AppDisplay_Service50ms(AppState *state);

#endif
