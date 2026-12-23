#ifndef APP_INPUT_H
#define APP_INPUT_H

#include "app_state.h"

/**
************************************************************************
* @brief      执行一次应用层 1 ms 输入与交互任务
* @param      state：应用层共享状态
* @retval     void
* @details    维护串口和 OLED，解析命令，处理按键、菜单与硬件急停
************************************************************************
**/
void AppInput_Service1ms(AppState *state);

#endif
