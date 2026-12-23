#ifndef APP_COMMANDS_H
#define APP_COMMANDS_H

#include "app_state.h"

/**
************************************************************************
* @brief      轮询并执行无线串口文本命令
* @param      state：应用层共享状态
* @retval     void
* @details    修改模式、目标值或 PID 参数，并返回命令执行结果
************************************************************************
**/
void AppCommands_Service(AppState *state);

#endif
