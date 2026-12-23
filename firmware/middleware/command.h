#ifndef COMMAND_H
#define COMMAND_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    COMMAND_NONE = 0, COMMAND_STOP, COMMAND_MOTOR, COMMAND_MODE,
    COMMAND_SAVE, COMMAND_DEFAULTS, COMMAND_HELP,
    COMMAND_PID_SPEED, COMMAND_PID_ANGLE, COMMAND_PID_RATE,
    COMMAND_TARGET_SPEED, COMMAND_TARGET_YAW,
    COMMAND_RUN_SPEED, COMMAND_RUN_YAW, COMMAND_START, COMMAND_GYRO_CAL,
    COMMAND_LINE_START, COMMAND_LINE_FAST, COMMAND_LINE_BALANCE,
    COMMAND_LINE_STOP, COMMAND_LINE_PID, COMMAND_LINE_SPEED,
    COMMAND_LINE_BALANCE_SPEED, COMMAND_LINE_GET
} CommandType;

typedef struct { CommandType type; float a; float b; float c; } Command;

/**
************************************************************************
* @brief      初始化无线文本命令解析器
* @param      void
* @retval     void
* @details    清空行缓冲并发送 CAR26 READY 提示
************************************************************************
**/
void Command_Init(void);

/**
************************************************************************
* @brief      轮询并解析一条无线文本命令
* @param      command：用于接收命令类型和最多三个数值参数的指针
* @retval     true 表示解析出有效命令，false 表示尚无完整命令
* @details    支持回车换行结束，也支持接收空闲 20 ms 后自动提交
************************************************************************
**/
bool Command_Poll(Command *command);

#endif
