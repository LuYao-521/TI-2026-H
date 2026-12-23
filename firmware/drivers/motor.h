#ifndef MOTOR_H
#define MOTOR_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    int16_t left_applied;
    int16_t right_applied;
    bool enabled;
    bool stalled;
} MotorStatus;

/**
************************************************************************
* @brief      初始化双路电机驱动
* @param      void
* @retval     void
* @details    清零目标和状态、设置零输出并启动 PWM 定时器
************************************************************************
**/
void Motor_Init(void);

/**
************************************************************************
* @brief      使能或关闭电机命令接收
* @param      enable：true 允许输出，false 关闭并清零目标
* @retval     void
* @details    堵转故障存在时无法重新使能，需先调用 Motor_ClearFault
************************************************************************
**/
void Motor_Enable(bool enable);

/**
************************************************************************
* @brief      设置左右电机目标命令
* @param      left_permille：左电机目标，单位千分比
* @param      right_permille：右电机目标，单位千分比
* @retval     void
* @details    仅在已使能且无故障时接受，并按板级安全上限限幅
************************************************************************
**/
void Motor_SetTarget(int16_t left_permille, int16_t right_permille);

/**
************************************************************************
* @brief      执行电机 10 ms 斜坡、堵转检测和硬件输出
* @param      left_delta：本周期左编码器计数增量
* @param      right_delta：本周期右编码器计数增量
* @retval     void
* @details    必须以 10 ms 周期调用，堵转后自动急停并锁定故障
************************************************************************
**/
void Motor_Service10ms(int32_t left_delta, int32_t right_delta);

/**
************************************************************************
* @brief      立即停止双电机
* @param      void
* @retval     void
* @details    跳过斜坡，清零目标和实际输出并关闭电机使能
************************************************************************
**/
void Motor_EmergencyStop(void);

/**
************************************************************************
* @brief      清除软件堵转故障
* @param      void
* @retval     void
* @details    仅清故障和计时，之后仍需显式调用 Motor_Enable
************************************************************************
**/
void Motor_ClearFault(void);

/**
************************************************************************
* @brief      获取当前电机驱动状态快照
* @param      void
* @retval     当前 MotorStatus 的值拷贝
* @details    包含已应用命令、使能状态和堵转状态
************************************************************************
**/
MotorStatus Motor_GetStatus(void);

#endif
