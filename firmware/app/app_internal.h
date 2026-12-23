#ifndef APP_INTERNAL_H
#define APP_INTERNAL_H

#include "app_state.h"

/**
************************************************************************
* @brief      按当前参数重新配置速度、航向和循迹控制
* @param      state：应用层共享状态
* @retval     void
* @details    参数修改或恢复默认值后调用，同时会重置各控制器内部状态
************************************************************************
**/
void AppInternal_ReconfigureControl(AppState *state);

/**
************************************************************************
* @brief      清零速度、航向、循迹控制器和 PID 遥测状态
* @param      state：应用层共享状态
* @retval     void
* @details    用于模式切换或启停测试，防止上次积分量带入下一次运行
************************************************************************
**/
void AppInternal_ResetControl(AppState *state);

/**
************************************************************************
* @brief      打开指定 PID 调试页面
* @param      state：应用层共享状态
* @param      screen：速度直线或定角转向调试页面
* @retval     void
* @details    检查 IMU 校准状态，停止电机并建立本次测试航向零点
************************************************************************
**/
void AppInternal_OpenPidTest(AppState *state, PidTuneScreen screen);

/**
************************************************************************
* @brief      启动或停止当前 PID 调试
* @param      state：应用层共享状态
* @param      running：true 启动闭环，false 立即停止
* @retval     void
* @details    启动前重置控制器并重建航向零点，停止时执行电机急停
************************************************************************
**/
void AppInternal_SetPidRunning(AppState *state, bool running);

/**
************************************************************************
* @brief      启动或停止H题四路循迹控制
* @param      state：应用层共享状态
* @param      running：true 启动循迹，false 保留调试页面并立即停机
* @retval     void
* @details    每次启停都会清空速度和循迹状态，并按当前FAST或BALANCE
*             菜单选择准备对应S曲线；收到有效IMU样本后才使能电机
************************************************************************
**/
void AppInternal_SetLineRunning(AppState *state, bool running);

/**
************************************************************************
* @brief      退出当前菜单模式并返回主菜单
* @param      state：应用层共享状态
* @retval     void
* @details    统一关闭电机、舵机、LED 和蜂鸣器，避免模式遗留输出
************************************************************************
**/
void AppInternal_LeaveMode(AppState *state);

/**
************************************************************************
* @brief      进入指定菜单模式
* @param      state：应用层共享状态
* @param      mode：准备进入的应用模式
* @retval     void
* @details    执行模式初始化、安全停机、界面绘制和必要的外设使能
************************************************************************
**/
void AppInternal_EnterMode(AppState *state, AppMode mode);

/**
************************************************************************
* @brief      执行一次用户触发的陀螺仪零偏校准
* @param      state：应用层共享状态
* @retval     void
* @details    停止底盘并启动非阻塞校准，完成后通过无线串口返回结果并显示菜单
************************************************************************
**/
void AppInternal_CalibrateGyro(AppState *state);

#endif
