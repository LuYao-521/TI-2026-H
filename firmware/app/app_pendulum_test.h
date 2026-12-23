#ifndef APP_PENDULUM_TEST_H
#define APP_PENDULUM_TEST_H

#include "app_state.h"

#include <stdbool.h>

/**
************************************************************************
* @brief      初始化加速度前馈测试模式的应用状态
* @param      state：应用层共享状态
* @retval     void
* @details    进入菜单时保持底盘停车、水管水平，并等待用户按确认键启动
************************************************************************
**/
void AppPendulumTest_Enter(AppState *state);

/**
************************************************************************
* @brief      启动或人工停止加速度前馈测试
* @param      state：应用层共享状态
* @param      running：true 启动完整测试，false 立即停车并请求水管回到水平
* @retval     void
* @details    启动后先静止采集加速度零偏，再执行预设的加速、匀速和减速流程
************************************************************************
**/
void AppPendulumTest_SetRunning(AppState *state, bool running);

/**
************************************************************************
* @brief      执行一次加速度前馈测试的 10 ms 非阻塞控制
* @param      state：应用层共享状态
* @param      imu_updated：本周期是否取得有效 ICM42688P 数据
* @retval     void
* @details    生成速度曲线、维持直线航向、计算水管前馈角度并调度步进电机
************************************************************************
**/
void AppPendulumTest_Service10ms(AppState *state, bool imu_updated);

/**
************************************************************************
* @brief      请求水管在安全停车后异步返回水平位置
* @param      state：应用层共享状态
* @retval     void
* @details    先停止当前脉冲任务，再由 1 ms 服务等待返回键释放和驱动空闲
************************************************************************
**/
void AppPendulumTest_RequestLevel(AppState *state);

/**
************************************************************************
* @brief      执行水管返回水平位置的 1 ms 非阻塞服务
* @param      state：应用层共享状态
* @retval     void
* @details    返回键按住期间保持急停，松开后才提交水平位置任务
************************************************************************
**/
void AppPendulumTest_ServiceLevel1ms(AppState *state);

#endif
