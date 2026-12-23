#ifndef APP_BALL_TEST_H
#define APP_BALL_TEST_H

#include "app_state.h"

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    APP_BALL_TEST_READY = 0,
    APP_BALL_TEST_TO_POSITIVE,
    APP_BALL_TEST_TO_NEGATIVE,
    APP_BALL_TEST_SETTLING,
    APP_BALL_TEST_FINISHED,
    APP_BALL_TEST_TIMEOUT,
    APP_BALL_TEST_VISION_FAULT
} AppBallTestPhase;

typedef struct {
    AppBallTestPhase phase;
    bool ready_to_start;
    bool running;
    int16_t target_x;
    int16_t actual_x;
    int16_t zero_bias_cdeg;
    uint16_t elapsed_ms;
} AppBallTestStatus;

/**
************************************************************************
* @brief      初始化H题第三问静止滚球模式
* @param      state：应用层共享状态
* @retval     void
* @details    强制停止底盘、复位视觉位置控制器并异步请求水管回到水平位置
************************************************************************
**/
void AppBallTest_Enter(AppState *state);

/**
************************************************************************
* @brief      请求启动H题第三问滚球流程
* @param      state：应用层共享状态
* @retval     true表示本次确认键边沿已启动流程，false表示当前条件不允许启动
* @details    仅在READY且视觉、小球中心位置和X42水平均有效时清零并启动5秒计时；运行后重复请求无效
************************************************************************
**/
bool AppBallTest_RequestStart(AppState *state);

/**
************************************************************************
* @brief      调整H题第三问的单车机械零点角
* @param      state：应用层共享状态
* @param      step：调整步数，正数升高、负数降低，每步0.1度
* @retval     true表示新零点已接受，false表示正在运行、执行器未就绪或参数无效
* @details    仅READY阶段允许调整，范围限制为-1.0度到+1.0度；偏置只作用于Q3
************************************************************************
**/
bool AppBallTest_AdjustZero(AppState *state, int8_t step);

/**
************************************************************************
* @brief      安全退出H题第三问滚球模式
* @param      state：应用层共享状态
* @retval     void
* @details    供统一模式管理器退出Q3时调用，停止闭环和步进脉冲并异步请求水管回到水平位置
************************************************************************
**/
void AppBallTest_Shutdown(AppState *state);

/**
************************************************************************
* @brief      获取H题第三问供统一OLED使用的状态快照
* @param      state：应用层共享状态
* @param      status：状态快照输出指针
* @retval     true表示成功获取，false表示参数无效
* @details    输出READY、TO +5、TO -5、SETTLING、FINISHED、TIMEOUT或VISION FAULT及目标、实际位置和锁存时间
************************************************************************
**/
bool AppBallTest_GetStatus(const AppState *state,
                           AppBallTestStatus *status);

/**
************************************************************************
* @brief      启动或停止H题第三问滚球流程
* @param      state：应用层共享状态
* @param      running：true启动0到+5cm再到-5cm流程，false停止并回水平
* @retval     void
* @details    启动前检查视觉有效、钢球位于中心±1cm、X42角度有效且执行器空闲
************************************************************************
**/
void AppBallTest_SetRunning(AppState *state, bool running);

/**
************************************************************************
* @brief      执行一次H题第三问的10ms非阻塞控制
* @param      state：应用层共享状态
* @retval     void
* @details    仅在收到新视觉帧时更新位置PD，底盘始终急停，水管目标限制在±5度
************************************************************************
**/
void AppBallTest_Service10ms(AppState *state);

#endif
