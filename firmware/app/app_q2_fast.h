#ifndef APP_Q2_FAST_H
#define APP_Q2_FAST_H

#include "app_state.h"

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    APP_Q2_FAST_READY = 0,
    APP_Q2_FAST_RUNNING,
    APP_Q2_FAST_FINISHED,
    APP_Q2_FAST_FAULT
} AppQ2FastStage;

typedef enum {
    APP_Q2_FAST_FAULT_NONE = 0,
    APP_Q2_FAST_FAULT_IMU,
    APP_Q2_FAST_FAULT_LINE,
    APP_Q2_FAST_FAULT_MOTOR
} AppQ2FastFault;

typedef struct {
    AppQ2FastStage stage;
    AppQ2FastFault fault;
    float elapsed_s;
    float yaw_progress_deg;
    uint8_t line_bits;
    bool ready;
    bool imu_ready;
    bool line_ready;
    bool motor_ready;
} AppQ2FastView;

/**
************************************************************************
* @brief      进入第二问快速一圈READY状态
* @param      state：应用层共享状态
* @retval     void
* @details    清空Q2计时和完成状态并保持底盘急停，等待IMU、S2/S3和电机就绪
************************************************************************
**/
void AppQ2Fast_Enter(AppState *state);

/**
************************************************************************
* @brief      请求第二问从READY状态发车
* @param      state：应用层共享状态
* @retval     true表示本次确认键已启动计时和循迹，false表示条件未就绪或已经锁定
* @details    接受请求的同一毫秒记录起始时间；RUNNING后不再接受确认键重复启停
************************************************************************
**/
bool AppQ2Fast_RequestStart(AppState *state);

/**
************************************************************************
* @brief      执行一次第二问10ms非阻塞状态管理
* @param      state：应用层共享状态
* @retval     void
* @details    更新READY条件、运行时间，并在345度停车或故障后锁存最终状态
************************************************************************
**/
void AppQ2Fast_Service10ms(AppState *state);

/**
************************************************************************
* @brief      获取第二问OLED显示所需的只读快照
* @param      void
* @retval     READY/RUN/FINISH/FAULT、时间、航向进度和各就绪条件
* @details    返回值为结构体拷贝，调用者不能修改模块内部状态
************************************************************************
**/
AppQ2FastView AppQ2Fast_GetView(void);

#endif
