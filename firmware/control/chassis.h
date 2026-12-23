#ifndef CHASSIS_H
#define CHASSIS_H

#include <stdint.h>

typedef struct {
    float left_mm_s;
    float right_mm_s;
    float left_distance_mm;
    float right_distance_mm;
    float linear_mm_s;
    float angular_rad_s;
    float x_mm;
    float y_mm;
    float heading_rad;
} ChassisState;

/**
************************************************************************
* @brief      初始化底盘运动状态
* @param      void
* @retval     void
* @details    清零轮速、线速度、角速度、位置和累计航向
************************************************************************
**/
void Chassis_Init(void);

/**
************************************************************************
* @brief      根据 10 ms 编码器增量更新底盘状态
* @param      left_delta：左轮四倍频计数增量
* @param      right_delta：右轮四倍频计数增量
* @retval     void
* @details    使用轮径、轮距和编码器 CPR 计算轮速与里程
************************************************************************
**/
void Chassis_Update10ms(int32_t left_delta, int32_t right_delta);

/**
************************************************************************
* @brief      获取当前底盘状态快照
* @param      void
* @retval     当前 ChassisState 的值拷贝
* @details    调用者修改返回值不会改变模块内部状态
************************************************************************
**/
ChassisState Chassis_GetState(void);

#endif
