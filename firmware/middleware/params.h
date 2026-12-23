#ifndef PARAMS_H
#define PARAMS_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float speed_kp, speed_ki, speed_kd;
    float yaw_angle_kp, yaw_angle_ki, yaw_angle_kd;
    float yaw_rate_kp, yaw_rate_ki, yaw_rate_kd;
    float line_kp, line_kd;
    int16_t motor_limit;
    int16_t cruise_mm_s;
    uint8_t line_count;
    uint8_t line_active_low;
    int16_t balance_mm_s;
    uint8_t reserved[4];
} AppParams;

/**
************************************************************************
* @brief      填充整车控制参数默认值
* @param      params：待写入的参数对象
* @retval     void
* @details    包含已调好的速度、航向 PID 和初始循迹参数
************************************************************************
**/
void Params_Default(AppParams *params);

/**
************************************************************************
* @brief      从片内 Flash 加载整车参数
* @param      params：用于接收参数的对象
* @retval     true 表示 Flash 记录有效，false 表示已改用默认值
* @details    检查版本魔数和校验和，记录无效时自动调用 Params_Default
************************************************************************
**/
bool Params_Load(AppParams *params);

/**
************************************************************************
* @brief      将整车参数保存到片内 Flash
* @param      params：待保存参数
* @retval     true 表示擦写成功，false 表示 Flash 操作失败
* @details    擦写期间关闭中断；只能在电机停止且允许短时阻塞时调用
************************************************************************
**/
bool Params_Save(const AppParams *params);

#endif
