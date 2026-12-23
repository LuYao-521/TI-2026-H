#ifndef SPEED_CONTROL_H
#define SPEED_CONTROL_H

typedef struct {
    float left;
    float right;
} SpeedControlOutput;

/**
************************************************************************
* @brief      配置左右轮速度控制器
* @param      kp：速度环比例系数
* @param      ki：速度环积分系数
* @param      kd：速度环微分系数
* @param      output_limit：电机输出绝对值上限
* @retval     void
* @details    左右轮使用相同参数，调用后两个控制器状态均被清零
************************************************************************
**/
void SpeedControl_Configure(float kp, float ki, float kd, float output_limit);

/**
************************************************************************
* @brief      清零左右轮速度控制器动态状态
* @param      void
* @retval     void
* @details    用于模式切换和闭环重新启动，防止积分残留
************************************************************************
**/
void SpeedControl_Reset(void);

/**
************************************************************************
* @brief      更新一次左右轮速度闭环
* @param      left_target：左轮目标速度，单位 mm/s
* @param      right_target：右轮目标速度，单位 mm/s
* @param      left_speed：左轮实际速度，单位 mm/s
* @param      right_speed：右轮实际速度，单位 mm/s
* @param      dt_s：控制周期，单位 s
* @retval     左右电机千分比控制输出
* @details    分别更新左右轮 PID，不直接操作电机硬件
************************************************************************
**/
SpeedControlOutput SpeedControl_Update(float left_target, float right_target,
                                       float left_speed, float right_speed,
                                       float dt_s);

#endif
