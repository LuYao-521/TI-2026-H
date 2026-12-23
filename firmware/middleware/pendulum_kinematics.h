#ifndef PENDULUM_KINEMATICS_H
#define PENDULUM_KINEMATICS_H

#include <stdbool.h>

/**
************************************************************************
* @brief      将水管倾角换算为电机曲柄相对角度
* @param      pipe_angle_deg：以右端合页为中心的水管角度，水平为 0°，当前约定起始位为 -7.91°
* @param      motor_offset_deg：输出相对机械上电姿态的电机曲柄角度
* @retval     true 表示机构在该角度存在当前装配分支解，false 表示参数无效或连杆不可达
* @details    使用 286/21/36/39 mm 四连杆几何，并固定选择起始位曲柄铰点位于电机轴左下方的分支
************************************************************************
**/
bool PendulumKinematics_PipeToMotor(float pipe_angle_deg,
                                    float *motor_offset_deg);

/**
************************************************************************
* @brief      将电机曲柄相对角度反算为水管倾角
* @param      motor_offset_deg：相对于机械上电姿态的电机曲柄角度
* @param      pipe_angle_deg：输出水管倾角，单位 °
* @retval     true 表示反算成功，false 表示角度超出机构已验证分支
* @details    在 -7.91° 至 +5° 单调工作区间内二分求解，供 OLED 显示软件估算角度
************************************************************************
**/
bool PendulumKinematics_MotorToPipe(float motor_offset_deg,
                                    float *pipe_angle_deg);

#endif
