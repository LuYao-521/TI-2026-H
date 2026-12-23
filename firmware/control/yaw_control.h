#ifndef YAW_CONTROL_H
#define YAW_CONTROL_H

typedef struct {
    float rate_target;
    float differential;
} YawControlOutput;

/**
************************************************************************
* @brief      配置航向角外环和角速度内环
* @param      angle_kp：角度环比例系数
* @param      angle_ki：角度环积分系数
* @param      angle_kd：角度环微分系数
* @param      rate_kp：角速度环比例系数
* @param      rate_ki：角速度环积分系数
* @param      rate_kd：角速度环微分系数
* @retval     void
* @details    调用后两个 PID 的动态状态均被清零
************************************************************************
**/
void YawControl_Configure(float angle_kp, float angle_ki, float angle_kd,
                          float rate_kp, float rate_ki, float rate_kd);

/**
************************************************************************
* @brief      清零航向角和角速度控制器状态
* @param      void
* @retval     void
* @details    保留控制参数，用于模式切换和重新确定航向零点
************************************************************************
**/
void YawControl_Reset(void);

/**
************************************************************************
* @brief      计算直线行驶时的航向差速修正
* @param      base_speed：基础行驶速度，单位 mm/s
* @param      actual_yaw：相对起点的实际航向角，单位 deg
* @param      yaw_rate：实际航向角速度，单位 deg/s
* @param      dt_s：控制周期，单位 s
* @retval     目标角速度和左右轮差速修正
* @details    目标航向固定为 0，并依据基础速度限制最大修正量
************************************************************************
**/
YawControlOutput YawControl_UpdateStraight(float base_speed, float actual_yaw,
                                           float yaw_rate, float dt_s);

/**
************************************************************************
* @brief      跟踪外部算法给出的目标航向角速度
* @param      target_rate：目标航向角速度，单位 deg/s
* @param      actual_rate：ICM42688P 实测航向角速度，单位 deg/s
* @param      differential_limit：允许的左右轮差速修正上限，单位 mm/s
* @param      dt_s：控制周期，单位 s
* @retval     限幅后的目标角速度和左右轮差速修正
* @details    供循迹等外部角速度给定使用，不运行绝对航向角外环
************************************************************************
**/
YawControlOutput YawControl_UpdateRate(float target_rate, float actual_rate,
                                       float differential_limit, float dt_s);

/**
************************************************************************
* @brief      计算定角转向时的航向差速修正
* @param      target_yaw：目标相对航向角，单位 deg
* @param      actual_yaw：实际相对航向角，单位 deg
* @param      yaw_rate：实际航向角速度，单位 deg/s
* @param      dt_s：控制周期，单位 s
* @retval     目标角速度和左右轮差速修正
* @details    采用角度外环加角速度内环，并在目标附近使用 1° 死区
************************************************************************
**/
YawControlOutput YawControl_UpdateTurn(float target_yaw, float actual_yaw,
                                       float yaw_rate, float dt_s);

#endif
