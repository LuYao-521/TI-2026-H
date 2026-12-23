#ifndef PID_H
#define PID_H

typedef struct {
    float kp, ki, kd;
    float integral;
    float previous;
    float output_limit;
} PID;

/**
************************************************************************
* @brief      初始化一个 PID 控制器
* @param      pid：PID 状态对象
* @param      kp：比例系数
* @param      ki：积分系数
* @param      kd：微分系数
* @param      limit：输出绝对值上限
* @retval     void
* @details    写入系数并清零积分量和上一周期误差
************************************************************************
**/
void PID_Init(PID *pid, float kp, float ki, float kd, float limit);

/**
************************************************************************
* @brief      更新一次 PID 控制器
* @param      pid：PID 状态对象
* @param      target：目标值
* @param      measured：实际测量值
* @param      dt_s：调用周期，单位 s
* @retval     限幅后的控制输出
* @details    包含条件抗积分饱和；dt_s 小于等于 0 时不计算微分项
************************************************************************
**/
float PID_Update(PID *pid, float target, float measured, float dt_s);

/**
************************************************************************
* @brief      清零 PID 动态状态
* @param      pid：PID 状态对象
* @retval     void
* @details    保留 Kp/Ki/Kd 和输出限幅，只清除积分量与上一误差
************************************************************************
**/
void PID_Reset(PID *pid);

#endif
