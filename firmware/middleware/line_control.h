#ifndef LINE_CONTROL_H
#define LINE_CONTROL_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    LINE_PROFILE_FAST = 0,
    LINE_PROFILE_BALANCE
} LineControlProfile;

typedef enum {
    LINE_CONTROL_TRACKING = 0,
    LINE_CONTROL_LAP_COMPLETE,
    LINE_CONTROL_LOST_STOP
} LineControlState;

typedef struct {
    uint8_t bits;
    float left_distance_mm;
    float right_distance_mm;
    float straight_speed_mm_s;
    float speed_limit_mm_s;
    float yaw_rate_gain;
    float dt_s;
    bool finish_enabled;
} LineControlInput;

typedef struct {
    float error;
    float yaw_rate_target_dps;
    float correction_mm_s;
    float base_speed_mm_s;
    float left_target_mm_s;
    float right_target_mm_s;
    float elapsed_s;
    float lap_time_s;
    uint8_t used_bits;
    uint8_t active_count;
    LineControlState state;
    bool line_visible;
    bool lap_complete;
    bool stop_required;
} LineControlOutput;

/**
************************************************************************
* @brief      配置H题四路数字灰度循迹控制器
* @param      kp：离散灰度误差到目标角速度的比例系数，单位 deg/s
* @param      kd：滤波误差微分到目标角速度的系数，单位 deg
* @param      fast_speed_mm_s：快速一圈模式巡航速度，单位 mm/s
* @param      balance_speed_mm_s：平衡一圈模式巡航速度，单位 mm/s
* @retval     void
* @details    S2/S3负责循迹，S0/S5只负责A点横向启停线识别
************************************************************************
**/
void LineControl_Configure(float kp, float kd, float fast_speed_mm_s,
                           float balance_speed_mm_s);

/**
************************************************************************
* @brief      启动指定的H题循迹运行档案
* @param      profile：快速一圈或平衡一圈运行档案
* @retval     void
* @details    清空误差、计时和计圈状态，并从0速度开始五次S曲线加速
************************************************************************
**/
void LineControl_Start(LineControlProfile profile);

/**
************************************************************************
* @brief      重新执行循迹运动部分的平滑启动
* @param      void
* @retval     void
* @details    保留圈时、里程和A点状态，仅清除转向滤波并把运动速度从0重新拉升
************************************************************************
**/
void LineControl_ResumeMotion(void);

/**
************************************************************************
* @brief      清空循迹控制器运行状态
* @param      void
* @retval     void
* @details    保留已配置参数，停止计时并恢复到快速档案初始状态
************************************************************************
**/
void LineControl_Reset(void);

/**
************************************************************************
* @brief      从六路原始位图中保留当前循迹真正使用的四路
* @param      raw_bits：S0至S5对应bit0至bit5的原始位图
* @retval     只包含S0、S2、S3、S5的位图
* @details    S1和S4被明确忽略，不参与纠偏、A点识别、显示或遥测
************************************************************************
**/
uint8_t LineControl_FilterBits(uint8_t raw_bits);

/**
************************************************************************
* @brief      判断当前灰度位图是否至少有一个中心循迹探头检测到黑线
* @param      raw_bits：S0至S5对应bit0至bit5的原始位图
* @retval     true表示S2或S3检测到黑线，false表示中心循迹线不可见
* @details    启动前检查与应用层故障提示共用，S0和S5横线探头不参与判断
************************************************************************
**/
bool LineControl_TrackingVisible(uint8_t raw_bits);

/**
************************************************************************
* @brief      执行一次H题环形线路循迹与计圈状态机
* @param      input：灰度位图、里程、速度上限、终点许可和控制周期
* @retval     循迹误差、目标角速度、平滑速度、计时、计圈和故障状态
* @details    S2/S3生成目标角速度，S0/S5只在应用层允许后检测A点终点
************************************************************************
**/
LineControlOutput LineControl_Update(const LineControlInput *input);

#endif
