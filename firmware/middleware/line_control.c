#include "line_control.h"

#include <stddef.h>

#define LINE_SENSOR_S0_BIT              (0x01U)
#define LINE_SENSOR_S2_BIT              (0x04U)
#define LINE_SENSOR_S3_BIT              (0x08U)
#define LINE_SENSOR_S5_BIT              (0x20U)
#define LINE_TRACK_BITS                 (LINE_SENSOR_S2_BIT | LINE_SENSOR_S3_BIT)
#define LINE_MARK_BITS                  (LINE_SENSOR_S0_BIT | LINE_SENSOR_S5_BIT)
#define LINE_USED_BITS                  (LINE_TRACK_BITS | LINE_MARK_BITS)
#define LINE_FAST_RAMP_S                (0.80f)
#define LINE_BALANCE_RAMP_S             (2.00f)
#define LINE_MARK_CLEAR_HOLD_S          (0.05f)
#define LINE_MARK_FINISH_HOLD_S         (0.03f)
#define LINE_MIN_LAP_DISTANCE_MM        (4000.0f)
#define LINE_DEFAULT_DT_S               (0.01f)
#define LINE_FAST_LOST_STOP_S           (0.25f)
#define LINE_BALANCE_LOST_STOP_S        (0.10f)
#define LINE_FAST_ERROR_FILTER_TAU_S    (0.07f)
#define LINE_BALANCE_ERROR_FILTER_TAU_S (0.12f)
#define LINE_DERIVATIVE_FILTER_GAIN     (0.20f)
#define LINE_RATE_TARGET_LIMIT_DPS      (100.0f)
#define LINE_FAST_CURVE_RATE_GAIN       (2.10f)
#define LINE_BALANCE_STRAIGHT_RATE_GAIN (1.00f)
#define LINE_BALANCE_CURVE_RATE_GAIN    (1.43f)
#define LINE_FAST_RATE_SLEW_DPS2        (500.0f)
#define LINE_BALANCE_RATE_SLEW_DPS2     (300.0f)
#define LINE_CURVE_ENTER_ERROR          (0.35f)
#define LINE_CURVE_EXIT_ERROR           (0.15f)
#define LINE_FAST_CURVE_SPEED_RATIO     (0.86f)
#define LINE_BALANCE_CURVE_SPEED_RATIO  (0.85f)
#define LINE_LOST_RECOVERY_SPEED_RATIO  (0.55f)
#define LINE_FAST_SPEED_ACCEL_MM_S2     (180.0f)
#define LINE_FAST_SPEED_DECEL_MM_S2     (450.0f)
#define LINE_BALANCE_SPEED_ACCEL_MM_S2  (120.0f)
#define LINE_BALANCE_SPEED_DECEL_MM_S2  (150.0f)

typedef struct {
    float kp;
    float kd;
    float fast_speed_mm_s;
    float balance_speed_mm_s;
    float last_error;
    float filtered_error;
    float previous_filtered_error;
    float filtered_derivative;
    float yaw_rate_target_dps;
    float base_speed_mm_s;
    float elapsed_s;
    float motion_elapsed_s;
    float lap_time_s;
    float lost_elapsed_s;
    float mark_clear_elapsed_s;
    float mark_finish_elapsed_s;
    float start_left_distance_mm;
    float start_right_distance_mm;
    LineControlProfile profile;
    LineControlState state;
    bool have_last_error;
    bool have_start_distance;
    bool departed_start_mark;
    bool lap_complete;
    bool curve_active;
} LineControlContext;

static LineControlContext g_line;

/**
************************************************************************
* @brief      将浮点数限制在指定闭区间
* @param      value：待限制数值
* @param      minimum：允许的最小值
* @param      maximum：允许的最大值
* @retval     限制后的数值
* @details    仅供循迹模块内部处理参数和速度目标限幅
************************************************************************
**/
static float clampf(float value, float minimum, float maximum)
{
    if (value < minimum) return minimum;
    if (value > maximum) return maximum;
    return value;
}

/**
************************************************************************
* @brief      计算浮点数绝对值
* @param      value：输入数值
* @retval     输入数值的非负绝对值
* @details    用于两侧编码器累计位移和误差幅值计算
************************************************************************
**/
static float absf(float value)
{
    return (value < 0.0f) ? -value : value;
}

/**
************************************************************************
* @brief      按最大变化速度把当前值平滑移向目标值
* @param      current：当前数值
* @param      target：目标数值
* @param      maximum_step：本周期允许的最大绝对变化量
* @retval     本周期更新后的数值
* @details    用于限制目标角速度换向和弯道速度恢复时的突变
************************************************************************
**/
static float move_toward(float current, float target, float maximum_step)
{
    float delta = target - current;
    if (delta > maximum_step) delta = maximum_step;
    if (delta < -maximum_step) delta = -maximum_step;
    return current + delta;
}

/**
************************************************************************
* @brief      取得本次状态机使用的安全控制周期
* @param      dt_s：调用者提供的控制周期，单位 s
* @retval     0.001至0.1 s范围内的有效周期
* @details    非法周期使用10 ms默认值，保证计时和微分计算稳定
************************************************************************
**/
static float valid_dt(float dt_s)
{
    if (dt_s <= 0.0f) return LINE_DEFAULT_DT_S;
    return clampf(dt_s, 0.001f, 0.1f);
}

/**
************************************************************************
* @brief      计算五次平滑阶跃曲线
* @param      progress：从0到1的归一化启动进度
* @retval     从0平滑变化到1的速度比例
* @details    使用10t^3-15t^4+6t^5，使起止速度、加速度连续且加速度为0
************************************************************************
**/
static float smoother_step(float progress)
{
    float t = clampf(progress, 0.0f, 1.0f);
    float t2 = t * t;
    float t3 = t2 * t;
    return t3 * (10.0f + t * (-15.0f + 6.0f * t));
}

/**
************************************************************************
* @brief      获取当前运行档案的巡航速度
* @param      void
* @retval     快速或平衡模式巡航速度，单位 mm/s
* @details    档案在LineControl_Start中锁定，运行过程中不会突然切换
************************************************************************
**/
static float profile_speed(void)
{
    return (g_line.profile == LINE_PROFILE_BALANCE) ?
        g_line.balance_speed_mm_s : g_line.fast_speed_mm_s;
}

/**
************************************************************************
* @brief      获取当前运行档案的S曲线启动时间
* @param      void
* @retval     启动曲线持续时间，单位 s
* @details    快速模式0.8 s，平衡模式2.0 s
************************************************************************
**/
static float profile_ramp_time(void)
{
    return (g_line.profile == LINE_PROFILE_BALANCE) ?
        LINE_BALANCE_RAMP_S : LINE_FAST_RAMP_S;
}

/**
************************************************************************
* @brief      获取当前运行档案进入弯道后的速度比例
* @param      void
* @retval     快速模式0.86，平衡模式0.85
* @details    仅由中间双探头的持续偏差触发，用于高速弯道提前降低巡航速度
************************************************************************
**/
static float profile_curve_speed_ratio(void)
{
    return (g_line.profile == LINE_PROFILE_BALANCE) ?
        LINE_BALANCE_CURVE_SPEED_RATIO : LINE_FAST_CURVE_SPEED_RATIO;
}

/**
************************************************************************
* @brief      获取当前运行档案的纵向加速度限制
* @param      void
* @retval     FAST为180 mm/s²，BALANCE为120 mm/s²
* @details    平衡模式降低巡航速度恢复斜率，减小纵向加速度突变对小球的扰动
************************************************************************
**/
static float profile_speed_accel(void)
{
    return (g_line.profile == LINE_PROFILE_BALANCE) ?
        LINE_BALANCE_SPEED_ACCEL_MM_S2 : LINE_FAST_SPEED_ACCEL_MM_S2;
}

/**
************************************************************************
* @brief      获取当前运行档案的纵向减速度限制
* @param      void
* @retval     FAST为450 mm/s²，BALANCE为150 mm/s²
* @details    平衡模式平缓进入弯道和限速阶段；安全停车仍由应用层立即切断电机
************************************************************************
**/
static float profile_speed_decel(void)
{
    return (g_line.profile == LINE_PROFILE_BALANCE) ?
        LINE_BALANCE_SPEED_DECEL_MM_S2 : LINE_FAST_SPEED_DECEL_MM_S2;
}

/**
************************************************************************
* @brief      获取当前运行档案的灰度误差低通时间常数
* @param      void
* @retval     FAST为0.07 s，BALANCE为0.12 s
* @details    快速模式需要更早建立纠偏，平衡模式保留更平缓的误差变化
************************************************************************
**/
static float profile_error_filter_tau(void)
{
    return (g_line.profile == LINE_PROFILE_BALANCE) ?
        LINE_BALANCE_ERROR_FILTER_TAU_S : LINE_FAST_ERROR_FILTER_TAU_S;
}

/**
************************************************************************
* @brief      获取当前运行档案的目标角速度增益倍率
* @param      void
* @retval     FAST弯道为2.10；BALANCE直道为1.00、弯道为1.43
* @details    根据169mm新车轮距提高弯道差速需求，直道保持较低灵敏度
************************************************************************
**/
static float profile_rate_gain(void)
{
    if (g_line.profile == LINE_PROFILE_BALANCE) {
        return g_line.curve_active ?
            LINE_BALANCE_CURVE_RATE_GAIN :
            LINE_BALANCE_STRAIGHT_RATE_GAIN;
    }
    return LINE_FAST_CURVE_RATE_GAIN;
}

/**
************************************************************************
* @brief      获取当前运行档案的目标角速度变化率限制
* @param      void
* @retval     FAST为500 deg/s²，BALANCE为300 deg/s²
* @details    快速模式更快建立转向，平衡模式继续抑制滚球受到的突变
************************************************************************
**/
static float profile_rate_slew(void)
{
    return (g_line.profile == LINE_PROFILE_BALANCE) ?
        LINE_BALANCE_RATE_SLEW_DPS2 : LINE_FAST_RATE_SLEW_DPS2;
}

/**
************************************************************************
* @brief      获取当前运行档案允许的连续失线时间
* @param      void
* @retval     FAST为0.25 s，BALANCE为0.10 s
* @details    FAST在降速并保持最后转向时获得更长重捕窗口
************************************************************************
**/
static float profile_lost_stop_time(void)
{
    return (g_line.profile == LINE_PROFILE_BALANCE) ?
        LINE_BALANCE_LOST_STOP_S : LINE_FAST_LOST_STOP_S;
}

/**
************************************************************************
* @brief      统计中间两个循迹探头的有效数量
* @param      bits：已经过滤后的四路有效位图
* @retval     S2和S3中检测到黑线的数量，范围0至2
* @details    外侧S0和S5不参与循迹有效数量和方向误差
************************************************************************
**/
static uint8_t tracking_hit_count(uint8_t bits)
{
    uint8_t hits = 0U;
    if ((bits & LINE_SENSOR_S2_BIT) != 0U) hits++;
    if ((bits & LINE_SENSOR_S3_BIT) != 0U) hits++;
    return hits;
}

/**
************************************************************************
* @brief      根据中间双探头计算离散横向误差
* @param      bits：已经过滤后的四路有效位图
* @retval     S2单独有效为-1，双探头有效为0，S3单独有效为+1
* @details    外侧探头间距较大，因此完全不参与转向误差
************************************************************************
**/
static float tracking_error(uint8_t bits)
{
    bool s2 = (bits & LINE_SENSOR_S2_BIT) != 0U;
    bool s3 = (bits & LINE_SENSOR_S3_BIT) != 0U;
    if (s2 && !s3) return -1.0f;
    if (!s2 && s3) return 1.0f;
    return 0.0f;
}

/**
************************************************************************
* @brief      判断任一外侧探头是否扫到A点横向启停线
* @param      bits：已经过滤后的四路有效位图
* @retval     true表示S0或S5至少一路检测到黑线
* @details    中间双探头始终用于主环线；允许车辆斜向驶入A点时由单侧外探头触发
************************************************************************
**/
static bool start_mark_present(uint8_t bits)
{
    return (bits & LINE_MARK_BITS) != 0U;
}

/**
************************************************************************
* @brief      计算本次运行左右轮累计位移的平均绝对值
* @param      input：包含左右轮当前累计里程的循迹输入
* @retval     从启动点开始的两轮平均行驶距离，单位 mm
* @details    仅用于防止刚离开A点时抖动重复触发终点
************************************************************************
**/
static float travelled_distance(const LineControlInput *input)
{
    float left = absf(input->left_distance_mm -
                      g_line.start_left_distance_mm);
    float right = absf(input->right_distance_mm -
                       g_line.start_right_distance_mm);
    return 0.5f * (left + right);
}

/**
************************************************************************
* @brief      从六路原始位图中保留当前循迹真正使用的四路
* @param      raw_bits：S0至S5对应bit0至bit5的原始位图
* @retval     只包含S0、S2、S3、S5的位图
* @details    S1和S4被明确忽略，不参与纠偏、A点识别、显示或遥测
************************************************************************
**/
uint8_t LineControl_FilterBits(uint8_t raw_bits)
{
    return raw_bits & LINE_USED_BITS;
}

/**
************************************************************************
* @brief      判断当前灰度位图是否至少有一个中心循迹探头检测到黑线
* @param      raw_bits：S0至S5对应bit0至bit5的原始位图
* @retval     true表示S2或S3检测到黑线，false表示中心循迹线不可见
* @details    先按循迹控制器的有效位规则过滤，再检查S2和S3
************************************************************************
**/
bool LineControl_TrackingVisible(uint8_t raw_bits)
{
    return (LineControl_FilterBits(raw_bits) & LINE_TRACK_BITS) != 0U;
}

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
                           float balance_speed_mm_s)
{
    g_line.kp = clampf(kp, 0.0f, 300.0f);
    g_line.kd = clampf(kd, 0.0f, 10.0f);
    g_line.fast_speed_mm_s = clampf(fast_speed_mm_s, 100.0f, 600.0f);
    g_line.balance_speed_mm_s =
        clampf(balance_speed_mm_s, 100.0f, 500.0f);
    LineControl_Reset();
}

/**
************************************************************************
* @brief      启动指定的H题循迹运行档案
* @param      profile：快速一圈或平衡一圈运行档案
* @retval     void
* @details    清空误差、计时和计圈状态，并从0速度开始五次S曲线加速
************************************************************************
**/
void LineControl_Start(LineControlProfile profile)
{
    LineControl_Reset();
    g_line.profile = (profile == LINE_PROFILE_BALANCE) ?
        LINE_PROFILE_BALANCE : LINE_PROFILE_FAST;
}

/**
************************************************************************
* @brief      重新执行循迹运动部分的平滑启动
* @param      void
* @retval     void
* @details    保留圈时、里程和A点状态，仅清除转向滤波并把运动速度从0重新拉升
************************************************************************
**/
void LineControl_ResumeMotion(void)
{
    g_line.last_error = 0.0f;
    g_line.filtered_error = 0.0f;
    g_line.previous_filtered_error = 0.0f;
    g_line.filtered_derivative = 0.0f;
    g_line.yaw_rate_target_dps = 0.0f;
    g_line.base_speed_mm_s = 0.0f;
    g_line.motion_elapsed_s = 0.0f;
    g_line.lost_elapsed_s = 0.0f;
    g_line.have_last_error = false;
    g_line.curve_active = false;
}

/**
************************************************************************
* @brief      清空循迹控制器运行状态
* @param      void
* @retval     void
* @details    保留已配置参数，停止计时并恢复到快速档案初始状态
************************************************************************
**/
void LineControl_Reset(void)
{
    const float kp = g_line.kp;
    const float kd = g_line.kd;
    const float fast_speed_mm_s = g_line.fast_speed_mm_s;
    const float balance_speed_mm_s = g_line.balance_speed_mm_s;

    g_line = (LineControlContext){0};
    g_line.kp = kp;
    g_line.kd = kd;
    g_line.fast_speed_mm_s = fast_speed_mm_s;
    g_line.balance_speed_mm_s = balance_speed_mm_s;
    g_line.profile = LINE_PROFILE_FAST;
    g_line.state = LINE_CONTROL_TRACKING;
}

/**
************************************************************************
* @brief      执行一次H题环形线路循迹与计圈状态机
* @param      input：六路原始位图、左右轮累计里程和控制周期
* @retval     循迹误差、目标角速度、平滑速度、计时、计圈和故障状态
* @details    S2/S3生成目标角速度，S0/S5只检测A点；不直接读取IMU或硬件
************************************************************************
**/
LineControlOutput LineControl_Update(const LineControlInput *input)
{
    LineControlOutput output = {0};
    float dt_s;
    float commanded_speed;
    float curve_speed;
    float speed_target;
    float startup_limit;
    uint8_t bits;
    uint8_t hits;
    bool mark_present;

    if (input == NULL) {
        output.state = LINE_CONTROL_LOST_STOP;
        output.stop_required = true;
        return output;
    }

    dt_s = valid_dt(input->dt_s);
    bits = LineControl_FilterBits(input->bits);
    hits = tracking_hit_count(bits);
    mark_present = start_mark_present(bits);

    if (!g_line.have_start_distance) {
        g_line.start_left_distance_mm = input->left_distance_mm;
        g_line.start_right_distance_mm = input->right_distance_mm;
        g_line.have_start_distance = true;
    }

    g_line.elapsed_s += dt_s;
    g_line.motion_elapsed_s += dt_s;
    output.used_bits = bits;
    output.active_count = hits;
    output.line_visible = (hits != 0U);
    output.elapsed_s = g_line.elapsed_s;
    output.lap_time_s = g_line.lap_time_s;
    output.lap_complete = g_line.lap_complete;
    output.state = g_line.state;

    if (g_line.state == LINE_CONTROL_LOST_STOP) {
        output.stop_required = true;
        return output;
    }

    if (!g_line.departed_start_mark) {
        if (mark_present) {
            g_line.mark_clear_elapsed_s = 0.0f;
        } else {
            g_line.mark_clear_elapsed_s += dt_s;
            if (g_line.mark_clear_elapsed_s >= LINE_MARK_CLEAR_HOLD_S) {
                g_line.departed_start_mark = true;
            }
        }
    } else if (!g_line.lap_complete && input->finish_enabled &&
               travelled_distance(input) >= LINE_MIN_LAP_DISTANCE_MM) {
        if (mark_present) {
            g_line.mark_finish_elapsed_s += dt_s;
            if (g_line.mark_finish_elapsed_s >= LINE_MARK_FINISH_HOLD_S) {
                g_line.lap_complete = true;
                g_line.lap_time_s = g_line.elapsed_s;
                g_line.state = LINE_CONTROL_LAP_COMPLETE;
            }
        } else {
            g_line.mark_finish_elapsed_s = 0.0f;
        }
    } else if (!input->finish_enabled) {
        g_line.mark_finish_elapsed_s = 0.0f;
    }

    output.state = g_line.state;
    output.lap_complete = g_line.lap_complete;
    output.lap_time_s = g_line.lap_time_s;

    if (g_line.lap_complete && g_line.profile == LINE_PROFILE_FAST) {
        return output;
    }

    if (hits == 0U) {
        g_line.lost_elapsed_s += dt_s;
        output.error = g_line.have_last_error ? g_line.last_error : 0.0f;
        if (g_line.lost_elapsed_s >= profile_lost_stop_time()) {
            g_line.state = LINE_CONTROL_LOST_STOP;
            output = (LineControlOutput){0};
            output.used_bits = bits;
            output.elapsed_s = g_line.elapsed_s;
            output.lap_time_s = g_line.lap_time_s;
            output.lap_complete = g_line.lap_complete;
            output.state = g_line.state;
            output.stop_required = true;
            return output;
        }
    } else {
        float filter_gain;
        float derivative;
        float desired_rate;
        g_line.lost_elapsed_s = 0.0f;
        output.error = tracking_error(bits);
        filter_gain = dt_s / (profile_error_filter_tau() + dt_s);
        g_line.filtered_error +=
            filter_gain * (output.error - g_line.filtered_error);
        derivative = (g_line.filtered_error -
                      g_line.previous_filtered_error) / dt_s;
        g_line.previous_filtered_error = g_line.filtered_error;
        g_line.filtered_derivative +=
            LINE_DERIVATIVE_FILTER_GAIN *
            (derivative - g_line.filtered_derivative);
        g_line.last_error = output.error;
        g_line.have_last_error = true;
        desired_rate =
            (g_line.kp * g_line.filtered_error) +
            (g_line.kd * g_line.filtered_derivative);
        if (input->yaw_rate_gain >= 0.1f &&
            input->yaw_rate_gain <= 5.0f) {
            desired_rate *= input->yaw_rate_gain;
        } else {
            desired_rate *= profile_rate_gain();
        }
        desired_rate = clampf(
            desired_rate, -LINE_RATE_TARGET_LIMIT_DPS,
            LINE_RATE_TARGET_LIMIT_DPS);
        g_line.yaw_rate_target_dps = move_toward(
            g_line.yaw_rate_target_dps, desired_rate,
            profile_rate_slew() * dt_s);
    }

    if (!g_line.curve_active &&
        absf(g_line.filtered_error) >= LINE_CURVE_ENTER_ERROR) {
        g_line.curve_active = true;
    } else if (g_line.curve_active &&
               absf(g_line.filtered_error) <= LINE_CURVE_EXIT_ERROR) {
        g_line.curve_active = false;
    }

    commanded_speed = profile_speed();
    if (input->straight_speed_mm_s >= 100.0f &&
        input->straight_speed_mm_s <= 600.0f) {
        commanded_speed = input->straight_speed_mm_s;
    }
    if (input->speed_limit_mm_s >= 100.0f &&
        input->speed_limit_mm_s < commanded_speed) {
        commanded_speed = input->speed_limit_mm_s;
    }
    curve_speed = profile_speed() * profile_curve_speed_ratio();
    if (input->speed_limit_mm_s >= 100.0f &&
        input->speed_limit_mm_s < curve_speed) {
        curve_speed = input->speed_limit_mm_s;
    }
    startup_limit = commanded_speed *
        smoother_step(g_line.motion_elapsed_s / profile_ramp_time());
    if (g_line.lost_elapsed_s > 0.0f) {
        speed_target = commanded_speed *
            LINE_LOST_RECOVERY_SPEED_RATIO;
    } else {
        speed_target = g_line.curve_active ?
            curve_speed : commanded_speed;
    }
    if (speed_target > startup_limit) speed_target = startup_limit;
    if (g_line.motion_elapsed_s <= profile_ramp_time()) {
        g_line.base_speed_mm_s = speed_target;
    } else {
        float slew = (speed_target < g_line.base_speed_mm_s) ?
            profile_speed_decel() : profile_speed_accel();
        g_line.base_speed_mm_s = move_toward(
            g_line.base_speed_mm_s, speed_target, slew * dt_s);
    }

    output.yaw_rate_target_dps = g_line.yaw_rate_target_dps;
    output.base_speed_mm_s = g_line.base_speed_mm_s;
    output.left_target_mm_s = output.base_speed_mm_s;
    output.right_target_mm_s = output.base_speed_mm_s;
    return output;
}
