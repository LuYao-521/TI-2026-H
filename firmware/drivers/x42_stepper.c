#include "x42_stepper.h"

#include "board_config.h"
#include "x42_pulse_bsp.h"

#include <stdint.h>

static int32_t g_position_pulses;
static int32_t g_target_pulses;
static int8_t g_move_sign;
static uint32_t g_last_completed;
static uint32_t g_frequency_hz;
static uint32_t g_start_frequency_hz;
static uint32_t g_cruise_frequency_hz;
static uint32_t g_accel_hz_per_ms;

/**
************************************************************************
* @brief      把板级已完成脉冲同步到 X42S 软件位置
* @param      void
* @retval     void
* @details    只累计相对上次服务新增的脉冲，兼容运动中急停和正常到位
************************************************************************
**/
static void sync_position(void)
{
    uint32_t completed = X42PulseBsp_Completed();
    uint32_t delta = completed - g_last_completed;

    if (delta > 0U) {
        g_position_pulses += g_move_sign * (int32_t)delta;
        g_last_completed = completed;
    }
}

/**
************************************************************************
* @brief      初始化 X42S 脉冲输入驱动
* @param      void
* @retval     void
* @details    将软件位置清零并初始化 PB8/PB9 板级资源，零位必须对应约定的机械上电姿态
************************************************************************
**/
void X42Stepper_Init(void)
{
    g_position_pulses = 0;
    g_target_pulses = 0;
    g_move_sign = 1;
    g_last_completed = 0U;
    g_start_frequency_hz = BOARD_X42_START_FREQUENCY_HZ;
    g_cruise_frequency_hz = BOARD_X42_CRUISE_FREQUENCY_HZ;
    g_accel_hz_per_ms = BOARD_X42_ACCEL_HZ_PER_MS;
    g_frequency_hz = BOARD_X42_START_FREQUENCY_HZ;
    X42PulseBsp_Init();
}

/**
************************************************************************
* @brief      执行 X42S 驱动的 1 ms 非阻塞服务
* @param      void
* @retval     void
* @details    同步已完成脉冲位置并按剩余距离更新梯形加减速频率
************************************************************************
**/
void X42Stepper_Service1ms(void)
{
    uint32_t remaining;
    uint32_t start_squared;
    uint32_t frequency_squared;
    uint32_t braking_distance;

    sync_position();
    if (!X42PulseBsp_IsBusy()) {
        if (g_position_pulses != g_target_pulses &&
            X42PulseBsp_Remaining() == 0U) {
            g_target_pulses = g_position_pulses;
        }
        return;
    }

    remaining = X42PulseBsp_Remaining();
    start_squared = g_start_frequency_hz * g_start_frequency_hz;
    frequency_squared = g_frequency_hz * g_frequency_hz;
    braking_distance = (frequency_squared > start_squared) ?
        ((frequency_squared - start_squared) /
         (2U * g_accel_hz_per_ms * 1000U)) : 0U;

    if (remaining <= braking_distance &&
        g_frequency_hz > g_start_frequency_hz) {
        if (g_frequency_hz >
            g_start_frequency_hz + g_accel_hz_per_ms) {
            g_frequency_hz -= g_accel_hz_per_ms;
        } else {
            g_frequency_hz = g_start_frequency_hz;
        }
    } else if (g_frequency_hz < g_cruise_frequency_hz) {
        g_frequency_hz += g_accel_hz_per_ms;
        if (g_frequency_hz > g_cruise_frequency_hz) {
            g_frequency_hz = g_cruise_frequency_hz;
        }
    }
    X42PulseBsp_SetFrequency(g_frequency_hz);
}

/**
************************************************************************
* @brief      配置X42S有限脉冲运动使用的梯形速度参数
* @param      start_frequency_hz：每次启动或反向重新启动的脉冲频率
* @param      cruise_frequency_hz：梯形速度曲线允许的最高脉冲频率
* @param      accel_hz_per_ms：每毫秒增加或减少的脉冲频率
* @retval     true表示空闲时参数已接受，false表示参数非法或电机正在运动
* @details    仅修改后续运动参数，不中断当前脉冲，也不改变软件位置和目标位置
************************************************************************
**/
bool X42Stepper_SetMotionProfile(uint32_t start_frequency_hz,
                                 uint32_t cruise_frequency_hz,
                                 uint32_t accel_hz_per_ms)
{
    if (X42PulseBsp_IsBusy() || start_frequency_hz == 0U ||
        cruise_frequency_hz < start_frequency_hz ||
        accel_hz_per_ms == 0U) {
        return false;
    }
    g_start_frequency_hz = start_frequency_hz;
    g_cruise_frequency_hz = cruise_frequency_hz;
    g_accel_hz_per_ms = accel_hz_per_ms;
    g_frequency_hz = g_start_frequency_hz;
    return true;
}

/**
************************************************************************
* @brief      请求运动到指定软件脉冲位置
* @param      target_pulses：相对于机械上电姿态的目标脉冲位置
* @retval     true 表示请求已接受，false 表示驱动忙或目标等于当前位置
* @details    运动使用硬件 PWM 和中断计数，函数本身不等待电机到位
************************************************************************
**/
bool X42Stepper_MoveTo(int32_t target_pulses)
{
    int64_t delta;
    uint32_t pulse_count;
    bool direction_high;

    sync_position();
    if (X42PulseBsp_IsBusy()) {
        return false;
    }
    delta = (int64_t)target_pulses - (int64_t)g_position_pulses;
    if (delta == 0) {
        return false;
    }
    if (delta > (int64_t)UINT32_MAX ||
        delta < -(int64_t)UINT32_MAX) {
        return false;
    }
    g_move_sign = delta > 0 ? 1 : -1;
    pulse_count = delta > 0 ?
        (uint32_t)delta : (uint32_t)(-delta);
    direction_high = (g_move_sign > 0);
    if (BOARD_X42_DIR_INVERTED != 0U) {
        direction_high = !direction_high;
    }
    g_target_pulses = target_pulses;
    g_last_completed = 0U;
    g_frequency_hz = g_start_frequency_hz;
    return X42PulseBsp_Start(
        direction_high, pulse_count, g_frequency_hz);
}

/**
************************************************************************
* @brief      在允许运动中的情况下更新X42S目标脉冲位置
* @param      target_pulses：相对于机械上电姿态的新目标脉冲位置
* @retval     true表示新目标已接受或已经到位，false表示参数超界或启动失败
* @details    同方向连续修改剩余脉冲，方向反转时停止同步后以起始频率重新启动
************************************************************************
**/
bool X42Stepper_Retarget(int32_t target_pulses)
{
    int64_t delta;
    int8_t requested_sign;
    uint32_t pulse_count;
    bool direction_high;

    sync_position();
    delta = (int64_t)target_pulses - (int64_t)g_position_pulses;
    if (delta == 0) {
        if (X42PulseBsp_IsBusy()) {
            X42PulseBsp_Stop();
            sync_position();
        }
        g_target_pulses = g_position_pulses;
        return true;
    }
    if (delta > (int64_t)UINT32_MAX ||
        delta < -(int64_t)UINT32_MAX) {
        return false;
    }

    requested_sign = delta > 0 ? 1 : -1;
    pulse_count = delta > 0 ?
        (uint32_t)delta : (uint32_t)(-delta);
    if (X42PulseBsp_IsBusy() &&
        requested_sign == g_move_sign) {
        if (!X42PulseBsp_SetRemaining(pulse_count)) {
            return false;
        }
        g_target_pulses = target_pulses;
        return true;
    }

    if (X42PulseBsp_IsBusy()) {
        X42PulseBsp_Stop();
        sync_position();
        delta = (int64_t)target_pulses -
                (int64_t)g_position_pulses;
        if (delta == 0) {
            g_target_pulses = g_position_pulses;
            return true;
        }
        requested_sign = delta > 0 ? 1 : -1;
        pulse_count = delta > 0 ?
            (uint32_t)delta : (uint32_t)(-delta);
    }

    g_move_sign = requested_sign;
    direction_high = g_move_sign > 0;
    if (BOARD_X42_DIR_INVERTED != 0U) {
        direction_high = !direction_high;
    }
    g_target_pulses = target_pulses;
    g_last_completed = 0U;
    g_frequency_hz = g_start_frequency_hz;
    return X42PulseBsp_Start(
        direction_high, pulse_count, g_frequency_hz);
}

/**
************************************************************************
* @brief      立即停止 X42S 脉冲运动
* @param      void
* @retval     void
* @details    先同步已经完成的脉冲再停表，En=Hold 时电机仍保持停止位置
************************************************************************
**/
void X42Stepper_Stop(void)
{
    X42PulseBsp_Stop();
    sync_position();
    g_target_pulses = g_position_pulses;
}

/**
************************************************************************
* @brief      查询 X42S 是否正在执行有限脉冲运动
* @param      void
* @retval     true 表示正在运动，false 表示空闲
* @details    返回板级脉冲发生器的实时运行状态
************************************************************************
**/
bool X42Stepper_IsBusy(void)
{
    return X42PulseBsp_IsBusy();
}

/**
************************************************************************
* @brief      读取 X42S 软件估算脉冲位置
* @param      void
* @retval     相对于机械上电姿态的有符号脉冲位置
* @details    该位置依据实际已发脉冲计算，不代表独立读取了驱动器磁编码器
************************************************************************
**/
int32_t X42Stepper_Position(void)
{
    sync_position();
    return g_position_pulses;
}

/**
************************************************************************
* @brief      将电机相对角度换算为 X42S 脉冲位置
* @param      motor_offset_deg：相对于机械上电姿态的电机角度，单位 °
* @retval     四舍五入后的有符号脉冲位置
* @details    按 1.8° 电机和 256 细分计算，每圈共 51200 个输入脉冲
************************************************************************
**/
int32_t X42Stepper_DegreesToPulses(float motor_offset_deg)
{
    float pulses = motor_offset_deg *
                   ((float)BOARD_X42_PULSES_PER_REV / 360.0f);

    return pulses >= 0.0f ?
        (int32_t)(pulses + 0.5f) : (int32_t)(pulses - 0.5f);
}

/**
************************************************************************
* @brief      将 X42S 脉冲位置换算为电机相对角度
* @param      pulses：相对于机械上电姿态的有符号脉冲位置
* @retval     电机相对角度，单位 °
* @details    仅用于软件位置显示与运动学反算
************************************************************************
**/
float X42Stepper_PulsesToDegrees(int32_t pulses)
{
    return (float)pulses *
           (360.0f / (float)BOARD_X42_PULSES_PER_REV);
}
