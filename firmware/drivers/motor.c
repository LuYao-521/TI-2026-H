#include "motor.h"
#include "board_config.h"
#include "ti_msp_dl_config.h"

static int16_t g_target_left;
static int16_t g_target_right;
static MotorStatus g_status;
static uint16_t g_stall_left_ms;
static uint16_t g_stall_right_ms;

/**
************************************************************************
* @brief      将电机命令限制到板级安全范围
* @param      value：待限制的千分比命令
* @retval     限幅后的千分比命令
* @details    使用 BOARD_MOTOR_DEFAULT_LIMIT 作为正负上限
************************************************************************
**/
static int16_t clamp(int16_t value)
{
    if (value > BOARD_MOTOR_DEFAULT_LIMIT) return BOARD_MOTOR_DEFAULT_LIMIT;
    if (value < -BOARD_MOTOR_DEFAULT_LIMIT) return -BOARD_MOTOR_DEFAULT_LIMIT;
    return value;
}

/**
************************************************************************
* @brief      对电机命令执行单周期斜坡限制
* @param      now：当前已应用命令
* @param      target：目标命令
* @retval     本个 10 ms 周期允许应用的新命令
* @details    每周期变化量不超过 BOARD_MOTOR_SLEW_PER_10MS
************************************************************************
**/
static int16_t slew(int16_t now, int16_t target)
{
    int16_t delta = (int16_t)(target - now);
    if (delta > BOARD_MOTOR_SLEW_PER_10MS) delta = BOARD_MOTOR_SLEW_PER_10MS;
    if (delta < -BOARD_MOTOR_SLEW_PER_10MS) delta = -BOARD_MOTOR_SLEW_PER_10MS;
    return (int16_t)(now + delta);
}

/**
************************************************************************
* @brief      将单侧电机命令写入 TB6612 方向和 PWM
* @param      left：true 选择左电机，false 选择右电机
* @param      command：有符号千分比命令
* @retval     void
* @details    内部处理实车左右安装极性和定时器反相比较值
************************************************************************
**/
static void set_one(bool left, int16_t command)
{
    GPIO_Regs *p1 = left ? GPIO_MOTOR_DIR_AIN1_PORT : GPIO_MOTOR_DIR_BIN1_PORT;
    GPIO_Regs *p2 = left ? GPIO_MOTOR_DIR_AIN2_PORT : GPIO_MOTOR_DIR_BIN2_PORT;
    uint32_t n1 = left ? GPIO_MOTOR_DIR_AIN1_PIN : GPIO_MOTOR_DIR_BIN1_PIN;
    uint32_t n2 = left ? GPIO_MOTOR_DIR_AIN2_PIN : GPIO_MOTOR_DIR_BIN2_PIN;
    DL_TIMER_CC_INDEX cc = left ? GPIO_MOTOR_PWM_C0_IDX : GPIO_MOTOR_PWM_C1_IDX;
    if ((left && (BOARD_MOTOR_LEFT_INVERTED != 0U)) ||
        (!left && (BOARD_MOTOR_RIGHT_INVERTED != 0U))) {
        command = (int16_t)-command;
    }
    uint16_t magnitude = (command < 0) ? (uint16_t)(-command) : (uint16_t)command;
    uint32_t compare = BOARD_MOTOR_PWM_PERIOD -
        ((uint32_t)magnitude * BOARD_MOTOR_PWM_PERIOD / 1000U);

    if (command > 0) {
        DL_GPIO_setPins(p1, n1); DL_GPIO_clearPins(p2, n2);
    } else if (command < 0) {
        DL_GPIO_clearPins(p1, n1); DL_GPIO_setPins(p2, n2);
    } else {
        DL_GPIO_clearPins(p1, n1); DL_GPIO_clearPins(p2, n2);
    }
    DL_TimerG_setCaptureCompareValue(MOTOR_PWM_INST, compare, cc);
}

void Motor_Init(void)
{
    g_target_left = 0;
    g_target_right = 0;
    g_status.left_applied = 0;
    g_status.right_applied = 0;
    g_status.enabled = false;
    g_status.stalled = false;
    set_one(true, 0);
    set_one(false, 0);
    DL_TimerG_startCounter(MOTOR_PWM_INST);
}

void Motor_Enable(bool enable)
{
    if (g_status.stalled) enable = false;
    g_status.enabled = enable;
    if (!enable) {
        g_target_left = 0;
        g_target_right = 0;
    }
}

void Motor_SetTarget(int16_t left_permille, int16_t right_permille)
{
    if (!g_status.enabled || g_status.stalled) return;
    g_target_left = clamp(left_permille);
    g_target_right = clamp(right_permille);
}

/**
************************************************************************
* @brief      更新单侧电机堵转累计时间
* @param      cmd：当前已应用千分比命令
* @param      delta：本周期编码器计数增量
* @param      elapsed：此前累计疑似堵转时间，单位 ms
* @retval     更新后的疑似堵转累计时间
* @details    命令足够大但编码器运动不足时按 10 ms 累加，否则清零
************************************************************************
**/
static uint16_t stall_update(int16_t cmd, int32_t delta, uint16_t elapsed)
{
    int32_t abs_delta = (delta < 0) ? -delta : delta;
    int16_t abs_cmd = (cmd < 0) ? (int16_t)-cmd : cmd;
    if ((abs_cmd >= BOARD_STALL_COMMAND_THRESHOLD) &&
        (abs_delta < BOARD_STALL_MIN_COUNTS_10MS)) {
        if (elapsed < BOARD_STALL_TIMEOUT_MS) elapsed += 10U;
    } else {
        elapsed = 0U;
    }
    return elapsed;
}

void Motor_Service10ms(int32_t left_delta, int32_t right_delta)
{
    int16_t left_target = g_status.enabled ? g_target_left : 0;
    int16_t right_target = g_status.enabled ? g_target_right : 0;
    g_status.left_applied = slew(g_status.left_applied, left_target);
    g_status.right_applied = slew(g_status.right_applied, right_target);
    g_stall_left_ms = stall_update(g_status.left_applied, left_delta, g_stall_left_ms);
    g_stall_right_ms = stall_update(g_status.right_applied, right_delta, g_stall_right_ms);
    if ((g_stall_left_ms >= BOARD_STALL_TIMEOUT_MS) ||
        (g_stall_right_ms >= BOARD_STALL_TIMEOUT_MS)) {
        g_status.stalled = true;
        Motor_EmergencyStop();
    }
    set_one(true, g_status.left_applied);
    set_one(false, g_status.right_applied);
}

void Motor_EmergencyStop(void)
{
    g_target_left = 0;
    g_target_right = 0;
    g_status.left_applied = 0;
    g_status.right_applied = 0;
    g_status.enabled = false;
    set_one(true, 0);
    set_one(false, 0);
}

void Motor_ClearFault(void)
{
    g_status.stalled = false;
    g_stall_left_ms = 0U;
    g_stall_right_ms = 0U;
}

MotorStatus Motor_GetStatus(void) { return g_status; }
