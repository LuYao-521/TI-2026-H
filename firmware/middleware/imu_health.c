#include "imu_health.h"
#include "icm42688.h"
#include "oled.h"

#include <stdint.h>

#define IMU_HEALTH_POWER_STABLE_MS    (1000U)
#define IMU_HEALTH_WARMUP_MS          (15000U)
#define IMU_HEALTH_RESULT_HOLD_MS     (1000U)
#define IMU_HEALTH_CAL_INTERVAL_MS    (5U)
#define IMU_HEALTH_CAL_SAMPLES        (1000U)

typedef enum {
    IMU_HEALTH_IDLE = 0,
    IMU_HEALTH_POWER_STABLE,
    IMU_HEALTH_WARMUP,
    IMU_HEALTH_CALIBRATING,
    IMU_HEALTH_RESULT_HOLD,
    IMU_HEALTH_COMPLETE
} ImuHealthState;

static ImuHealthState g_state;
static bool g_imu_ok;
static bool g_oled_ok;
static bool g_result;
static uint32_t g_phase_ms;
static uint8_t g_last_remaining;

/**
************************************************************************
* @brief      绘制陀螺仪校准页面
* @param      void
* @retval     void
* @details    页面只在进入校准阶段时绘制一次，周期采样期间不重复刷新
************************************************************************
**/
static void draw_calibration_page(void)
{
    if (!g_oled_ok) return;
    OLED_Clear();
    OLED_Puts(0U, 0U, "GYRO CAL");
    OLED_Puts(2U, 0U, "CAL 5 SEC");
    OLED_Puts(3U, 0U, "KEEP CAR STILL");
}

/**
************************************************************************
* @brief      进入 IMU 健康流程的结果显示阶段
* @param      calibrated：本次陀螺仪校准是否成功
* @retval     void
* @details    保持结果页面 1 秒，随后由应用层决定进入菜单或继续故障提示
************************************************************************
**/
static void enter_result_hold(bool calibrated)
{
    g_result = calibrated;
    g_phase_ms = 0U;
    g_state = IMU_HEALTH_RESULT_HOLD;
    if (!g_oled_ok) return;
    OLED_Clear();
    if (!g_imu_ok) {
        OLED_Puts(1U, 0U, "IMU FAIL");
    } else {
        OLED_Puts(1U, 0U, calibrated ? "GYRO CAL OK" :
                                           "GYRO CAL FAIL");
    }
    OLED_Puts(3U, 0U, "MENU ENABLED");
}

/**
************************************************************************
* @brief      启动底层非阻塞陀螺仪校准
* @param      void
* @retval     true 表示底层任务成功启动，false 表示启动失败
* @details    统一绘制校准页面并请求 1000 个静止样本
************************************************************************
**/
static bool begin_calibration(void)
{
    draw_calibration_page();
    g_phase_ms = 0U;
    if (!ICM42688_CalibrationStart(IMU_HEALTH_CAL_SAMPLES)) {
        enter_result_hold(false);
        return false;
    }
    g_state = IMU_HEALTH_CALIBRATING;
    return true;
}

/**
************************************************************************
* @brief      启动上电 IMU 预热与首次零偏校准流程
* @param      imu_ok：ICM42688P 初始化结果
* @param      oled_ok：OLED 初始化结果
* @retval     void
* @details    先等待 1 秒电源稳定，再预热 15 秒；失败后仍会正常结束流程
************************************************************************
**/
void ImuHealth_StartBoot(bool imu_ok, bool oled_ok)
{
    g_imu_ok = imu_ok;
    g_oled_ok = oled_ok;
    g_result = false;
    g_phase_ms = 0U;
    g_last_remaining = 0xFFU;
    g_state = IMU_HEALTH_POWER_STABLE;
    if (g_oled_ok) {
        OLED_Clear();
        OLED_Puts(0U, 0U, "CAR26 BOOT");
        OLED_Puts(2U, 0U, "POWER STABLE");
    }
}

/**
************************************************************************
* @brief      启动一次用户请求的陀螺仪静止校准
* @param      oled_ok：OLED 是否可用于显示校准进度
* @retval     true 表示校准任务已启动，false 表示已有任务或 IMU 不可用
* @details    手动校准不重复预热，直接进入 5 ms 周期采样阶段
************************************************************************
**/
bool ImuHealth_StartCalibration(bool oled_ok)
{
    if (g_state != IMU_HEALTH_IDLE &&
        g_state != IMU_HEALTH_COMPLETE) {
        return false;
    }
    g_imu_ok = ICM42688_IsPresent();
    g_oled_ok = oled_ok;
    g_result = false;
    if (!g_imu_ok) {
        enter_result_hold(false);
        return false;
    }
    return begin_calibration();
}

/**
************************************************************************
* @brief      执行 IMU 健康流程的 1 ms 非阻塞服务
* @param      void
* @retval     void
* @details    每次只推进一个状态和至多一个 SPI 样本，不调用毫秒延时
************************************************************************
**/
void ImuHealth_Service1ms(void)
{
    Icm42688CalibrationStatus calibration_status;

    if (g_state == IMU_HEALTH_IDLE ||
        g_state == IMU_HEALTH_COMPLETE) {
        return;
    }
    g_phase_ms++;
    if (g_state == IMU_HEALTH_POWER_STABLE) {
        if (g_phase_ms < IMU_HEALTH_POWER_STABLE_MS) return;
        g_phase_ms = 0U;
        g_last_remaining = 15U;
        g_state = IMU_HEALTH_WARMUP;
        if (g_oled_ok) {
            OLED_Clear();
            OLED_Puts(0U, 0U, "IMU WARMUP");
            OLED_PrintInt(2U, 0U, "WAIT:", g_last_remaining);
            OLED_Puts(3U, 0U, "KEEP CAR STILL");
            OLED_Puts(4U, 0U, g_imu_ok ? "IMU 47 OK" :
                                                "IMU FAIL");
        }
        return;
    }
    if (g_state == IMU_HEALTH_WARMUP) {
        uint8_t remaining;
        if (g_phase_ms >= IMU_HEALTH_WARMUP_MS) {
            if (g_imu_ok) {
                (void)begin_calibration();
            } else {
                enter_result_hold(false);
            }
            return;
        }
        remaining = (uint8_t)(15U - (g_phase_ms / 1000U));
        if (remaining != g_last_remaining) {
            g_last_remaining = remaining;
            if (g_oled_ok) {
                OLED_ClearPage(2U);
                OLED_PrintInt(2U, 0U, "WAIT:", remaining);
            }
        }
        return;
    }
    if (g_state == IMU_HEALTH_CALIBRATING) {
        if ((g_phase_ms % IMU_HEALTH_CAL_INTERVAL_MS) != 0U) return;
        ICM42688_CalibrationService();
        calibration_status = ICM42688_CalibrationGetStatus();
        if (calibration_status == ICM42688_CAL_SUCCESS) {
            enter_result_hold(true);
        } else if (calibration_status == ICM42688_CAL_FAILED) {
            enter_result_hold(false);
        }
        return;
    }
    if (g_state == IMU_HEALTH_RESULT_HOLD &&
        g_phase_ms >= IMU_HEALTH_RESULT_HOLD_MS) {
        g_state = IMU_HEALTH_COMPLETE;
    }
}

/**
************************************************************************
* @brief      查询当前 IMU 健康流程是否完成
* @param      void
* @retval     true 表示本次流程已结束，false 表示仍在运行
* @details    完成状态保持不变，直到下一次启动预热或校准
************************************************************************
**/
bool ImuHealth_IsComplete(void)
{
    return g_state == IMU_HEALTH_COMPLETE;
}

/**
************************************************************************
* @brief      读取最近一次 IMU 健康流程的校准结果
* @param      void
* @retval     true 表示校准成功，false 表示设备或校准失败
* @details    本函数只返回已保存结果，不会启动或推进校准
************************************************************************
**/
bool ImuHealth_Result(void)
{
    return g_result;
}
