#include "pendulum_kinematics.h"

#include "board_config.h"

#include <math.h>
#include <stddef.h>
#include <stdint.h>

#define PENDULUM_PI_F             (3.14159265358979323846f)
#define PENDULUM_RAD_PER_DEG      (PENDULUM_PI_F / 180.0f)
#define PENDULUM_DEG_PER_RAD      (180.0f / PENDULUM_PI_F)
#define PENDULUM_SOLVER_MIN_DEG   (BOARD_PENDULUM_START_DEG)
#define PENDULUM_SOLVER_MAX_DEG   (BOARD_PENDULUM_MAX_DEG)
#define PENDULUM_BISECTION_STEPS  (20U)

/**
************************************************************************
* @brief      把角度差限制到 -180° 至 +180° 区间
* @param      angle_deg：待处理角度，单位 °
* @retval     与输入等价的最短有符号角度
* @details    用于跨越 atan2 的 ±180° 边界，保证水平位置相对起始位选择连续短路径
************************************************************************
**/
static float wrap_degrees(float angle_deg)
{
    while (angle_deg > 180.0f) {
        angle_deg -= 360.0f;
    }
    while (angle_deg < -180.0f) {
        angle_deg += 360.0f;
    }
    return angle_deg;
}

/**
************************************************************************
* @brief      求指定水管角度下当前装配分支的曲柄绝对角
* @param      pipe_angle_deg：水管角度，单位 °
* @param      crank_angle_deg：输出曲柄相对水平向右轴的 atan2 角度
* @retval     true 表示圆交点存在，false 表示机构不可达或输出指针为空
* @details    先求水管左端和 21 mm 垂直杆末端，再求 39 mm 曲柄圆与 36 mm 摆臂圆的左下分支交点
************************************************************************
**/
static bool crank_angle_for_pipe(float pipe_angle_deg,
                                 float *crank_angle_deg)
{
    float phi;
    float bx;
    float by;
    float distance_squared;
    float distance;
    float along;
    float height_squared;
    float height;
    float base_x;
    float base_y;
    float crank_x;
    float crank_y;

    if (crank_angle_deg == NULL) {
        return false;
    }
    phi = -pipe_angle_deg * PENDULUM_RAD_PER_DEG;
    bx = BOARD_PENDULUM_HINGE_X_MM -
         BOARD_PENDULUM_PIPE_MM * cosf(phi) +
         BOARD_PENDULUM_OFFSET_MM * sinf(phi);
    by = BOARD_PENDULUM_HINGE_Y_MM -
         BOARD_PENDULUM_PIPE_MM * sinf(phi) -
         BOARD_PENDULUM_OFFSET_MM * cosf(phi);
    distance_squared = bx * bx + by * by;
    distance = sqrtf(distance_squared);
    if (distance <= 0.001f ||
        distance > BOARD_PENDULUM_CRANK_MM + BOARD_PENDULUM_LINK_MM ||
        distance < fabsf(BOARD_PENDULUM_CRANK_MM -
                         BOARD_PENDULUM_LINK_MM)) {
        return false;
    }

    along = (BOARD_PENDULUM_CRANK_MM * BOARD_PENDULUM_CRANK_MM -
             BOARD_PENDULUM_LINK_MM * BOARD_PENDULUM_LINK_MM +
             distance_squared) / (2.0f * distance);
    height_squared = BOARD_PENDULUM_CRANK_MM *
                     BOARD_PENDULUM_CRANK_MM - along * along;
    if (height_squared < 0.0f) {
        if (height_squared < -0.001f) {
            return false;
        }
        height_squared = 0.0f;
    }
    height = sqrtf(height_squared);
    base_x = along * bx / distance;
    base_y = along * by / distance;

    /* “+”交点对应已确认的起始位左下方曲柄铰点。 */
    crank_x = base_x + height * (-by / distance);
    crank_y = base_y + height * (bx / distance);
    *crank_angle_deg = atan2f(crank_y, crank_x) *
                       PENDULUM_DEG_PER_RAD;
    return true;
}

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
                                    float *motor_offset_deg)
{
    float start_crank_deg;
    float target_crank_deg;

    if (motor_offset_deg == NULL ||
        !crank_angle_for_pipe(BOARD_PENDULUM_START_DEG,
                              &start_crank_deg) ||
        !crank_angle_for_pipe(pipe_angle_deg, &target_crank_deg)) {
        return false;
    }
    *motor_offset_deg = wrap_degrees(
        target_crank_deg - start_crank_deg);
    return true;
}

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
                                    float *pipe_angle_deg)
{
    float low = PENDULUM_SOLVER_MIN_DEG;
    float high = PENDULUM_SOLVER_MAX_DEG;
    float low_motor;
    float high_motor;
    float middle;
    float middle_motor;
    uint32_t i;

    if (pipe_angle_deg == NULL ||
        !PendulumKinematics_PipeToMotor(low, &low_motor) ||
        !PendulumKinematics_PipeToMotor(high, &high_motor) ||
        motor_offset_deg > low_motor + 0.01f ||
        motor_offset_deg < high_motor - 0.01f) {
        return false;
    }
    for (i = 0U; i < PENDULUM_BISECTION_STEPS; i++) {
        middle = 0.5f * (low + high);
        if (!PendulumKinematics_PipeToMotor(middle, &middle_motor)) {
            return false;
        }
        if (middle_motor > motor_offset_deg) {
            low = middle;
        } else {
            high = middle;
        }
    }
    *pipe_angle_deg = 0.5f * (low + high);
    return true;
}
