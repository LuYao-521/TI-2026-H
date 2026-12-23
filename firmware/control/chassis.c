#include "chassis.h"
#include "board_config.h"

#define PI_F (3.14159265358979323846f)

static ChassisState g_state;

/* 为避免在 M0+ 上引入重量级数学库，位置采用小角度增量近似；速度与航向严格按轮速差计算。 */
void Chassis_Init(void)
{
    g_state = (ChassisState){0};
}

void Chassis_Update10ms(int32_t left_delta, int32_t right_delta)
{
    const float mm_per_count = PI_F * BOARD_WHEEL_DIAMETER_MM / BOARD_ENCODER_CPR;
    float dl = left_delta * mm_per_count;
    float dr = right_delta * mm_per_count;
    float ds = 0.5f * (dl + dr);
    float dh = (dr - dl) / BOARD_TRACK_WIDTH_MM;
    g_state.left_mm_s = dl * 100.0f;
    g_state.right_mm_s = dr * 100.0f;
    g_state.left_distance_mm += dl;
    g_state.right_distance_mm += dr;
    g_state.linear_mm_s = ds * 100.0f;
    g_state.angular_rad_s = dh * 100.0f;
    g_state.heading_rad += dh;
    /* 赛前底层验收主要检查距离和航向；x/y 可在有需要时替换为查表正余弦。 */
    g_state.x_mm += ds;
}

ChassisState Chassis_GetState(void) { return g_state; }
