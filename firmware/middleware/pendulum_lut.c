#include "pendulum_lut.h"

#include <stddef.h>

#define PENDULUM_LUT_PULSES_INCREASING (0U)

static const int32_t g_pipe_pulses[PENDULUM_LUT_COUNT] = {
    -3645, -3765, -3884, -4002, -4120, -4237, -4354, -4471,
    -4587, -4702, -4817, -4932, -5046, -5159, -5272, -5385,
    -5497, -5609, -5720, -5831, -5941, -6051, -6161, -6270,
    -6379, -6488, -6596, -6704, -6811, -6918, -7025, -7132,
    -7238, -7344, -7450, -7556, -7661, -7767, -7872, -7977,
    -8081, -8186, -8291, -8395, -8499, -8604, -8708, -8812,
    -8916, -9021, -9125, -9229, -9334, -9438, -9543, -9648,
    -9753, -9858, -9964, -10069, -10175, -10282, -10388, -10495,
    -10603, -10711, -10819, -10928, -11038, -11148, -11259, -11370,
    -11483, -11596, -11710, -11825, -11941, -12058, -12177, -12297,
    -12418, -12541, -12665, -12791, -12919, -13050, -13183, -13318,
    -13456, -13598, -13743, -13892, -14045, -14204, -14369, -14541,
    -14722, -14913, -15117, -15339, -15584
};

/**
************************************************************************
* @brief      divide_round_nearest(int32_t numerator, int32_t denominator)
* @param      numerator: signed dividend; denominator: positive divisor
* @retval     signed quotient rounded to the nearest integer
* @details    Provides deterministic interpolation rounding without floating-point math.
************************************************************************
**/
static int32_t divide_round_nearest(
    int32_t numerator, int32_t denominator)
{
    if (numerator >= 0) {
        return (numerator + denominator / 2) / denominator;
    }
    return (numerator - denominator / 2) / denominator;
}

/**
************************************************************************
* @brief      PendulumLut_PipeCdegToPulses(int16_t pipe_cdeg, int32_t *pulses)
* @param      pipe_cdeg: requested pipe angle in 0.01 degree; pulses: output X42S pulse position
* @retval     true when the angle is inside the generated table, otherwise false
* @details    Converts a pipe angle to motor pulses with integer linear interpolation.
************************************************************************
**/
bool PendulumLut_PipeCdegToPulses(
    int16_t pipe_cdeg, int32_t *pulses)
{
    int32_t offset;
    int32_t remainder;
    int32_t delta;
    uint32_t index;

    if (pulses == NULL ||
        pipe_cdeg < PENDULUM_LUT_MIN_CDEG ||
        pipe_cdeg > PENDULUM_LUT_MAX_CDEG) {
        return false;
    }
    if (pipe_cdeg == PENDULUM_LUT_MAX_CDEG) {
        *pulses = g_pipe_pulses[PENDULUM_LUT_COUNT - 1U];
        return true;
    }

    offset = (int32_t)pipe_cdeg - PENDULUM_LUT_MIN_CDEG;
    index = (uint32_t)(offset / PENDULUM_LUT_STEP_CDEG);
    remainder = offset % PENDULUM_LUT_STEP_CDEG;
    delta = g_pipe_pulses[index + 1U] - g_pipe_pulses[index];
    *pulses = g_pipe_pulses[index] + divide_round_nearest(
        delta * remainder, PENDULUM_LUT_STEP_CDEG);
    return true;
}

/**
************************************************************************
* @brief      PendulumLut_PulsesToPipeCdeg(int32_t pulses, int16_t *pipe_cdeg)
* @param      pulses: software X42S pulse position; pipe_cdeg: output pipe angle in 0.01 degree
* @retval     true when the pulse position is inside the generated table, otherwise false
* @details    Converts motor pulses to an estimated pipe angle without floating-point math.
************************************************************************
**/
bool PendulumLut_PulsesToPipeCdeg(
    int32_t pulses, int16_t *pipe_cdeg)
{
    uint32_t index;

    if (pipe_cdeg == NULL) {
        return false;
    }
#if PENDULUM_LUT_PULSES_INCREASING
    if (pulses < g_pipe_pulses[0] ||
        pulses > g_pipe_pulses[PENDULUM_LUT_COUNT - 1U]) {
        return false;
    }
#else
    if (pulses > g_pipe_pulses[0] ||
        pulses < g_pipe_pulses[PENDULUM_LUT_COUNT - 1U]) {
        return false;
    }
#endif

    for (index = 0U; index + 1U < PENDULUM_LUT_COUNT; index++) {
        int32_t first = g_pipe_pulses[index];
        int32_t second = g_pipe_pulses[index + 1U];
        int32_t pulse_offset;
        int32_t pulse_span;
        int32_t angle_offset;
#if PENDULUM_LUT_PULSES_INCREASING
        if (pulses < first || pulses > second) continue;
        pulse_offset = pulses - first;
        pulse_span = second - first;
#else
        if (pulses > first || pulses < second) continue;
        pulse_offset = first - pulses;
        pulse_span = first - second;
#endif
        angle_offset = divide_round_nearest(
            pulse_offset * PENDULUM_LUT_STEP_CDEG, pulse_span);
        *pipe_cdeg = (int16_t)(PENDULUM_LUT_MIN_CDEG +
            (int32_t)index * PENDULUM_LUT_STEP_CDEG + angle_offset);
        return true;
    }
    return false;
}
