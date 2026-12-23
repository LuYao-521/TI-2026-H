#ifndef PENDULUM_LUT_H
#define PENDULUM_LUT_H

#include <stdbool.h>
#include <stdint.h>

#define PENDULUM_LUT_MIN_CDEG   (-500)
#define PENDULUM_LUT_MAX_CDEG   (500)
#define PENDULUM_LUT_STEP_CDEG  (10)
#define PENDULUM_LUT_COUNT      (101U)

/**
************************************************************************
* @brief      PendulumLut_PipeCdegToPulses(int16_t pipe_cdeg, int32_t *pulses)
* @param      pipe_cdeg: requested pipe angle in 0.01 degree; pulses: output X42S pulse position
* @retval     true when the angle is inside the generated table, otherwise false
* @details    Converts a pipe angle to motor pulses with integer linear interpolation.
************************************************************************
**/
bool PendulumLut_PipeCdegToPulses(int16_t pipe_cdeg, int32_t *pulses);

/**
************************************************************************
* @brief      PendulumLut_PulsesToPipeCdeg(int32_t pulses, int16_t *pipe_cdeg)
* @param      pulses: software X42S pulse position; pipe_cdeg: output pipe angle in 0.01 degree
* @retval     true when the pulse position is inside the generated table, otherwise false
* @details    Converts motor pulses to an estimated pipe angle without floating-point math.
************************************************************************
**/
bool PendulumLut_PulsesToPipeCdeg(int32_t pulses, int16_t *pipe_cdeg);

#endif
