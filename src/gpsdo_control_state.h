#pragma once

#include <stdint.h>

/* User-facing control state.
 *
 * This is intentionally independent of Algorithm 11/12/13 internal states.
 * It answers only who currently owns the control path: warmup, calibration,
 * holdover, or the selected control algorithm.
 *
 * ACQ/FLCK/PLCK will build on this layer rather than exposing algorithm-private
 * state names to the operator.
 */
typedef enum {
    GPSDO_CONTROL_WARMUP = 0,
    GPSDO_CONTROL_CALIBRATION,
    GPSDO_CONTROL_WAIT_GPS,
    GPSDO_CONTROL_WAIT_PPS,
    GPSDO_CONTROL_WAIT_FREQ,
    GPSDO_CONTROL_HOLDOVER,
    GPSDO_CONTROL_DISCIPLINE
} gpsdo_control_stage_t;


/* Oscillator/reference quality while GPSDO_CONTROL_DISCIPLINE is active.
 * This is deliberately algorithm-independent: it is derived from shared
 * frequency and phase measurements, never from an algorithm's private state. */
typedef enum {
    GPSDO_LOCK_ACQ = 0,
    GPSDO_LOCK_FLCK,
    GPSDO_LOCK_PLCK
} gpsdo_lock_state_t;
gpsdo_control_stage_t gpsdo_control_stage(void);
/* Update once per display-task cycle, even outside active discipline.
 * Inputs are the control/frequency snapshot and the accepted, corrected phase. */
gpsdo_lock_state_t gpsdo_control_lock_update(gpsdo_control_stage_t stage,
                                             uint8_t active_algo,
                                             bool full100, double avg100,
                                             bool phase_valid, double phase_ns);
bool gpsdo_control_algorithm_active(void);
