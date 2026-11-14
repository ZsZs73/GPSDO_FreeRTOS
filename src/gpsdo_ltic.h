#pragma once

#include "gpsdo_config.h"

/* LTIC detector front-end helpers shared by the phase-control algorithms.
 *
 * This module owns detector-specific interpretation only: voltage validity and
 * conversion to phase using the board calibration. Receiver qErr/TIM-TP
 * correction deliberately does not belong here; see gpsdo_timing.*.
 */
#ifdef GPSDO_LTIC

double ltic_phase_raw_ns(bool *valid, float *sample_voltage);


/* Phase band used by the surviving LTIC-based control loops.
 * Derived from LC's measured detector range: range/4, clamped 20..200 ns. */
float ltic_acquisition_threshold_ns(void);

#endif
