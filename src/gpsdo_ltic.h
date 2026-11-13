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

#endif
