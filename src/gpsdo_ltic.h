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

/* Atomic LC-only snapshot. Voltage quality and TIM-TP quality are separate:
 * a fresh valid voltage may still lack its matching sawtooth correction.
 * sequence advances on every fresh PPS acquisition, including rejected ones. */
struct ltic_cal_sample_t {
    float voltage, qerr_ns;
    uint32_t sequence;
    bool voltage_ok, qerr_ok, kept;
    /* Expanded LC fit only: current linear fit rejected solely by the bend gate. */
    float bend_voltage, bend_qerr_ns;
    bool bend_ok, bend_qerr_ok;
};
ltic_cal_sample_t ltic_cal_sample();

/* Phase band used by the surviving LTIC-based control loops.
 * Derived from LC's measured detector range: range/4, clamped 20..200 ns. */
float ltic_acquisition_threshold_ns(void);

#endif
