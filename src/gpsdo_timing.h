#pragma once

#include <stdint.h>
#include "gpsdo_config.h"

/* Common timing/phase services used by the phase-control algorithms.
 *
 * LTIC-specific voltage interpretation lives in gpsdo_ltic.*. Receiver
 * sawtooth/qErr decoding and pulse pairing remain in gpsdo_ubx_timtp.*.
 * This layer combines those sources into the corrected phase consumed by
 * the phase-control algorithms and owns common timing requests such as 
 * picDIV re-arm.
 */
#ifdef GPSDO_LTIC

double timing_phase_error_ns(bool *valid, uint32_t ppscount);
float  timing_last_ltic_voltage(void);
void   timing_arm_picdiv(void);

#endif
