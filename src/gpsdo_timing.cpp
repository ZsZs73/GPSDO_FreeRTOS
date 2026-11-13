#include "gpsdo_timing.h"

#include "gpsdo_state.h"
#include "gpsdo_ltic.h"
#include "gpsdo_ubx_timtp.h"

#ifdef GPSDO_LTIC

/* Voltage captured together with the phase returned by the most recent call.
 * Algorithm 13 uses it for the low-side ramp tail without re-reading a value
 * another task may already have updated.
 */
static float s_last_ltic_voltage = 0.0f;

double timing_phase_error_ns(bool *valid, uint32_t ppscount)
{
    double phase = ltic_phase_raw_ns(valid, &s_last_ltic_voltage);

    /* Sawtooth correction: the receiver's 1PPS lands on an internal clock
     * edge, off true GPS time by the UBX-TIM-TP qErr. The pairing layer returns
     * zero when SAW is disabled, qErr is stale, or no correction belongs to
     * this exact pulse, so callers never subtract an unrelated sample.
     */
    phase -= (double)ubx_timtp_correction_for_pps(ppscount);
    return phase;
}

float timing_last_ltic_voltage(void)
{
    return s_last_ltic_voltage;
}

void timing_arm_picdiv(void)
{
    xEventGroupSetBits(xSysEvents, EVT_ARM_PICDIV);
}

#endif
