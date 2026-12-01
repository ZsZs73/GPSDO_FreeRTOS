#include "gpsdo_ltic.h"

#include "gpsdo_state.h"
#include "gpsdo_hw_cal.h"

#ifdef GPSDO_LTIC

double ltic_phase_raw_ns(bool *valid, float *sample_voltage)
{
    const float v = g_ltic_voltage;
    if (sample_voltage) *sample_voltage = v;

    bool ok = (v > 0.02f && v < 3.28f);          /* not railed low/high */

    /* SATURATION GUARD for the Kaashoek RC detector.
     *
     * LC stores reference_voltage_v at the exponential operating-point anchor
     * Vsat*(1 - 1/e) ~= 0.63212*Vsat, NOT at the midpoint of a linear
     * voltage span. range_ns/ns_per_volt therefore cannot be used to build
     * symmetric voltage limits around reference_voltage_v.
     *
     * Recover Vsat from the calibrated anchor and use the same physical
     * 15%..85% detector band as the display path. Outside this region the
     * exponential is too compressed / close to the rails for a trustworthy
     * phase measurement.
     */
    if (ok &&
        g_ltic_cal.reference_voltage_v > 0.001f &&
        g_ltic_cal.ns_per_volt > 1.0f) {

        const double vsat = (double)g_ltic_cal.reference_voltage_v / 0.63212;
        const double lo   = 0.15 * vsat;
        const double hi   = 0.85 * vsat;

        if ((double)v < lo || (double)v > hi)
            ok = false;
    }

    if (valid) *valid = ok;

    /* Use the calibrated detector reference whenever available. LC can establish
     * reference/range before a trusted slope exists, so reference_voltage_v remains useful
     * even while ns_per_volt is zero. The coarse fallback matches the narrow
     * low-band detectors seen on real boards.
     */
    const double centre = (g_ltic_cal.reference_voltage_v > 0.001f)
                        ? (double)g_ltic_cal.reference_voltage_v : 0.22;
    const double slope  = (g_ltic_cal.ns_per_volt != 0.0f)
                        ? (double)g_ltic_cal.ns_per_volt : 100.0;

    return ((double)v - centre) * slope;
}

#endif


float ltic_acquisition_threshold_ns(void)
{
    float th = g_ltic_cal.range_ns / 4.0f;
    if (th < 20.0f)  th = 20.0f;
    if (th > 200.0f) th = 200.0f;
    return th;
}
