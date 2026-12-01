/* Hardware calibration persistence: CT plant K, LTIC and digital PPS timing. */
#include "gpsdo_hw_cal.h"
#include "gpsdo_flash_ring.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define HW_CAL_REC_VER_LEGACY 3u
#define HW_CAL_REC_VER   4u
#define HW_CAL_LEGACY_SIZE 36u
#define PPS_CAL_HAVE_PICPPS 0x01u
#define PPS_CAL_HAVE_UTCPPS 0x02u
#define HW_CAL_HAVE_K    0x01u
#define HW_CAL_HAVE_LTIC 0x02u
#define HW_CAL_HAVE_TIMING 0x04u

typedef struct {
    uint8_t ver, flags;
    uint16_t reserved0;       /* reserved */
    float k_hz_per_lsb;
    float ltic_ns_per_volt;
    float ltic_reference_voltage_v; /* same field/layout as the former zero offset */
    float ltic_range_ns;
    int8_t ltic_polarity;
    uint8_t reserved1[3];
    float ltic_vsat;
    float ltic_tau_ns;
    float ltic_timing_offset_ns;
    /* v4 optional digital calibration. Keep the v3 prefix unchanged.
     * Commit both models in one CRC-protected slot, never as two writes. */
    uint8_t pps_flags;
    uint8_t reserved2[3];
    float pps_reference_voltage_v;
    float picpps_delay_ns;
    float utcpps_delay_ns;
} hw_cal_record_t;
static_assert(offsetof(hw_cal_record_t, pps_flags) == HW_CAL_LEGACY_SIZE,
              "v3 calibration prefix changed");
static_assert(sizeof(hw_cal_record_t) == 52u, "hardware calibration record layout changed");
static_assert(sizeof(hw_cal_record_t) <= FR_PAYLOAD, "hardware calibration exceeds ring payload");

LticCal_t g_ltic_cal = {};

static double s_k = 0.0;
static bool s_have_k = false;
static bool s_have_ltic = false;
static PpsTimingCal_t s_pps_cal = {};

static bool k_ok(double k) {
    return isfinite(k) && k >= HW_CAL_K_MIN_HZ_PER_LSB && k <= HW_CAL_K_MAX_HZ_PER_LSB;
}
static bool ltic_data_ok(float nsv, float reference_v, float range) {
    return isfinite(nsv) && nsv > 0.0f && nsv <= 1.0e6f &&
           isfinite(reference_v) && reference_v >= 0.0f && reference_v <= 3.3f &&
           isfinite(range) && range > 0.0f && range <= 1.0e9f;
}

static bool ltic_store_ok(float nsv, float reference_v, float range, int8_t pol) {
    return ltic_data_ok(nsv, reference_v, range) &&
           (pol == -1 || pol == 0 || pol == 1);
}

static bool ltic_ok(float nsv, float reference_v, float range, int8_t pol) {
    return ltic_data_ok(nsv, reference_v, range) &&
           (pol == -1 || pol == 1);
}

void hw_cal_clear(void) {
    s_k = 0.0;
    s_have_k = false;
    s_have_ltic = false;
    memset(&g_ltic_cal, 0, sizeof(g_ltic_cal));
    hw_cal_pps_clear();
}
bool hw_cal_k_valid(void) { return s_have_k && k_ok(s_k); }
bool hw_cal_set_k(double k) { if (!k_ok(k)) return false; s_k = k; s_have_k = true; return true; }
double hw_cal_k_hz_per_lsb(void) { return hw_cal_k_valid() ? s_k : 0.0; }
double hw_cal_lsb_per_hz(void) { return hw_cal_k_valid() ? 1.0 / s_k : 0.0; }


bool hw_cal_ltic_valid(void) {
    return s_have_ltic && ltic_ok(g_ltic_cal.ns_per_volt, g_ltic_cal.reference_voltage_v,
                                  g_ltic_cal.range_ns, g_ltic_cal.polarity);
}
/* The same signed pair window used by the digital capture/LC fit.
 * Zero and negative delays are valid; availability is an explicit flag. */
static bool pps_delay_ok(float delay) {
    return isfinite(delay) && fabsf(delay) <= 100000.0f;
}

static PpsTimingCal_t pps_checked(const PpsTimingCal_t &cal, float lrv,
                                 bool ltic_valid) {
    PpsTimingCal_t result = {};
    if (!ltic_valid || cal.reference_voltage_v != lrv) return result;
    if (cal.picpps_valid && pps_delay_ok(cal.picpps_delay_ns)) {
        result.picpps_valid = true;
        result.picpps_delay_ns = cal.picpps_delay_ns;
    }
    if (cal.utcpps_valid && pps_delay_ok(cal.utcpps_delay_ns)) {
        result.utcpps_valid = true;
        result.utcpps_delay_ns = cal.utcpps_delay_ns;
    }
    if (result.picpps_valid || result.utcpps_valid) {
        result.reference_voltage_v = lrv;
        result.saved = cal.saved;
    }
    return result;
}

PpsTimingCal_t hw_cal_pps_timing(void) {
    return pps_checked(s_pps_cal, g_ltic_cal.reference_voltage_v, hw_cal_ltic_valid());
}
static void set_pps_timing(const PpsTimingCal_t &cal, bool saved) {
    s_pps_cal = pps_checked(cal, g_ltic_cal.reference_voltage_v, hw_cal_ltic_valid());
    s_pps_cal.saved = saved && (s_pps_cal.picpps_valid || s_pps_cal.utcpps_valid);
}
void hw_cal_pps_clear(void) { s_pps_cal = {}; }

static void clear_timing(LticCal_t &cal) {
    cal.vsat = cal.tau_ns = cal.timing_offset_ns = 0.0f;
}

/* The RC model is useful only at a physical anchor within the ramp.
 * Require agreement with the calibrated local slope, using the existing
 * LC 15% model-consistency warning threshold. A failed timing check does
 * not invalidate the ordinary detector calibration. */
static bool timing_geometry_ok(const LticCal_t &cal) {
    if (!ltic_ok(cal.ns_per_volt, cal.reference_voltage_v, cal.range_ns, cal.polarity) ||
        !isfinite(cal.vsat) || cal.vsat > 3.3f ||
        cal.reference_voltage_v <= 0.0f || cal.reference_voltage_v >= cal.vsat ||
        !isfinite(cal.tau_ns) || cal.tau_ns <= 0.0f) return false;
    const double local_tau = (double)cal.ns_per_volt * ((double)cal.vsat - cal.reference_voltage_v);
    return fabs(local_tau / cal.tau_ns - 1.0) <= 0.15;
}

static double timing_offset(const LticCal_t &cal) {
    return -(double)cal.tau_ns * log(1.0 - (double)cal.reference_voltage_v / cal.vsat);
}

static bool timing_ok(const LticCal_t &cal) {
    if (!timing_geometry_ok(cal) || !isfinite(cal.timing_offset_ns) ||
        cal.timing_offset_ns <= 0.0f || (double)cal.timing_offset_ns > INT32_MAX)
        return false;
    const double expected = timing_offset(cal);
    return isfinite(expected) && expected > 0.0 && expected <= INT32_MAX &&
           fabs((double)cal.timing_offset_ns - expected) <= fmax(0.01, expected * 1e-5);
}

bool hw_cal_ltic_set_model(LticCal_t &cal, double vsat, double tau_ns) {
    clear_timing(cal);
    /* Bound before narrowing to the stored float representation. */
    if (!isfinite(vsat) || vsat <= 0.0 || vsat > 3.3 ||
        !isfinite(tau_ns) || tau_ns <= 0.0 || tau_ns > INT32_MAX) return false;
    cal.vsat = (float)vsat;
    cal.tau_ns = (float)tau_ns;
    if (timing_geometry_ok(cal)) {
        const double offset = timing_offset(cal);
        if (isfinite(offset) && offset > 0.0 && offset <= INT32_MAX) {
            cal.timing_offset_ns = (float)offset;
            if (timing_ok(cal)) return true;
        }
    }
    clear_timing(cal);
    return false;
}

bool hw_cal_ltic_timing_valid(void) {
    return s_have_ltic && timing_ok(g_ltic_cal);
}
void hw_cal_ltic_clear_timing(void) { clear_timing(g_ltic_cal); }

bool hw_cal_set_ltic(const LticCal_t &cal) {
    if (!ltic_store_ok(cal.ns_per_volt, cal.reference_voltage_v, cal.range_ns, cal.polarity)) return false;
    // A changed LTIC model must not retain an earlier digital result.
    // Restoring an identical model after an unsuccessful LC preserves it.
    if (!hw_cal_ltic_valid() || cal.reference_voltage_v != g_ltic_cal.reference_voltage_v ||
        cal.ns_per_volt != g_ltic_cal.ns_per_volt || cal.range_ns != g_ltic_cal.range_ns ||
        cal.polarity != g_ltic_cal.polarity)
        hw_cal_pps_clear();
    g_ltic_cal = cal;
    if (!timing_ok(g_ltic_cal)) clear_timing(g_ltic_cal);
    s_have_ltic = true;
    return true;
}

bool hw_cal_set_lc(const LticCal_t &ltic, const PpsTimingCal_t &pps) {
    if (!ltic_ok(ltic.ns_per_volt, ltic.reference_voltage_v, ltic.range_ns, ltic.polarity) ||
        !hw_cal_set_ltic(ltic)) return false;
    // Replace both paths, including unavailable results at an unchanged LRV.
    set_pps_timing(pps, false);
    return true;
}

bool hw_cal_save(void) {
    hw_cal_record_t r; memset(&r, 0, sizeof(r));
    r.ver = HW_CAL_REC_VER;
    if (hw_cal_k_valid()) { r.flags |= HW_CAL_HAVE_K; r.k_hz_per_lsb = (float)s_k; }
    const LticCal_t cal = g_ltic_cal;
    if (s_have_ltic && ltic_store_ok(cal.ns_per_volt, cal.reference_voltage_v, cal.range_ns, cal.polarity)) {
        r.flags |= HW_CAL_HAVE_LTIC;
        r.ltic_ns_per_volt = cal.ns_per_volt; r.ltic_reference_voltage_v = cal.reference_voltage_v;
        r.ltic_range_ns = cal.range_ns; r.ltic_polarity = cal.polarity;
        if (timing_ok(cal)) {
            r.flags |= HW_CAL_HAVE_TIMING;
            r.ltic_vsat = cal.vsat;
            r.ltic_tau_ns = cal.tau_ns;
            r.ltic_timing_offset_ns = cal.timing_offset_ns;
        }
    }
    if (!r.flags) return false;
    const PpsTimingCal_t pps = pps_checked(s_pps_cal, cal.reference_voltage_v,
        (r.flags & HW_CAL_HAVE_LTIC) && ltic_ok(cal.ns_per_volt,
            cal.reference_voltage_v, cal.range_ns, cal.polarity));
    if (pps.picpps_valid) {
        r.pps_flags |= PPS_CAL_HAVE_PICPPS;
        r.picpps_delay_ns = pps.picpps_delay_ns;
    }
    if (pps.utcpps_valid) {
        r.pps_flags |= PPS_CAL_HAVE_UTCPPS;
        r.utcpps_delay_ns = pps.utcpps_delay_ns;
    }
    if (r.pps_flags) r.pps_reference_voltage_v = pps.reference_voltage_v;
    const bool saved = flash_ring_write(REC_HW_CAL, (const uint8_t*)&r, (uint16_t)sizeof(r));
    if (saved && r.pps_flags &&
        s_pps_cal.reference_voltage_v == pps.reference_voltage_v &&
        s_pps_cal.picpps_valid == pps.picpps_valid &&
        s_pps_cal.utcpps_valid == pps.utcpps_valid &&
        s_pps_cal.picpps_delay_ns == pps.picpps_delay_ns &&
        s_pps_cal.utcpps_delay_ns == pps.utcpps_delay_ns)
        s_pps_cal.saved = true;
    return saved;
}

hw_cal_status_t hw_cal_load_status(uint8_t *stored_version) {
    if (stored_version) *stored_version = 0u;
    hw_cal_clear();
    hw_cal_record_t r; memset(&r, 0, sizeof(r)); uint16_t n = 0u;
    flash_ring_read_status_t rs = flash_ring_read_newest_ex(
        REC_HW_CAL, (uint8_t*)&r, (uint16_t)sizeof(r), &n);
    if (rs == FLASH_RING_READ_MISSING) return HW_CAL_MISSING;
    if (rs == FLASH_RING_READ_CHECKSUM) return HW_CAL_CHECKSUM;
    if (rs == FLASH_RING_READ_NOT_READY) return HW_CAL_STORAGE;
    if (rs == FLASH_RING_READ_LENGTH) return HW_CAL_SIZE;
    const bool recovered = (rs == FLASH_RING_READ_RECOVERED);
    if (rs != FLASH_RING_READ_OK && !recovered) return HW_CAL_STORAGE;
    if (n != HW_CAL_LEGACY_SIZE && n != sizeof(r)) return HW_CAL_SIZE;
    if (stored_version) *stored_version = r.ver;
    if (r.ver != HW_CAL_REC_VER && r.ver != HW_CAL_REC_VER_LEGACY) return HW_CAL_VERSION;
    if ((r.ver == HW_CAL_REC_VER_LEGACY && n != HW_CAL_LEGACY_SIZE) ||
        (r.ver == HW_CAL_REC_VER && n != sizeof(r))) return HW_CAL_SIZE;
    const uint8_t known_flags = HW_CAL_HAVE_K | HW_CAL_HAVE_LTIC | HW_CAL_HAVE_TIMING;
    if ((r.flags & ~known_flags) || !(r.flags & (HW_CAL_HAVE_K | HW_CAL_HAVE_LTIC)) ||
        ((r.flags & HW_CAL_HAVE_TIMING) && !(r.flags & HW_CAL_HAVE_LTIC)))
        return HW_CAL_INVALID;
    if ((r.flags & HW_CAL_HAVE_K) && !hw_cal_set_k((double)r.k_hz_per_lsb))
        return HW_CAL_INVALID;
    if (r.flags & HW_CAL_HAVE_LTIC) {
        LticCal_t cal = {};
        cal.ns_per_volt = r.ltic_ns_per_volt;
        cal.reference_voltage_v = r.ltic_reference_voltage_v;
        cal.range_ns = r.ltic_range_ns;
        cal.polarity = r.ltic_polarity;
        if (r.flags & HW_CAL_HAVE_TIMING) {
            cal.vsat = r.ltic_vsat;
            cal.tau_ns = r.ltic_tau_ns;
            cal.timing_offset_ns = r.ltic_timing_offset_ns;
        }
        /* Bad optional timing data must not disable normal discipline. */
        if (!hw_cal_set_ltic(cal)) return HW_CAL_INVALID;
    }
    // A legacy v3 record has no digital calibration. Optional bad digital
    // data in v4 must not prevent restoring valid CT or LTIC calibration.
    if (r.ver == HW_CAL_REC_VER &&
        !(r.pps_flags & ~(PPS_CAL_HAVE_PICPPS | PPS_CAL_HAVE_UTCPPS))) {
        PpsTimingCal_t pps = {};
        pps.reference_voltage_v = r.pps_reference_voltage_v;
        pps.picpps_delay_ns = r.picpps_delay_ns;
        pps.utcpps_delay_ns = r.utcpps_delay_ns;
        pps.picpps_valid = (r.pps_flags & PPS_CAL_HAVE_PICPPS) != 0;
        pps.utcpps_valid = (r.pps_flags & PPS_CAL_HAVE_UTCPPS) != 0;
        set_pps_timing(pps, true);
    }
    return recovered ? HW_CAL_RECOVERED : HW_CAL_OK;
}
