#pragma once

/* Receiver-independent PPS timing policy. Negative offset means an earlier
 * physical GPSPPS edge. Keep this calculation independent of LTIC/qErr math. */
#include <stdint.h>
#include <math.h>
#include <string.h>

constexpr int32_t PPT_MANUAL_LIMIT_NS = 5000;
constexpr uint32_t PPT_SETTLE_PULSES = 5u;

struct PpsOffsetPlan {
    int32_t automatic_ns;
    int32_t manual_ns;
    int32_t total_ns;
    int32_t receiver_ns; // M8 userConfigDelay: positive advances GPSPPS
};

/* Only the two hardware-tested M8 protocol profiles have a verified
 * physical sign. An ACK alone is not sufficient. */
inline bool ppt_m8_sign_verified(const char *hardware, const char *protocol) {
    return strcmp(hardware, "00080000") == 0 &&
           (strcmp(protocol, "15.00") == 0 || strcmp(protocol, "22.00") == 0);
}

/* Report the effective AUTO state, not just the saved preference. */
inline const char *ppt_auto_status(bool automatic, bool receiver_supported,
                                   bool sign_verified, bool phase_control,
                                   bool delay_valid) {
    if (!receiver_supported)
        return sign_verified ? "disabled (receiver timing unavailable)"
                             : "disabled (incompatible receiver)";
    if (!automatic) return "disabled";
    if (!phase_control) return "unavailable (no phase discipline)";
    if (!delay_valid) return "enabled (no UTCPPS measurement)";
    return "enabled";
}

/* A repeated setting is a retry only if readback is missing or differs. */
inline bool ppt_update_needed(bool supported, int32_t target, int32_t attempted,
                              bool retry, bool have_readback, int32_t readback) {
    return supported && (target != attempted ||
                         (retry && (!have_readback || readback != target)));
}

inline bool ppt_manual_valid(int32_t ns) {
    return ns >= -PPT_MANUAL_LIMIT_NS && ns <= PPT_MANUAL_LIMIT_NS;
}

inline bool ppt_delay_valid(bool valid, float delay_ns) {
    // Same physical capture window as the LC calibration record.
    return valid && isfinite(delay_ns) && fabsf(delay_ns) <= 100000.0f;
}

inline PpsOffsetPlan ppt_plan(bool automatic, bool phase_control, bool delay_valid,
                              float delay_ns, int32_t manual_ns) {
    PpsOffsetPlan p = {};
    if (automatic && phase_control && ppt_delay_valid(delay_valid, delay_ns))
        p.automatic_ns = -(int32_t)lroundf(delay_ns);
    p.manual_ns = ppt_manual_valid(manual_ns) ? manual_ns : 0;
    p.total_ns = p.automatic_ns + p.manual_ns;
    p.receiver_ns = -p.total_ns;
    return p;
}

/* Check eligibility separately from calibration validity: the startup check
 * must be marked complete even if the existing UTCPPS delay is valid. */
inline bool ppt_auto_lc_eligible(bool automatic, bool phase_control,
                                 bool receiver_supported, bool capture_enabled) {
    return automatic && phase_control && receiver_supported && capture_enabled;
}

/* Observe fresh, consecutive usable PPS intervals AFTER the receiver's
 * configuration transaction has completed. Readback can precede the physical
 * change by several pulses. This is a conservative settling guard, not a
 * physical verification of absolute UTC or of an arbitrarily delayed receiver.
 * Start on the first new edge, not the most recent edge before the write. */
struct PptSettleGuard {
    uint32_t last_ms;
    uint32_t pulses;
    void start(uint32_t now_pps) { last_ms = now_pps; pulses = 0; }
    bool observe(uint32_t now_ms, uint32_t pps_ms, bool fix_ok) {
        if (!fix_ok || pps_ms == 0u || (uint32_t)(now_ms - pps_ms) >= 1500u) {
            start(pps_ms);
            return false;
        }
        if (pps_ms != last_ms) {
            const uint32_t gap = pps_ms - last_ms;
            if (last_ms && gap >= 500u && gap < 1500u) ++pulses;
            else pulses = 0;
            last_ms = pps_ms;
        }
        return pulses >= PPT_SETTLE_PULSES;
    }
};
