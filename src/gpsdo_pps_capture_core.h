#pragma once
#include <stdint.h>
#include "gpsdo_pps_capture.h"

/* The fine timestamp is always the 16-bit TIM3 capture. CPU cycles provide
 * only a coarse estimate of the capture epoch; milliseconds reject stale
 * candidates even when the 32-bit cycle counter has wrapped. */
struct PpsCaptureStamp {
    uint16_t ticks;
    uint32_t cycles;
    uint32_t ms;
};

inline bool pps_capture_close(uint32_t a, uint32_t b, uint32_t tolerance) {
    return a - b <= tolerance || b - a <= tolerance;
}

/* Recover the approximate CPU cycle at the edge, allowing a timer wrap
 * between capture and service. This assumes service within one timer period;
 * reject the upper half of the period as a conservative latency guard. */
inline bool pps_capture_stamp(uint16_t captured, uint16_t counter,
                              uint32_t cycles, uint32_t ms, uint32_t ratio,
                              uint32_t max_latency, PpsCaptureStamp &out) {
    const uint16_t age = (uint16_t)(counter - captured);
    if (age > max_latency) return false;
    out = {captured, cycles - (uint32_t)age * ratio, ms};
    return true;
}

/* For cross-timer matching, reconstruct the GPS edge epoch from TIM2's
 * full-width captured count and its current count. No fine timing depends
 * on the CPU clock or the nominal reference frequency. Only accept recent
 * captures; uint32_t subtraction handles wrap of both counters. */
struct PpsCaptureEpoch {
    uint32_t cycles, ms;
};

inline bool pps_capture_tim2_epoch(uint32_t captured, uint32_t counter,
                                   uint32_t cycles, uint32_t ms,
                                   uint32_t reference_hz, uint32_t cpu_hz,
                                   PpsCaptureEpoch &out) {
    const uint32_t age = counter - captured;
    if (!reference_hz || !cpu_hz || age > reference_hz / 100u) return false;
    out = {cycles - (uint32_t)((uint64_t)age * cpu_hz / reference_hz), ms};
    return true;
}

inline bool pps_capture_same_epoch(const PpsCaptureStamp &gps,
                                    const PpsCaptureEpoch &epoch,
                                    uint32_t cpu_hz) {
    // 10 ms TIM2 age limit, plus tick-boundary allowance. The coarse 10 us
    // tolerance covers sampling skew and nominal OCXO frequency error,
    // not the measured PPS delay. A full TIM3 wrap cannot pass this test.
    return cpu_hz && pps_capture_close(gps.ms, epoch.ms, 12u) &&
           pps_capture_close(gps.cycles, epoch.cycles, cpu_hz / 100000u);
}

constexpr uint32_t PPS_CAPTURE_PENDING_MS = 2u;

struct PpsCapturePairer {
    PpsCaptureStamp first = {};
    uint32_t rejected = 0;
    uint8_t channel = 0;

    void invalidate() {
        if (channel) ++rejected;
        channel = 0;
    }

    void expire(uint32_t now_ms) {
        if (channel && now_ms - first.ms > PPS_CAPTURE_PENDING_MS) invalidate();
    }

    bool edge(uint8_t ch, const PpsCaptureStamp &stamp, uint32_t window,
              uint32_t ratio, uint32_t tolerance, int32_t &delta) {
        expire(stamp.ms);
        if (channel && channel != ch) {
            // Callback order can differ from actual edge order. Hardware
            // subtraction gives the signed delay across a 16-bit wrap.
            const PpsCaptureStamp &gps = ch == 1 ? stamp : first;
            const PpsCaptureStamp &utc = ch == 2 ? stamp : first;
            const uint16_t forward = (uint16_t)(utc.ticks - gps.ticks);
            const uint16_t reverse = (uint16_t)(gps.ticks - utc.ticks);
            if (forward <= window || reverse <= window) {
                const int32_t fine = forward <= window ? (int32_t)forward : -(int32_t)reverse;
                // Reject an apparently small modulo delay if the coarse
                // timestamps disagree (e.g. edges a full wrap apart).
                const uint32_t expected = (uint32_t)fine * ratio;
                if (pps_capture_close(utc.cycles - gps.cycles, expected, tolerance)) {
                    delta = fine;
                    channel = 0;
                    return true;
                }
            }
        }
        invalidate();
        first = stamp;
        channel = ch;
        return false;
    }
};

/* Each output has its own pending GPSPPS edge, counters and freshness.
 * Disabling UTCPPS cannot consume the GPSPPS edge needed for PICPPS. */
struct PpsCaptureTrack {
    PpsCapturePairer pair;
    PpsCaptureStamp last_gpspps = {};
    uint32_t edges = 0, pairs = 0, last_ms = 0;
    int32_t delay = 0;
    bool have_pair = false;

    void invalidate() {
        pair.invalidate();
        have_pair = false;
    }

    void expire(uint32_t now_ms, uint32_t fresh_ms) {
        pair.expire(now_ms);
        if (have_pair && now_ms - last_ms > fresh_ms) have_pair = false;
    }

    void edge(uint8_t ch, const PpsCaptureStamp &stamp, uint32_t window,
              uint32_t ratio, uint32_t tolerance) {
        // pair.first is the GPSPPS candidate if the output callback arrives
        // second. Preserve the actual GPSPPS stamp, not the last callback time.
        const PpsCaptureStamp gpspps = ch == 1 ? stamp : pair.first;
        if (pair.edge(ch, stamp, window, ratio, tolerance, delay)) {
            last_gpspps = gpspps;
            ++pairs;
            last_ms = stamp.ms;
            have_pair = true;
        }
    }

    bool match(const PpsCaptureEpoch &epoch, uint32_t cpu_hz,
               int32_t &ticks) const {
        if (!have_pair || !pps_capture_same_epoch(last_gpspps, epoch, cpu_hz))
            return false;
        ticks = delay;
        return true;
    }

    PpsCapturePathStatus status(uint32_t now_ms, uint32_t fresh_ms) const {
        const uint32_t age = now_ms - last_ms;
        return {edges, pairs, pair.rejected, age, delay,
                have_pair && age <= fresh_ms};
    }
};

struct PpsCaptureTracks {
    PpsCaptureTrack utcpps, picpps;

    void edge(uint8_t ch, const PpsCaptureStamp &stamp, uint32_t window,
              uint32_t ratio, uint32_t tolerance, uint32_t fresh_ms) {
        expire(stamp.ms, fresh_ms);
        if (ch == 1 || ch == 2) utcpps.edge(ch, stamp, window, ratio, tolerance);
        if (ch == 1 || ch == 3) picpps.edge(ch == 1 ? 1 : 2, stamp, window, ratio, tolerance);
    }

    void invalidate() {
        utcpps.invalidate();
        picpps.invalidate();
    }

    void expire(uint32_t now_ms, uint32_t fresh_ms) {
        utcpps.expire(now_ms, fresh_ms);
        picpps.expire(now_ms, fresh_ms);
    }
};
