#pragma once

#include "gpsdo_pps_capture.h"
#include <math.h>
#include <stdint.h>

/* Independent LC diagnostic fit. Raw Vphase and raw hardware delay describe
 * the same physical interval; correcting only one would distort that
 * relationship. qErr is not needed to fit the physical delay at LRV.
 * Never feed this fit back into the existing analog LC. */
struct LcDigitalFit {
    unsigned n, below, above;
    double delay_ns, slope_ns_v, rms_ns, peak_ns;
    const char *fault;
    bool valid() const { return fault == nullptr; }
};

template <unsigned Capacity> struct LcDigitalTrace {
    // TIM3's pair window is less than 16384 ticks; reserve INT16_MIN for
    // a missing path. One shared voltage and clock keep the buffer compact.
    struct Point { float voltage; int16_t internal, external; };
    Point points[Capacity];
    unsigned n;
    uint32_t hz, last_sequence;
    bool clock_changed;

    void reset() { n = 0; hz = last_sequence = 0; clock_changed = false; }

    void add(const PpsLticSyncSample &s, uint32_t sequence, float voltage,
             uint32_t now_ms) {
        if (clock_changed || n >= Capacity || !s.voltage_ok ||
            s.sequence != sequence || s.voltage != voltage ||
            now_ms - s.sampled_ms > 1500u || !isfinite(voltage) ||
            voltage <= 0.02f || voltage >= 3.28f || !s.digital.timer_hz)
            return;
        if (n && (uint32_t)(sequence - last_sequence) >= 0x80000000u) return;
        if (n && sequence == last_sequence) return;
        const auto ticks = [](bool ok, int32_t t) -> int16_t {
            return ok && t > -16384 && t < 16384 ? (int16_t)t : INT16_MIN;
        };
        const int16_t in = ticks(s.digital.internal_ok, s.digital.internal_ticks);
        const int16_t out = ticks(s.digital.external_ok, s.digital.external_ticks);
        if (in == INT16_MIN && out == INT16_MIN) return;
        if (hz && hz != s.digital.timer_hz) { clock_changed = true; return; }
        hz = s.digital.timer_hz;
        last_sequence = sequence;
        points[n++] = {voltage, in, out};
    }

    LcDigitalFit fit(bool external, double reference_v, double analog_ns_v,
                     int expected_sign) const {
        LcDigitalFit r = {};
        if (clock_changed) { r.fault = "timer clock changed"; return r; }
        if (!hz || !isfinite(reference_v) || !isfinite(analog_ns_v) ||
            analog_ns_v <= 0.0 || (expected_sign != 1 && expected_sign != -1)) {
            r.fault = "no matched timing data or valid analog reference"; return r;
        }
        // Narrower than the analog LC window to limit exponential curvature.
        // These are fit quality guards, not board-specific delay constants.
        const double window = 0.10, bracket = 0.05, tick_ns = 1.0e9 / hz;
        double sx = 0, sy = 0, lo = 0, hi = 0;
        const auto local = [&](const Point &p) {
            return fabs((double)p.voltage - reference_v) <= window &&
                   (external ? p.external : p.internal) != INT16_MIN;
        };
        for (unsigned i = 0; i < n; ++i) {
            const Point &p = points[i];
            if (!local(p)) continue;
            const double x = p.voltage - reference_v;
            const double y = (external ? p.external : p.internal) * tick_ns;
            sx += x; sy += y; ++r.n;
            if (x < 0) ++r.below;
            if (x > 0) ++r.above;
            lo = fmin(lo, x); hi = fmax(hi, x);
        }
        if (r.n < 12 || r.below < 4 || r.above < 4 || lo > -bracket || hi < bracket) {
            r.fault = "insufficient samples on both sides of LRV"; return r;
        }
        const double mx = sx / r.n, my = sy / r.n;
        double xx = 0, xy = 0;
        for (unsigned i = 0; i < n; ++i) {
            const Point &p = points[i];
            if (!local(p)) continue;
            const double x = p.voltage - reference_v - mx;
            const double y = (external ? p.external : p.internal) * tick_ns - my;
            xx += x*x; xy += x*y;
        }
        if (xx <= 0) { r.fault = "no local voltage variation"; return r; }
        r.slope_ns_v = xy / xx;
        r.delay_ns = my - r.slope_ns_v * mx;
        double sse = 0;
        for (unsigned i = 0; i < n; ++i) {
            const Point &p = points[i];
            if (!local(p)) continue;
            const double y = (external ? p.external : p.internal) * tick_ns;
            const double e = y - r.delay_ns - r.slope_ns_v * (p.voltage - reference_v);
            sse += e*e; r.peak_ns = fmax(r.peak_ns, fabs(e));
        }
        r.rms_ns = sqrt(sse / r.n);
        if (!isfinite(r.delay_ns) || !isfinite(r.slope_ns_v) || !isfinite(r.rms_ns) ||
            fabs(r.delay_ns) > 100000.0) r.fault = "invalid fitted delay";
        else if (r.slope_ns_v * expected_sign <= 0 ||
                 fabs(fabs(r.slope_ns_v) / analog_ns_v - 1.0) > 0.20)
            r.fault = "sensitivity disagrees with analog LC";
        else if (r.rms_ns > 2.0 * tick_ns || r.peak_ns > 4.0 * tick_ns)
            r.fault = "digital fit residuals too large";
        return r;
    }
};
