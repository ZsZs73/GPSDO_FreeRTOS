/* Host regression test: g++ -std=c++11 -Wall -Wextra -Werror tools/test_lc_digital.cpp -o /tmp/test_lc_digital && /tmp/test_lc_digital */
#include "../src/gpsdo_lc_digital.h"
#include <assert.h>
#include <stdio.h>

namespace {
constexpr double reference_v = 1.9343, sensitivity = 1062.0;
constexpr uint32_t hz = 96000000u;
constexpr double tick_ns = 1.0e9 / hz;
using Trace = LcDigitalTrace<300>;

PpsLticSyncSample sample(uint32_t seq, float voltage, double picpps_ns, double utcpps_ns,
                         bool utcpps_ok = true) {
    PpsLticSyncSample s = {};
    s.sequence = seq;
    s.sampled_ms = seq * 1000u;
    s.voltage = voltage;
    s.voltage_ok = true;
    // qErr deliberately absent: the fit uses raw physical measurements.
    s.digital.timer_hz = hz;
    s.digital.picpps_ok = true;
    s.digital.utcpps_ok = utcpps_ok;
    s.digital.picpps_ticks = (int32_t)lround(picpps_ns / tick_ns);
    s.digital.utcpps_ticks = (int32_t)lround(utcpps_ns / tick_ns);
    return s;
}

void populate(Trace &trace, double slope = sensitivity, bool utcpps_ok = true,
              double picpps_ref = 1145.0, double utcpps_ref = 1148.0,
              bool outlier = false) {
    trace.reset();
    // Quantized samples over the full transit, including the local window.
    for (unsigned i = 0; i < 161; ++i) {
        const float v = (float)(reference_v + ((int)i - 80) * 0.008);
        const double x = v - reference_v;
        auto s = sample(i + 1, v, picpps_ref + slope*x,
                        utcpps_ref + slope*x + (outlier && i == 80 ? 100.0 : 0.0), utcpps_ok);
        trace.add(s, s.sequence, s.voltage, s.sampled_ms + 25u);
    }
}
}

int main() {
    Trace trace;
    populate(trace);
    auto picpps = trace.fit(false, reference_v, sensitivity, +1);
    auto utcpps = trace.fit(true, reference_v, sensitivity, +1);
    assert(picpps.valid() && utcpps.valid());
    assert(picpps.n == 25 && utcpps.n == 25);
    assert(fabs(picpps.delay_ns - 1145.0) < 2.0 && fabs(utcpps.delay_ns - 1148.0) < 2.0);
    assert(fabs(picpps.slope_ns_v - sensitivity) < 30.0 && picpps.rms_ns < tick_ns);

    // Independent OCXO sweep plus GPS edge jitter: the same physical
    // delay change must appear in both raw Vphase and raw TIM3 captures.
    // qErr metadata (present, absent or changed) must not affect the fit.
    Trace no_qerr, with_qerr, mixed_qerr;
    no_qerr.reset(); with_qerr.reset(); mixed_qerr.reset();
    for (unsigned i = 0; i < 161; ++i) {
        const double drift_ns = ((int)i - 80) * 4.0;
        const double jitter_ns = ((int)(i % 7) - 3) * 3.0;
        const double raw_ns = drift_ns + jitter_ns;
        const float v = (float)(reference_v + raw_ns / sensitivity);
        auto s = sample(i + 1, v, 1145.0 + raw_ns, 1148.0 + raw_ns);
        no_qerr.add(s, s.sequence, s.voltage, s.sampled_ms);
        s.qerr_ok = true;
        s.qerr_ns = (float)jitter_ns;
        with_qerr.add(s, s.sequence, s.voltage, s.sampled_ms);
        s.qerr_ok = i % 2 == 0;
        s.qerr_ns = s.qerr_ok ? (float)-jitter_ns : NAN;
        mixed_qerr.add(s, s.sequence, s.voltage, s.sampled_ms);
    }
    for (unsigned path = 0; path < 2; ++path) {
        const bool utcpps = path != 0;
        const auto a = no_qerr.fit(utcpps, reference_v, sensitivity, +1);
        const auto b = with_qerr.fit(utcpps, reference_v, sensitivity, +1);
        const auto c = mixed_qerr.fit(utcpps, reference_v, sensitivity, +1);
        assert(a.valid() && b.valid() && c.valid());
        assert(fabs(a.delay_ns - (utcpps ? 1148.0 : 1145.0)) < 2.0);
        assert(fabs(a.slope_ns_v - sensitivity) < 30.0);
        assert(a.n == b.n && a.n == c.n);
        assert(a.delay_ns == b.delay_ns && a.delay_ns == c.delay_ns);
        assert(a.slope_ns_v == b.slope_ns_v && a.slope_ns_v == c.slope_ns_v);
        assert(a.rms_ns == b.rms_ns && a.rms_ns == c.rms_ns);
        assert(a.peak_ns == b.peak_ns && a.peak_ns == c.peak_ns);
    }

    // Missing UTCPPS does not prevent PICPPS calibration.
    populate(trace, sensitivity, false);
    assert(trace.fit(false, reference_v, sensitivity, +1).valid());
    assert(!trace.fit(true, reference_v, sensitivity, +1).valid());

    // A bad UTCPPS fit cannot invalidate the PICPPS result.
    populate(trace, sensitivity, true, 1145.0, 1148.0, true);
    assert(trace.fit(false, reference_v, sensitivity, +1).valid());
    assert(!trace.fit(true, reference_v, sensitivity, +1).valid());

    // Both signs are supported, and the analog polarity and magnitude
    // constrain the fit rather than being used to compute its intercept.
    populate(trace, -sensitivity, true, -500.0, -497.0);
    picpps = trace.fit(false, reference_v, sensitivity, -1);
    assert(picpps.valid() && fabs(picpps.delay_ns + 500.0) < 2.0);
    assert(!trace.fit(false, reference_v, sensitivity, +1).valid());
    populate(trace, sensitivity * 1.5);
    assert(!trace.fit(false, reference_v, sensitivity, +1).valid());

    // No extrapolation: sufficient count is not enough without bracketing.
    trace.reset();
    for (unsigned i = 0; i < 20; ++i) {
        const float v = (float)(reference_v + 0.005 + i*0.004);
        auto s = sample(i+1, v, 1145.0 + sensitivity*(v-reference_v), 1150.0);
        trace.add(s, s.sequence, s.voltage, s.sampled_ms);
    }
    assert(!trace.fit(false, reference_v, sensitivity, +1).valid());

    // Invalid/held, stale or mismatched snapshots cannot enter the trace.
    trace.reset();
    auto s = sample(10, (float)reference_v, 1145.0, 1148.0);
    trace.add(s, 11, s.voltage, s.sampled_ms);
    trace.add(s, 10, s.voltage + 0.001f, s.sampled_ms);
    trace.add(s, 10, s.voltage, s.sampled_ms + 1501u);
    s.voltage_ok = false;
    trace.add(s, 10, s.voltage, s.sampled_ms);
    assert(trace.n == 0);
    s.voltage_ok = true;
    trace.add(s, 10, s.voltage, s.sampled_ms);
    trace.add(s, 10, s.voltage, s.sampled_ms);
    assert(trace.n == 1);
    s.sequence = 9;
    trace.add(s, 9, s.voltage, s.sampled_ms);
    assert(trace.n == 1);
    s.sequence = 11;
    s.digital.timer_hz = hz / 2;
    trace.add(s, 11, s.voltage, s.sampled_ms);
    assert(trace.clock_changed && !trace.fit(false, reference_v, sensitivity, +1).valid());

    // A new sweep clears previous samples; sequence and millis wrap are safe.
    trace.reset();
    assert(trace.n == 0 && !trace.fit(false, reference_v, sensitivity, +1).valid());
    s = sample(UINT32_MAX, (float)reference_v, 1145.0, 1148.0);
    s.sampled_ms = UINT32_MAX - 5u;
    trace.add(s, s.sequence, s.voltage, 20u);
    s.sequence = 0; s.sampled_ms = 1000u;
    trace.add(s, 0, s.voltage, 1000u);
    assert(trace.n == 2);
    s.sequence = 1; s.digital.picpps_ticks = 20000; s.digital.utcpps_ok = false;
    trace.add(s, 1, s.voltage, 1000u);
    assert(trace.n == 2);
    puts("LC digital timing fit tests passed");
}
