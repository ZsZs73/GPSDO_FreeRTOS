/* Host test: g++ -std=c++11 -Wall -Wextra -Werror tools/test_pps_capture.cpp -o /tmp/test_pps_capture && /tmp/test_pps_capture */
#include "../src/gpsdo_pps_capture_core.h"
#include <cassert>
#include <cstdio>

namespace {
constexpr uint32_t window = 9600; // 100 us at 96 MHz
constexpr uint32_t tolerance = 256;
constexpr uint32_t fresh = 1500;
constexpr uint32_t max_latency = 32768;

PpsCaptureStamp stamp(uint32_t t, uint32_t ms, uint32_t ratio = 1,
                      uint32_t cycle_offset = 0) {
    return {static_cast<uint16_t>(t), t * ratio + cycle_offset, ms};
}
}

int main() {
    int32_t delay = 0;
    PpsCapturePairer p;
    assert(!p.edge(1, stamp(100000, 10), window, 1, tolerance, delay));
    assert(p.edge(2, stamp(100115, 10), window, 1, tolerance, delay) && delay == 115);
    // Reverse edge order and reverse callback order, including timer wrap.
    assert(!p.edge(2, stamp(200000, 20), window, 1, tolerance, delay));
    assert(p.edge(1, stamp(200115, 20), window, 1, tolerance, delay) && delay == -115);
    assert(!p.edge(1, stamp(65546, 30), window, 1, tolerance, delay));
    assert(p.edge(2, stamp(65530, 30), window, 1, tolerance, delay) && delay == -16);
    assert(!p.edge(2, stamp(65546, 40), window, 1, tolerance, delay));
    assert(p.edge(1, stamp(65530, 40), window, 1, tolerance, delay) && delay == 16);
    assert(!p.edge(1, stamp(400000, 50), window, 1, tolerance, delay));
    assert(p.edge(2, stamp(400000, 50), window, 1, tolerance, delay) && delay == 0);
    // Timer, CPU-cycle counter and millisecond wrap do not alter the delay.
    assert(!p.edge(1, stamp(UINT32_MAX - 5, UINT32_MAX), window, 1, tolerance, delay));
    assert(p.edge(2, stamp(4, 0), window, 1, tolerance, delay) && delay == 10);
    assert(!p.edge(2, stamp(UINT32_MAX - 5, UINT32_MAX), window, 1, tolerance, delay));
    assert(p.edge(1, stamp(4, 0), window, 1, tolerance, delay) && delay == -10);
    // Full-wrap alias, even within the same millisecond, is rejected.
    assert(!p.edge(1, stamp(500000, 60), window, 1, tolerance, delay));
    assert(!p.edge(2, stamp(500000 + 65536 + 115, 60), window, 1, tolerance, delay));
    p.expire(63);
    assert(p.channel == 0 && p.rejected == 2);
    // A missing second cannot pair with a stale edge, even if DWT aliases.
    assert(!p.edge(1, stamp(700000, 100), window, 1, tolerance, delay));
    assert(!p.edge(2, stamp(700115, 44840), window, 1, tolerance, delay));
    p.invalidate();
    // Duplicate edges replace the pending candidate, without reusing it.
    assert(!p.edge(1, stamp(800000, 1000), window, 1, tolerance, delay));
    assert(!p.edge(1, stamp(800100, 1000), window, 1, tolerance, delay));
    assert(p.edge(2, stamp(800115, 1000), window, 1, tolerance, delay) && delay == 15);
    // Pair window boundary and coarse sampling tolerance.
    assert(!p.edge(1, stamp(900000, 2000), window, 1, tolerance, delay));
    assert(p.edge(2, stamp(900000 + window, 2000, 1, tolerance), window, 1, tolerance, delay) && delay == (int32_t)window);
    assert(!p.edge(1, stamp(1000000, 3000), window, 1, tolerance, delay));
    assert(!p.edge(2, stamp(1000000 + window + 1, 3000), window, 1, tolerance, delay));
    p.invalidate();
    // Counter age removes differing callback latency, including timer and
    // CPU cycle wrap. The hardware result ignores coarse timestamp jitter.
    PpsCaptureStamp a, b;
    assert(pps_capture_stamp(65530, 20, 20, 100, 1, max_latency, a));
    assert(a.cycles == UINT32_MAX - 5);
    assert(pps_capture_stamp(10, 200, 202, 100, 1, max_latency, b));
    assert(b.cycles == 12);
    assert(!p.edge(1, a, window, 1, tolerance, delay));
    assert(p.edge(2, b, window, 1, tolerance, delay) && delay == 16);
    assert(!pps_capture_stamp(0, 32769, 32769, 0, 1, max_latency, a));
    assert(pps_capture_stamp(100, 300, 610, 100, 2, max_latency, a));
    assert(pps_capture_stamp(220, 400, 810, 100, 2, max_latency, b));
    assert(!p.edge(1, a, window, 2, tolerance, delay));
    assert(p.edge(2, b, window, 2, tolerance, delay) && delay == 120);
    // Both paths share the GPS edge but have independent pairing state.
    PpsCaptureTracks tracks;
    tracks.edge(1, stamp(100000, 100), window, 1, tolerance, fresh);
    tracks.edge(3, stamp(100100, 100), window, 1, tolerance, fresh);
    tracks.edge(2, stamp(100101, 100), window, 1, tolerance, fresh);
    assert(tracks.internal.pairs == 1 && tracks.internal.delay == 100);
    assert(tracks.external.pairs == 1 && tracks.external.delay == 101);
    // External output absent: internal captures still work; stale external
    // state and pending edge eventually expire. Re-enable independently.
    tracks.edge(1, stamp(96100000, 1100), window, 1, tolerance, fresh);
    tracks.edge(3, stamp(96100101, 1100), window, 1, tolerance, fresh);
    tracks.expire(1601, fresh);
    assert(tracks.internal.status(1601, fresh).fresh);
    assert(!tracks.external.status(1601, fresh).fresh);
    assert(tracks.external.pair.channel == 0 && tracks.external.pair.rejected == 1);
    tracks.edge(1, stamp(192100000, 2100), window, 1, tolerance, fresh);
    tracks.edge(2, stamp(192100110, 2100), window, 1, tolerance, fresh);
    tracks.edge(3, stamp(192100109, 2100), window, 1, tolerance, fresh);
    assert(tracks.internal.pairs == 3 && tracks.external.pairs == 2);
    tracks.invalidate();
    assert(!tracks.external.status(2100, fresh).fresh && !tracks.internal.status(2100, fresh).fresh);
    // Cross-timer matching: TIM2 is a full 32-bit 10 MHz counter. The
    // two outputs must retain the actual GPS stamp even when the output
    // callback arrives before the GPS callback.
    constexpr uint32_t cpu_hz = 96000000u, ref_hz = 10000000u;
    PpsCaptureEpoch epoch;
    PpsCaptureTracks sync;
    sync.edge(2, stamp(100100, 100), window, 1, tolerance, fresh);
    sync.edge(1, stamp(100000, 100), window, 1, tolerance, fresh);
    sync.edge(3, stamp(100099, 100), window, 1, tolerance, fresh);
    assert(pps_capture_tim2_epoch(50000, 51000, 109600, 101, ref_hz, cpu_hz, epoch));
    assert(epoch.cycles == 100000);
    assert(sync.internal.match(epoch, cpu_hz, delay) && delay == 99);
    assert(sync.external.match(epoch, cpu_hz, delay) && delay == 100);
    // The full-wrap alias cannot be accepted by the independent TIM2 epoch.
    epoch.cycles += 65536u;
    assert(!sync.internal.match(epoch, cpu_hz, delay));
    // A DWT alias with a stale millisecond stamp must also be rejected.
    epoch = {100000, 44840};
    assert(!sync.external.match(epoch, cpu_hz, delay));
    // New GPS event with no external edge: no reuse of the previous result.
    sync.edge(1, stamp(96100000, 1100), window, 1, tolerance, fresh);
    sync.edge(3, stamp(96100102, 1100), window, 1, tolerance, fresh);
    epoch = {96100000, 1100};
    assert(sync.internal.match(epoch, cpu_hz, delay) && delay == 102);
    assert(!sync.external.match(epoch, cpu_hz, delay));
    sync.invalidate();
    assert(!sync.internal.match(epoch, cpu_hz, delay));
    // Wrap TIM2, DWT and milliseconds; the signed delay is still from CCR.
    PpsCaptureTracks wrapped;
    wrapped.edge(1, stamp(UINT32_MAX - 100, UINT32_MAX), window, 1, tolerance, fresh);
    wrapped.edge(3, stamp(UINT32_MAX - 95, 0), window, 1, tolerance, fresh);
    assert(pps_capture_tim2_epoch(UINT32_MAX - 49, 50, 859, 0,
                                  ref_hz, cpu_hz, epoch));
    assert(epoch.cycles == UINT32_MAX - 100);
    assert(wrapped.internal.match(epoch, cpu_hz, delay) && delay == 5);
    // A late analog acquisition must be rejected, even if its modulo
    // timestamp looks plausible; clocks and offsets cannot be zero.
    assert(!pps_capture_tim2_epoch(0, 100001, 0, 0, ref_hz, cpu_hz, epoch));
    assert(!pps_capture_tim2_epoch(0, 1, 0, 0, 0, cpu_hz, epoch));
    puts("PPS capture core tests passed");
}
