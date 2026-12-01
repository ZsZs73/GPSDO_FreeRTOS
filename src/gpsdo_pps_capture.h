#pragma once
#include <stdint.h>

/* Optional, read-only board delay measurement. Not a UTC calibration. */
struct PpsCapturePathStatus {
    uint32_t edges;
    uint32_t pairs;
    uint32_t unpaired;
    uint32_t age_ms;
    int32_t delay_ticks;
    bool fresh;
};

struct PpsCaptureStatus {
    uint32_t timer_hz;
    uint32_t gps_edges;
    uint32_t overcaptures;
    uint32_t timing_faults;
    PpsCapturePathStatus external;  // CH2 - CH1
    PpsCapturePathStatus internal;  // CH3 - CH1
};

/* Call after cpu_trace_begin(), before the scheduler starts. */
bool gpsdo_pps_capture_begin();
PpsCaptureStatus gpsdo_pps_capture_status();

/* Match the digital results to one actual TIM2 GPS capture, not to the
 * resettable frequency-average PPS count. The paths are independent. */
struct PpsCaptureMatch {
    uint32_t timer_hz;
    int32_t internal_ticks, external_ticks;
    bool internal_ok, external_ok;
};
PpsCaptureMatch gpsdo_pps_capture_match(uint32_t tim2_capture);

/* Accepted LTIC and digital measurements belonging to one acquisition.
 * Raw delay and voltage are independent of receiver qErr validity. */
struct PpsLticSyncSample {
    PpsCaptureMatch digital;
    uint32_t sequence, sampled_ms;
    float voltage, qerr_ns;
    bool voltage_ok, qerr_ok;
};

/* Runtime reporting option only (implemented in gpsdo_tasks.cpp).
 * Requires both LTIC and digital PPS capture; never controls acquisition. */
#if defined(GPSDO_LTIC) && defined(GPSDO_PPS_CAPTURE)
PpsLticSyncSample gpsdo_pps_ltic_sync_sample();
bool gpsdo_pps_sync_report_enabled();
void gpsdo_pps_sync_report_set(bool enabled);
#endif
