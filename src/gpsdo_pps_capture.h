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
