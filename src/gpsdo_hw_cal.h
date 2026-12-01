#pragma once
#include <stdbool.h>
#include <stdint.h>

/* Board-specific calibration shared by all algorithms. */
#define HW_CAL_K_MIN_HZ_PER_LSB  1.0e-5
#define HW_CAL_K_MAX_HZ_PER_LSB  2.0e-3

/* Shared LTIC detector calibration.
 *
 * These values describe the detector/board and are consumed by algorithms
 * 10-13; they are not owned by any individual control algorithm. */
typedef struct {
    float  ns_per_volt;      /* detector phase slope [ns/V]                  */
    float  reference_voltage_v; /* calibrated LTIC phase-reference voltage [V] */
    float  range_ns;         /* calibrated detector phase span [ns]          */
    int8_t polarity;         /* PWM->phase sign: -1/+1, 0 until established  */
    /* Optional RC timing model from the same successful LC. All zero if
     * unavailable (manual edits or unsuitable model). */
    float  vsat;
    float  tau_ns;
    float  timing_offset_ns; /* modelled charging interval at reference_voltage_v */
} LticCal_t;

extern LticCal_t g_ltic_cal;

/* Optional digital TIC calibration from the same LC sweep. Independent
 * validity per output; delays are raw physical intervals relative to GPSPPS.
 * Not a UTC correction, and not part of the LTIC conversion model. */
struct PpsTimingCal_t {
    float reference_voltage_v;
    float picpps_delay_ns;
    float utcpps_delay_ns;
    bool picpps_valid;
    bool utcpps_valid;
    bool saved;              /* runtime status; not a stored field */
};

PpsTimingCal_t hw_cal_pps_timing(void);
void hw_cal_pps_clear(void);
/* Install the results of a passing LC together; failed analog validation
 * leaves both previous models untouched. Saving is a separate operation. */
bool hw_cal_set_lc(const LticCal_t &ltic, const PpsTimingCal_t &pps);

typedef enum {
    HW_CAL_OK = 0,
    HW_CAL_RECOVERED,
    HW_CAL_MISSING,
    HW_CAL_CHECKSUM,
    HW_CAL_VERSION,
    HW_CAL_SIZE,
    HW_CAL_STORAGE,
    HW_CAL_INVALID
} hw_cal_status_t;

void   hw_cal_clear(void);
bool   hw_cal_k_valid(void);
bool   hw_cal_set_k(double k_hz_per_lsb);
double hw_cal_k_hz_per_lsb(void);
double hw_cal_lsb_per_hz(void);

bool hw_cal_ltic_valid(void);
bool hw_cal_set_ltic(const LticCal_t &cal);
/* Timing data is optional; a valid detector calibration need not have it. */
bool hw_cal_ltic_set_model(LticCal_t &cal, double vsat, double tau_ns);
bool hw_cal_ltic_timing_valid(void);
void hw_cal_ltic_clear_timing(void);

bool hw_cal_save(void);
hw_cal_status_t hw_cal_load_status(uint8_t *stored_version);
