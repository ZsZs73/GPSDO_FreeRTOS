/* ======================================================================
 * gpsdo_live_store.h - live PWM persistence over the flash ring
 *
 * REC_LIVE contains only the last operating PWM (uint16_t). Old learner
 * payloads have a different length and are therefore rejected on recall.
 * ====================================================================== */
#ifndef GPSDO_LIVE_STORE_H
#define GPSDO_LIVE_STORE_H

#include <stdint.h>
#include <stdbool.h>

typedef enum {
    LIVE_LOAD_OK = 0,
    LIVE_LOAD_RECOVERED,
    LIVE_LOAD_MISSING,
    LIVE_LOAD_CHECKSUM,
    LIVE_LOAD_SIZE,
    LIVE_LOAD_STORAGE
} live_load_status_t;

/* Detailed load for startup diagnostics. */
live_load_status_t live_store_begin_status(void);

/* Compatibility wrapper. */
bool live_store_begin(void);

/* Periodic tick from the control task (once per second is plenty). Applies
 * hysteresis and writes a new ring slot when the criteria are met. now_ms is
 * a millisecond timebase (millis()). */
void live_store_tick(uint32_t now_ms);

/* Request an immediate save on the next tick (used after a successful LC
 * runtime state). */
/* Synchronously persist one explicit PWM value. Returns true only when
 * REC_LIVE was written successfully. Used by operator-facing setters
 * that must not print 'saved' before flash has actually accepted it. */
bool live_store_save_pwm_now(uint16_t pwm);

void live_store_request_save(void);

#endif /* GPSDO_LIVE_STORE_H */
