/**
 * gpsdo_control.cpp — vControlTask — OCXO control loop
 *
 * Part of GPSDO FreeRTOS
 * Author:   J. M. Niewiński
 * GitHub:   https://github.com/jmnlabs/GPSDO_FreeRTOS
 * Based on: GPSDO v0.06c by André Balsa
 * AI:       Claude Opus 5 (Anthropic), GLM-5.3 Max (Z.ai), Qwen3.8-Max
 *
 *
 * Handles the complete OCXO disciplining control flow:
 *   1. Warmup delay (configurable, default 300 s)
 *   2. Two-point linear interpolation calibration
 *   3. Periodic PWM DAC adjustment via the selected supported algorithm
 *   4. ADC readings (Vctl, Vcc, Vdd) with 10-sample moving average
 *   5. picDIV arm sequencing
 *   6. Automatic holdover on GPS fix loss / recovery
 */

#include "gpsdo_tz.h"
#include "gpsdo_config.h"
#include "gpsdo_serial_tx.h"
#include "gpsdo_dac.h"
#include "gpsdo_health.h"
#include "gpsdo_state.h"
#include "gpsdo_log.h"
#include "gpsdo_live_store.h"
#include "gpsdo_settings_store.h"
#include "gpsdo_algorithms.h"
#include "gpsdo_hw_cal.h"
#include "gpsdo_gps.h"
#include "gpsdo_adc.h"
#include "gpsdo_ltic.h"
#include "gpsdo_ubx_timtp.h"
#if defined(GPSDO_LTIC) && defined(GPSDO_PPS_CAPTURE)
#include "gpsdo_lc_digital.h"
#endif
#include <Arduino.h>
#include <string.h>
#include <stdarg.h>
#include <stdio.h>

/* Shared with CLI task */
float g_pressure_offset = 1230.0f;   /* Pa, added to BMP280 raw pressure */
float g_altitude_offset = 0.0f;      /* m, added to the GPS altitude at display */
/* Resolved UTC→local offset in MINUTES. Minutes, not hours: India is
 * +5:30, Nepal +5:45, Chatham +12:45 — an hours-only offset misses those
 * silently. Written only by the tz_resolve() call in vControlTask; every
 * display path reads it. */
int16_t g_time_offset_min = 120;
bool   g_show_local_time = true;
bool   g_report_paused  = false;
/* g_tz_mode (gpsdo_tz.cpp) replaced the old g_tz_auto bool — three modes
 * now, not two. */
bool   g_svin_enabled   = true;    /* true = run survey-in on timing module */

volatile bool     g_calib_active    = false;
volatile bool     g_calib_edit_active = false;
/* Which calibration is running — the status line names the procedure instead
 * of a generic "CAL", since CT and LC take very different times and a user
 * watching a long countdown should know which one they started. */
volatile uint8_t  g_calib_kind      = CALIB_NONE;
volatile uint16_t g_calib_remaining = 0;

/* Transient calibration progress belongs to telemetry. Discrete calibration
 * events/results use the normal LOG1 path with category CAL. */
static char s_calib_status[64] = "";

static void calib_status_setf(const char *fmt, ...)
{
    char tmp[sizeof(s_calib_status)];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(tmp, sizeof(tmp), fmt, ap);
    va_end(ap);

    taskENTER_CRITICAL();
    strncpy(s_calib_status, tmp, sizeof(s_calib_status) - 1u);
    s_calib_status[sizeof(s_calib_status) - 1u] = '\0';
    taskEXIT_CRITICAL();
}

void calib_status_get(char *out, uint16_t n)
{
    if (out == NULL || n == 0u) return;
    taskENTER_CRITICAL();
    strncpy(out, s_calib_status, (size_t)n - 1u);
    out[n - 1u] = '\0';
    taskEXIT_CRITICAL();
}

static void cal_fmt_float(char *out, size_t n, double v, unsigned decimals)
{
    char tmp[32];
    if (decimals > 9u) decimals = 9u;
    dtostrf(v, 0, (int)decimals, tmp);
    snprintf(out, n, "%s", tmp);
}
volatile bool     g_warmup_active    = false;
volatile bool     g_warmup_enable    = true;   /* WU 0/1, saved via ES FLAGS */
volatile bool     g_splash_enable    = true;   /* SPL 0/1, saved via ES FLAGS */
volatile uint16_t g_warmup_remaining = 0;
volatile bool     g_svin_active = false;
/* A survey-in that outlived our monitoring window. The receiver keeps
 * surveying on its own ("continuing anyway"), but g_svin_active is cleared, so
 * without this the operator would lose all sight of it. Set when the safety
 * timeout fires on a survey that WAS replying; cleared once the receiver
 * reports Time Mode (the survey's real completion signal). */
volatile bool     g_svin_background = false;
volatile bool     g_svin_pending = false;
volatile uint16_t g_svin_dur    = 0;
volatile uint16_t g_svin_acc_m  = 0;

/* ----------------------------------------------------------------------
 * Automatic timezone from GPS position (TO A command)
 *
 * Civil timezones do not follow meridians, so a pure round(lon/15) rule
 * is wrong across most of Europe (e.g. eastern Poland at 23.6°E is CET,
 * not EET).  Approach:
 *
 *  Inside the European box (lat 35..72, lon −11..42) a compact rule set
 *  approximates the civil zones:
 *    lon < −7.5                       → UTC+0  (UK, IE, PT)
 *    lat 49..55  and lon < 24.3       → UTC+1  (Poland incl. eastern tip)
 *    lat ≥ 55    and lon ≥ 19.5       → UTC+2  (Baltics, Finland)
 *    lat < 49    and lon ≥ 22.6       → UTC+2  (RO, BG, GR)
 *    lon ≥ 26.5                       → UTC+2  (eastern edge)
 *    otherwise                        → UTC+1  (CET core)
 *  plus the EU DST rule: +1 h from the last Sunday of March 01:00 UTC
 *  to the last Sunday of October 01:00 UTC.
 *
 *  Outside Europe: round(lon/15) solar-zone estimate, no DST (DST rules
 *  vary too much worldwide to guess safely).
 * ---------------------------------------------------------------------- */

/* Day of week, Sunday = 0 (Zeller) — local copy, display task has its own */
static uint8_t tz_dow(uint8_t d, uint8_t m, uint16_t y)
{
    if (m < 3) { m += 12; y--; }
    return (uint8_t)((d + 13*(m+1)/5 + y + y/4 - y/100 + y/400 + 6) % 7);
}

/* EU DST: active between last Sun of March 01:00 UTC
 *                  and last Sun of October 01:00 UTC                    */
static bool tz_eu_dst(uint8_t day, uint8_t month, uint16_t year, uint8_t hour_utc)
{
    if (month < 3 || month > 10) return false;
    if (month > 3 && month < 10) return true;
    /* March and October both have 31 days; find last Sunday */
    uint8_t last_sun = 31 - tz_dow(31, month, year);
    if (month == 3)
        return (day > last_sun) || (day == last_sun && hour_utc >= 1);
    else /* October */
        return (day < last_sun) || (day == last_sun && hour_utc < 1);
}

/* Not static: gpsdo_tz.cpp dispatches here for TZ_MODE_AUTO_EU. Kept in
 * this file because it is the original implementation and its rule set is
 * documented above; the TZ module owns the newer POSIX path. */
int8_t tz_auto_offset_eu(float lat, float lon,
                         uint8_t day, uint8_t month, uint16_t year,
                         uint8_t hour_utc)
{
    /* European box: civil-zone rules + EU DST */
    if (lat >= 35.0f && lat <= 72.0f && lon >= -11.0f && lon <= 42.0f) {
        int8_t base;
        if      (lon < -7.5f)                          base = 0;
        else if (lat >= 49.0f && lat < 55.0f
                              && lon < 24.3f)          base = 1;  /* Poland */
        else if (lat >= 55.0f && lon >= 19.5f)         base = 2;  /* Baltic/FI */
        else if (lat <  49.0f && lon >= 22.6f)         base = 2;  /* RO/BG/GR  */
        else if (lon >= 26.5f)                         base = 2;
        else                                           base = 1;  /* CET core  */
        if (tz_eu_dst(day, month, year, hour_utc)) base++;
        return base;
    }
    /* Rest of world: solar zone, no DST guessing */
    int z = (int)((lon >= 0 ? lon + 7.5f : lon - 7.5f) / 15.0f);
    if (z >  14) z =  14;
    if (z < -12) z = -12;
    return (int8_t)z;
}

/* picDIV arm sequencing */
static uint32_t s_arm_started_ms  = 0;     /* timestamp of arm LOW edge      */
static bool     s_arm_active      = false; /* true while Arm pin is held LOW */
static bool     s_arm_wait_warned = false; /* one-shot no-fix warning        */

#ifdef GPSDO_PICDIV
static void service_picdiv_arm(void)
{
    if (xEventGroupGetBits(xSysEvents) & EVT_ARM_PICDIV) {
        bool pos_valid = false;
        if (xSemaphoreTake(xGpsMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            pos_valid = gGps.pos_valid;
            xSemaphoreGive(xGpsMutex);
        }

        uint32_t last_pps_ms = gUpPpsMs;
        bool pps_recent =
            (last_pps_ms != 0u) &&
            ((millis() - last_pps_ms) < PICDIV_PPS_FRESH_MS);

        bool ref_ok = pos_valid && pps_recent;

        if (ref_ok && !s_arm_active) {
            digitalWrite(PIN_PICDIV_ARM, LOW);
            s_arm_active      = true;
            s_arm_started_ms  = millis();
            s_arm_wait_warned = false;
            xEventGroupClearBits(xSysEvents, EVT_ARM_PICDIV);
            if (g_calib_active && g_calib_kind == CALIB_LC)
                calib_status_setf("arming picDIV; waiting for PPS sync");
            else
                gpsdo_log_event(GPSDO_LOG_INFO, "PICDIV",
                                "Armed; output stopped while waiting for 1PPS synchronization.");
        } else if (!ref_ok) {
            xEventGroupClearBits(xSysEvents, EVT_ARM_PICDIV);

            if (!s_arm_wait_warned) {
                s_arm_wait_warned = true;
                gpsdo_log_event(GPSDO_LOG_WARN, "PICDIV",
                                "Arm request ignored; GPS reference unavailable.");
            }
        }
    }

    if (s_arm_active &&
        (millis() - s_arm_started_ms) > PICDIV_ARM_MS) {
        digitalWrite(PIN_PICDIV_ARM, HIGH);
        s_arm_active      = false;
        s_arm_wait_warned = false;
        if (g_calib_active && g_calib_kind == CALIB_LC)
            calib_status_setf("picDIV synced; resuming calibration");
        else
            gpsdo_log_event(GPSDO_LOG_INFO, "PICDIV",
                                "Arm released; output will synchronize on the next 1PPS edge.");
    }
}
#endif

#ifdef GPSDO_PICDIV
static bool arm_picdiv_and_wait(void)
{
    if (s_arm_active) {
        gpsdo_log_event(GPSDO_LOG_WARN, "PICDIV",
                                "Arm request rejected; an arm cycle is already in progress.");
        return false;
    }

    bool started = false;

    xEventGroupSetBits(xSysEvents, EVT_ARM_PICDIV);

    uint32_t start_ms = millis();

    while ((millis() - start_ms) < (PICDIV_ARM_MS + 1000u)) {
        service_picdiv_arm();

        if (s_arm_active)
            started = true;

        if (started && !s_arm_active)
            return true;

        if (!started &&
            !(xEventGroupGetBits(xSysEvents) & EVT_ARM_PICDIV))
            return false;   /* request was rejected */

        vTaskDelay(pdMS_TO_TICKS(20));
    }

    gpsdo_log_event(GPSDO_LOG_WARN, "PICDIV",
                                "Arm cycle timed out before completion.");
    return false;
}
#endif

/* Simple integer moving average (N=10) without heap alloc */
typedef struct {
    int32_t  sum;
    int16_t  buf[10];
    uint8_t  idx;
    bool     full;
} MovAvg10_t;

static int16_t movavg_update(MovAvg10_t *m, int16_t v)
{
    if (m->full) m->sum -= m->buf[m->idx];
    m->buf[m->idx] = v;
    m->sum += v;
    m->idx = (m->idx + 1) % 10;
    if (m->idx == 0) m->full = true;
    return (int16_t)(m->sum / (m->full ? 10 : (m->idx == 0 ? 10 : m->idx)));
}

/* ADC1 is shared by Vctl, Vcc, VREFINT and LTIC.
 * Discard the first PB1 conversion after switching channels, then use the
 * median of five conversions to reject the impulsive PB1 ADC glitches seen
 * on PCB v0.1.0 without adding long-term filtering. */
static int16_t read_vctl_adc_settled()
{
    int16_t samples[5];
    return gpsdo_adc_read_median_settled(PIN_VCTL_ADC, samples, 5);
}
static MovAvg10_t s_avg_vctl = {0}, s_avg_vcc = {0}, s_avg_vdd = {0};

/* ---- Wait N seconds, yielding to RTOS ---------------------------------
 * During calibration the main control loop (which normally reads the Vctl
 * ADC and publishes PWM) is blocked here, so the displays would freeze on
 * stale PWM/Vctl.  We therefore publish the current PWM and sample the
 * Vctl ADC ourselves each second, keeping the displays live.            */
static void wait_secs_pwm(uint16_t n, uint16_t cur_pwm)
{
    /* vTaskDelayUntil keeps each step a true second apart — the ADC read and
     * any preemption would otherwise add to a plain vTaskDelay and make the
     * displayed countdown lag real time over a long calibration. */
    TickType_t wake = xTaskGetTickCount();
    while (n--) {
        /* Countdown of the current calibration phase. CT phases are arranged
         * so this also approximates whole-CT time; adaptive LC rebases it at
         * each major phase instead of accumulating a misleading worst case. */
        if (g_calib_remaining > 0) g_calib_remaining--;
        /* Same ADC interlock as the main loop: suspend for the conversion
         * only, then publish under the usual mutex. */
        vTaskSuspendAll();
        int16_t cal_vctl = movavg_update(&s_avg_vctl,
                                read_vctl_adc_settled());
        xTaskResumeAll();
        if (xSemaphoreTake(xCtrlMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            gCtrl.pwm_output   = cur_pwm;
            gCtrl.avg_vctl_adc = cal_vctl;
            xSemaphoreGive(xCtrlMutex);
        }
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(1000));
    }
}


/* ======================================================================
 * CT helpers — one three-point measurement, and the shared failure exit.
 *
 * Factored out of do_calibrate_tune when the second pass appeared: the
 * measurement itself is identical for both passes, only the code spread
 * differs, and a second copy of the settle/average/fit block would be the
 * kind of duplicate that gets fixed in one place and not the other.
 * ====================================================================== */
static bool ct_measure3(uint16_t pa, uint16_t pb, uint16_t pc,
                        double *K, double *b)
{
    const uint16_t pwm[3] = { pa, pb, pc };
    double f[3];
    for (int i = 0; i < 3; i++) {
        gpsdo_dac_write16(pwm[i]);
        calib_status_setf("PWM %u, settling %us",
                          (unsigned)pwm[i], (unsigned)OCXO_CALIB_SECS);
        wait_secs_pwm(OCXO_CALIB_SECS, pwm[i]);
        f[i] = 0.0;
        if (xSemaphoreTake(xFreqMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            gpsdo_calc_averages(&gFreq);
            f[i] = gFreq.avg10;
            xSemaphoreGive(xFreqMutex);
        }
        calib_status_setf("point %d measured", i);
    }

    /* Least-squares slope of f vs pwm over the three points */
    double sx = 0, sy = 0, sxx = 0, sxy = 0;
    for (int i = 0; i < 3; i++) {
        sx += pwm[i]; sy += f[i];
        sxx += (double)pwm[i] * pwm[i];
        sxy += (double)pwm[i] * f[i];
    }
    double denom = 3.0 * sxx - sx * sx;
    if (denom == 0.0) return false;
    *K = (3.0 * sxy - sx * sy) / denom;        /* Hz/LSB */
    *b = (sy - (*K) * sx) / 3.0;               /* intercept */
    return true;
}

/* Every CT failure restores the loop's code and leaves the coefficients
 * untouched. The control task releases the calibration request after return. */
static void ct_fail(void)
{
    gpsdo_dac_write16(gCtrl.pwm_output);
}

/* ======================================================================
 * do_calibrate_tune (CT command)
 *
 * Extended calibration that centres the PWM and measures the hardware
 * plant gain used by the surviving control algorithms.
 *
 * Procedure (deterministic, ~3 × OCXO_CALIB_SECS, doubled on gentle boards):
 *   1. Drive PWM to three points (1.5 / 2.0 / 2.5 V), settle, measure f.
 *   2. Least-squares slope → K [Hz/LSB] (the plant gain), plus the PWM
 *      that yields exactly 10 MHz.
 *   2b. If K is gentle (low-sensitivity EFC, external DAC with a divider),
 *      RE-MEASURE over a wider code spread centred on the fitted 10 MHz
 *      code: the fixed pass-1 spread is 20 480 LSB, which at e.g.
 *      20 µHz/LSB swings the oscillator only 0.4 Hz — a small signal for
 *      the GPS-referenced averages to slope-fit, and the fit scattered
 *      10-50% high on exactly such a board (Dan Wiering's V2, measured
 *      against a 6.5-digit DMM and a counter). The second pass targets
 *      ~0.8 Hz of swing, never narrower than pass 1, and never closer
 *      than CT_RAIL_GUARD to either rail. Its K replaces pass 1's.
 *   3. Compute coefficients from K:
 *   3. Store the measured plant gain and centred PWM operating point.
 *
 * No iterative tuning, no forced oscillation — safe to run any time.
 * ====================================================================== */
static void do_calibrate_tune(void)
{
    const uint16_t PWM_A = 30720;   /* 1.5 V */
    const uint16_t PWM_B = 39322;   /* 2.0 V */
    const uint16_t PWM_C = 51200;   /* 2.5 V */
    /* Below this K the fixed pass-1 spread stops being enough signal (see
     * the header). 0.12 mHz/LSB = a 2.5 Hz swing over pass 1's 20 480 LSB —
     * where a coarser plant (the original board, 0.32 mHz/LSB) swings 6.6 Hz
     * and never needs the second pass at all. */
    const double CT_SMALL_K       = 1.2e-4;
    const double CT_TARGET_SWING  = 0.80;   /* Hz over the pass-2 spread */
    /* HOW FAR THE PASS-2 SWEEP MUST STAY OFF EITHER RAIL.
     *
     * The bottom of this sweep always had a 1000 LSB guard; the top had none,
     * because the high clamp stopped the centre from going PAST 65535 - half
     * rather than from reaching it. On Dan Wiering's board (2026-09-10) the
     * fitted null landed at 45 577 with half = 20 654, the centre was pulled
     * down to exactly 65535 - half, and the top measurement point sat on full
     * code. It measured cleanly there — the three points were linear to the
     * digit — but a converter's output buffer is at its least linear against
     * its own rail, and a calibration that defines the plant gain is the last
     * place to spend the last LSB of range. Same guard at both ends now.
     *
     * Costs nothing in swing: the span is CT_TARGET_SWING / K either way, and
     * only the CENTRING moves. It can cost some centring — on that board the
     * sweep would have run 23 227 / 43 881 / 64 535 with the null 1699 LSB
     * above centre — which a three-point least-squares slope does not care
     * about as long as the plant is linear across the range, and if it is not
     * linear across the range then the slope was never the whole story anyway.
     *
     * The span cap above (60 000) is what guarantees the two clamps can both
     * be satisfied: they collide only past 65535 - 2*CT_RAIL_GUARD = 63 535. */
    const int32_t CT_RAIL_GUARD   = 1000;   /* LSB kept clear at BOTH ends */

    gpsdo_log_event(GPSDO_LOG_INFO, "CAL", "CT calibration started.");
    calib_status_setf("starting 3-point calibration");
    g_calib_active = true;
    g_calib_kind   = CALIB_CT;
    /* CT was the one procedure that never seeded this, so the status bar sat
     * at "Tune 0s" for the whole run while C and LC counted down properly.
     * Three PWM points, each settling for OCXO_CALIB_SECS, plus a few seconds
     * for the averaging and the arithmetic at the end. Topped up below if
     * the gentle-plant second pass runs. */
    g_calib_remaining = 3u * OCXO_CALIB_SECS + 5u;

    /* ---- pass 1: the fixed historical spread, a coarse K ---- */
    double K, b;
    if (!ct_measure3(PWM_A, PWM_B, PWM_C, &K, &b)) {
        gpsdo_log_event(GPSDO_LOG_ERROR, "CAL", "CT calibration failed: singular frequency fit; previous calibration unchanged.");
        ct_fail();
        return;
    }

    /* Coarse plausibility only — wide, because this K just has to be good
     * enough to size and centre the second pass. Genuine no-GPS / no-signal
     * runs (K near zero, or absurdly large) die here; everything else gets
     * measured properly before it is believed. */
    if (K < 5e-6 || K > 5e-3) {
        char ktxt[24]; cal_fmt_float(ktxt, sizeof(ktxt), K * 1000.0, 4u);
        gpsdo_logf(GPSDO_LOG_ERROR, "CAL",
                   "CT calibration failed: K %s mHz/LSB is out of range; check GPS reference. Previous calibration unchanged.",
                   ktxt);
        ct_fail();
        return;
    }

    /* PWM for exactly 10 MHz: 10e6 = K·pwm + b */
    int32_t v = (int32_t)((10000000.0 - b) / K);
    if (v < 1)     v = 1;
    if (v > 65535) v = 65535;

    /* ---- pass 2: gentle plant — same three points, wider and centred ---- */
    if (K < CT_SMALL_K) {
        double span = CT_TARGET_SWING / K;
        if (span < 20480.0) span = 20480.0;   /* never narrower than pass 1 */
        if (span > 60000.0) span = 60000.0;   /* stay off both rails */
        int32_t half = (int32_t)(span * 0.5);
        int32_t ctr  = v;
        int32_t lo_c = CT_RAIL_GUARD + half;
        int32_t hi_c = 65535 - CT_RAIL_GUARD - half;
        if (ctr < lo_c) ctr = lo_c;
        if (ctr > hi_c) ctr = hi_c;
        g_calib_remaining += 3u * OCXO_CALIB_SECS;
        if (ctr != v)
            calib_status_setf("2nd pass: span %ld, centre %ld (rail-limited)",
                              (long)((ctr + half) - (ctr - half)), (long)ctr);
        else
            calib_status_setf("2nd pass: span %ld, centred on 10 MHz",
                              (long)((ctr + half) - (ctr - half)));
        if (!ct_measure3((uint16_t)(ctr - half), (uint16_t)ctr,
                         (uint16_t)(ctr + half), &K, &b)) {
            gpsdo_log_event(GPSDO_LOG_ERROR, "CAL", "CT calibration failed: singular frequency fit; previous calibration unchanged.");
            ct_fail();
            return;
        }
        /* the null is refit from the pass-2 line, which is the accurate one */
        v = (int32_t)((10000000.0 - b) / K);
        if (v < 1)     v = 1;
        if (v > 65535) v = 65535;
    }
    uint16_t new_pwm = (uint16_t)v;

    /* FINAL sanity gate, on the K that will actually tune the loop. The
     * lower bound must accommodate gentle EFC plants: a smaller Hz/LSB means
     * finer tuning resolution and is one route to E-12 stability. The coarse
     * gate above rejects no-signal garbage before any K is believed, while the
     * second pass gives low-K plants enough measurement swing for a reliable
     * fit. Upper 2e-3 remains a guard against implausibly wide/non-linear
     * plants. */
    if (K < HW_CAL_K_MIN_HZ_PER_LSB || K > HW_CAL_K_MAX_HZ_PER_LSB) {
        char ktxt[24]; cal_fmt_float(ktxt, sizeof(ktxt), K * 1000.0, 4u);
        gpsdo_logf(GPSDO_LOG_ERROR, "CAL",
                   "CT calibration failed: K %s mHz/LSB is out of range; check GPS reference/EFC range. Previous calibration unchanged.",
                   ktxt);
        ct_fail();
        return;
    }

    {
        char ktxt[24]; cal_fmt_float(ktxt, sizeof(ktxt), K * 1000.0, 4u);
        gpsdo_logf(GPSDO_LOG_INFO, "CAL",
                   "CT result: K %s mHz/LSB, 10 MHz PWM %u.",
                   ktxt, (unsigned)new_pwm);
    }

    /* CT owns the measured hardware plant gain. The surviving loops
     * consume this calibration directly or derive their own tuning from it. */
    if (!hw_cal_set_k(K)) {
        gpsdo_log_event(GPSDO_LOG_ERROR, "CAL",
                        "CT calibration failed: measured slope is invalid.");
        ct_fail();
        return;
    }

    /* Apply centred PWM */
    gpsdo_dac_write16(new_pwm);
    if (xSemaphoreTake(xCtrlMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        gCtrl.pwm_output = new_pwm;
        xSemaphoreGive(xCtrlMutex);
    }
    if (xSemaphoreTake(xFreqMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        gFreq.flush_requested = true;
        xSemaphoreGive(xFreqMutex);
    }
    /* RESTART THE LOOP, EVERY TIME. CT has just put a new code on the output,
     * while the active control loop may still hold internal state derived from
     * the pre-calibration operating point. Re-seeding the loop from CT's new null
     * prevents the first post-calibration corrections from steering back toward
     * stale pre-calibration state. */
    algo_request_restart();

    calib_status_setf("saving plant calibration");
    /* Auto-save the hardware fact CT just measured. hw_cal_save() preserves
     * the already-loaded LTIC and digital timing calibration in REC_HW_CAL, while the new
     * centred PWM is saved independently as live operating state. */
    const bool plant_saved = hw_cal_save();
    live_store_request_save();  /* CT's new operating PWM is live state. */

    health_reset();   /* calibration step is not a loop correction */
    if (plant_saved)
        gpsdo_log_event(GPSDO_LOG_INFO, "CAL", "CT calibration complete and saved.");
    else
        gpsdo_log_event(GPSDO_LOG_WARN, "CAL",
                        "CT calibration complete, but saving the calibration failed.");
}

#ifdef GPSDO_LTIC
/* ======================================================================
 * do_ltic_calibrate (LC command) — LTIC self-calibration
 *
 * Forces a small PWM offset so the OCXO runs slightly off-nominal; the phase
 * between GPS-1PPS and OCXO-1PPS then ramps linearly. The ramp RATE is known
 * from the TIM2 frequency error (df), so we never need an external reference:
 *
 *   phase_rate [ns/s] = df / BASE_FREQ * 1e9        (df = avg10 - BASE_FREQ)
 *
 * Within one ramp segment the TIC voltage also moves linearly with time, so a
 * least-squares fit of V(t) gives dV/dt, and:
 *
 *   ns_per_volt = phase_rate / (dV/dt)
 *
 * range_ns comes from the voltage span actually swept (Vmax-Vmin) × ns_per_volt.
 * The reference voltage is derived from the exponential detector fit on the first
 * successful LC or LC R; ordinary LC retains the saved reference. It defines
 * zero raw phase error, not coincident PPS edges. Every result is range-guarded;
 * on failure the PWM is restored and the LTIC calibration is left unchanged.
 *
 * Runs in the control task (like CT) so PWM manipulation is safe. The measured
 * ns_per_volt, reference_voltage_v and range_ns values are stored as shared LTIC
 * hardware calibration and are consumed by the common LTIC timing path used
 * by the surviving phase-discipline algorithms.
 * ====================================================================== */
static bool s_lc_last_passed = false;

/* Preserve the last known-good detector calibration across an LC re-run.
 * A failed re-calibration must not make a previously calibrated unit lose
 * phase-discipline capability for the rest of this boot. */
static bool      s_lc_previous_valid = false;
static LticCal_t s_lc_previous;

/* LC sweep-rate regression. Relative PPS and count deviation avoid
 * subtracting large nearly equal floating point counter values. The existing
 * endpoint measurement remains the fallback if the trace is unsuitable. */
struct LcRatePoint {
    uint16_t pps;
    int16_t deviation;
};

struct LcRateTrace {
    LcRatePoint points[LTIC_CAL_SECS + 2u];
    uint64_t count0;
    uint32_t pps0;
    unsigned n, duplicates, missed;
    bool consistent;
    const char *fault;

    void reject(const char *reason) {
        consistent = false;
        if (!fault) fault = reason;
    }

    void start(uint64_t count, uint32_t pps, bool coherent) {
        count0 = count; pps0 = pps;
        n = duplicates = missed = 0;
        fault = nullptr;
        consistent = coherent && count != 0;
        if (!consistent) fault = "initial counter snapshot unavailable or inconsistent";
        if (consistent) points[n++] = {0, 0};
    }

    void add(uint64_t count, uint32_t pps, bool coherent) {
        if (!consistent) return;
        if (!coherent) { reject("raw counter differs from validated PPS snapshot"); return; }
        if (count < count0 || pps < pps0) {
            reject("counter or PPS sequence moved backwards"); return;
        }
        const uint32_t t = pps - pps0;
        if (t > 65535u) { reject("PPS sequence discontinuity"); return; }
        const uint64_t nominal = (uint64_t)t * BASE_FREQ;
        const uint64_t actual = count - count0;
        /* A discontinuity must not masquerade as sub-count precision.
         * The expected ramp is about 0.06 counts/s; allow a very generous
         * 10 counts/s between observations, with two counts of slack. */
        if ((actual >= nominal ? actual - nominal : nominal - actual) > 32767u) {
            reject("counter deviation exceeds trace range"); return;
        }
        const int32_t d = actual >= nominal ? (int32_t)(actual - nominal)
                                           : -(int32_t)(nominal - actual);
        const LcRatePoint &last = points[n - 1u];
        if (t < last.pps || (t == last.pps && d != last.deviation)) {
            reject("counter changed without a matching PPS advance"); return;
        }
        if (t == last.pps) { ++duplicates; return; }
        const int32_t step = d - last.deviation;
        const int32_t limit = 10 * (int32_t)(t - last.pps) + 2;
        if (step < -limit || step > limit) {
            reject("counter discontinuity during transit"); return;
        }
        if (n >= LTIC_CAL_SECS + 2u) {
            reject("counter trace capacity exceeded"); return;
        }
        points[n++] = {(uint16_t)t, (int16_t)d};
    }
};

struct LcRateFit {
    double rate, rms_counts, peak_counts;
    bool valid;
};

static LcRateFit lc_rate_fit(const LcRatePoint *p, unsigned n)
{
    LcRateFit r = {};
    if (n < 3u || p[n - 1u].pps <= p[0].pps) return r;
    double st = 0.0, sd = 0.0;
    for (unsigned i = 0; i < n; ++i) { st += p[i].pps; sd += p[i].deviation; }
    const double mt = st / n, md = sd / n;
    double tt = 0.0, td = 0.0;
    for (unsigned i = 0; i < n; ++i) {
        const double x = p[i].pps - mt;
        tt += x * x; td += x * (p[i].deviation - md);
    }
    if (tt <= 0.0) return r;
    const double slope = td / tt;
    double sse = 0.0;
    for (unsigned i = 0; i < n; ++i) {
        const double e = p[i].deviation - md - slope * (p[i].pps - mt);
        sse += e * e;
        r.peak_counts = fmax(r.peak_counts, fabs(e));
    }
    r.rate = slope * (1.0e9 / (double)BASE_FREQ);
    r.rms_counts = sqrt(sse / n);
    r.valid = isfinite(r.rate) && isfinite(r.rms_counts);
    return r;
}

/* A preliminary avg100 rate steers the PWM; it cannot calibrate the
 * detector. Require coherent counter endpoints across the actual transit.
 * The trace also guards against a reset, dropped PPS or counter jump that
 * could make a plausible-looking endpoint difference misleading. */
static const char *lc_validate_endpoint(const LcRateTrace &trace,
                                        uint64_t count1, uint32_t pps1,
                                        unsigned elapsed, double &rate)
{
    if (!trace.consistent) return trace.fault ? trace.fault : "inconsistent counter trace";
    if (count1 <= trace.count0 || pps1 <= trace.pps0)
        return "counter did not advance";
    const uint32_t span = pps1 - trace.pps0;
    if (span < 60u || span > elapsed + 1u || elapsed > span + 1u)
        return "PPS interval does not match the measured transit";
    if (trace.n < 2u || trace.points[0].pps != 0u ||
        trace.points[trace.n - 1u].pps != span)
        return "counter endpoints missing from trace";
    if (trace.n * 100u < (span + 1u) * 95u)
        return "insufficient counter coverage";
    for (unsigned i = 1; i < trace.n; ++i)
        if (trace.points[i].pps - trace.points[i - 1u].pps > 3)
            return "counter observation gap";
    const uint64_t dc = count1 - trace.count0;
    const uint64_t nominal = (uint64_t)span * BASE_FREQ;
    const int64_t deviation = dc >= nominal ? (int64_t)(dc - nominal)
                                             : -(int64_t)(nominal - dc);
    if (deviation != trace.points[trace.n - 1u].deviation)
        return "counter endpoints disagree with trace";
    const double measured = (double)deviation * (1.0e9 / (double)BASE_FREQ) / span;
    if (!isfinite(measured) || fabs(measured) <= 0.1 || fabs(measured) >= 100.0)
        return "measured sweep rate outside usable range";
    rate = measured;
    return nullptr;
}

/* Rate regression guards: use a nearly complete, coherent and approximately
 * constant-rate trace. A rejected regression leaves the endpoint unchanged.
 * These limits describe the counter measurement, not LTIC detector physics. */
static const char *lc_select_rate(const LcRateTrace &trace, unsigned span,
                                  double endpoint, double &rate)
{
    if (!trace.consistent || trace.n < 3u || span < 200u ||
        trace.points[0].pps != 0u || trace.points[trace.n - 1u].pps != span)
        return "counter trace incomplete or inconsistent";
    if (trace.n * 100u < (span + 1u) * 95u)
        return "insufficient counter coverage";
    unsigned half = 0;
    for (unsigned i = 1; i < trace.n; ++i) {
        if (trace.points[i].pps - trace.points[i - 1u].pps > 3)
            return "counter observation gap";
        if (trace.points[i].pps <= span / 2u) half = i;
    }
    const double count_ns = 1.0e9 / (double)BASE_FREQ;
    const double trace_endpoint = (double)trace.points[trace.n - 1u].deviation * count_ns / span;
    if (!isfinite(endpoint) || fabs(trace_endpoint - endpoint) > 1e-5)
        return "counter endpoints disagree";
    const LcRateFit fit = lc_rate_fit(trace.points, trace.n);
    if (!fit.valid || fabs(fit.rate) <= 0.1 || fabs(fit.rate) >= 100.0 ||
        (fit.rate < 0.0) != (endpoint < 0.0) ||
        fabs(fit.rate - endpoint) > count_ns / span ||
        fabs(fit.rate - endpoint) > 0.10 * fabs(endpoint))
        return "regression rate inconsistent with endpoint";
    if (fit.rms_counts > 0.50 || fit.peak_counts > 1.25)
        return "counter residuals too large";
    const LcRateFit first = lc_rate_fit(trace.points, half + 1u);
    const LcRateFit second = lc_rate_fit(trace.points + half, trace.n - half);
    if (!first.valid || !second.valid ||
        fabs(first.rate - second.rate) > fmax(0.25, 0.05 * fabs(fit.rate)))
        return "sweep rate changed during transit";
    rate = fit.rate;
    return nullptr;
}

#ifdef GPSDO_PPS_CAPTURE
/* Report each independent digital fit. Valid intercepts are stored with
 * the analog calibration at the end of the same LC sweep. */
static __attribute__((noinline)) void lc_report_digital(const LcDigitalFit &fit,
                                                        const char *path)
{
    if (!fit.valid()) {
        gpsdo_logf(GPSDO_LOG_WARN, "CAL", "LTIC digital %s delay unavailable: %s (%u local samples).",
                   path, fit.fault, fit.n);
        return;
    }
    char delay[20], slope[20], rms[20];
    cal_fmt_float(delay, sizeof(delay), fit.delay_ns, 1u);
    cal_fmt_float(slope, sizeof(slope), fit.slope_ns_v, 1u);
    cal_fmt_float(rms, sizeof(rms), fit.rms_ns, 1u);
    gpsdo_logf(GPSDO_LOG_INFO, "CAL", "LTIC digital %s delay at LRV: %s ns; slope %s ns/V, RMS %s ns (%u samples).",
               path, delay, slope, rms, fit.n);
}
#endif

static __attribute__((noinline)) void do_ltic_calibrate(void)
{
    s_lc_previous_valid = hw_cal_ltic_valid();
    if (s_lc_previous_valid)
        s_lc_previous = g_ltic_cal;
    /* Consume the explicit re-anchor request even if this LC fails early. */
    const bool reanchor = (xEventGroupClearBits(xSysEvents, EVT_LTIC_REANCHOR) &
                           EVT_LTIC_REANCHOR) != 0;
    const bool retain_anchor = s_lc_previous_valid && !reanchor;
    const double retained_anchor = retain_anchor ? (double)s_lc_previous.reference_voltage_v : 0.0;

    s_lc_last_passed = false;
    gpsdo_log_event(GPSDO_LOG_INFO, "CAL", "LTIC calibration started.");
    if (retain_anchor) {
        char av[20]; cal_fmt_float(av, sizeof(av), retained_anchor, 4u);
        gpsdo_logf(GPSDO_LOG_INFO, "CAL", "LTIC retaining operating point %s V.", av);
    } else {
        gpsdo_log_event(GPSDO_LOG_INFO, "CAL", reanchor
            ? "LTIC determining a new operating point as requested."
            : "LTIC determining the initial operating point.");
    }
    calib_status_setf("starting detector calibration");
    g_calib_active = true;
    g_calib_kind   = CALIB_LC;

    /* LC is adaptive, so this is a current-phase countdown, not a promised
     * whole-procedure ETA. Start with the short picDIV/prep phase; later
     * phases rebase the counter to their own maximum duration. */
    g_calib_remaining = 6u;

    /* Remember the current PWM so we can always restore it */
    uint16_t saved_pwm = DEFAULT_PWM_OUTPUT;
    if (xSemaphoreTake(xCtrlMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        saved_pwm = gCtrl.pwm_output;
        xSemaphoreGive(xCtrlMutex);
    }

    /* ---- Prep phase: arm picDIV, then wait for the phase to settle near the
     * middle of the detector window before ramping. This removes the manual
     * "LA 7 / AP / wait for centre" dance the operator used to do by hand:
     * a bad start (phase against a rail) was the main cause of poor cals. ---- */
#ifdef GPSDO_PICDIV
    {
        /* Only arm if we have a GPS fix (picDIV syncs to 1PPS). */
        bool fix_ok = false;
        if (xSemaphoreTake(xGpsMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
            fix_ok = gGps.pos_valid;
            xSemaphoreGive(xGpsMutex);
        }
        if (fix_ok) {
            calib_status_setf("arming picDIV for PPS sync");
            if (!arm_picdiv_and_wait()) {
                gpsdo_log_event(GPSDO_LOG_ERROR, "CAL", "LTIC calibration failed: picDIV could not be armed.");
                gpsdo_dac_write16(saved_pwm);
                return;
            }
            wait_secs_pwm(2, saved_pwm);
        } else {
            gpsdo_log_event(GPSDO_LOG_WARN, "CAL",
                            "LTIC calibration has no GPS fix; picDIV sync was skipped and phase may be unsynchronized.");
        }
    }
#endif

    /* Wait (up to ~60 s) for the phase voltage to land inside the central band
     * of the detector, so the ramp starts from a clean mid-range point and can
     * sweep both ways before wrapping. The target band is centre ± ¼ range. */
    /* SINGLE-PASS, ZERO-DEAD-TIME sweep. The old sequence burned ~60 s
     * between commanding the ramp and the first sample (settle 30 s + 10 s
     * + a 20 s d1/d2 read) — at the ~9 ns/s that a fixed offset can land on
     * (it adds to whatever df the saved PWM already has), the phase flew
     * through the entire band (0.061→2.62 V) BEFORE sampling began, so the
     * fit saw only saturation. Now: re-arm picDIV (parks the phase at the
     * deterministic bottom), command the offset, and start sampling within
     * ~3 s. The exact rate is read AFTER the pass from clean avg100; if
     * saturation arrives before 10 fit points, halve the offset, re-arm and
     * retry once. */
    uint16_t ramp_pwm = saved_pwm;
    double lsbhz0 = (hw_cal_k_valid()) ? hw_cal_lsb_per_hz() : 3000.0;
    /* commanded fallback offset: NEGATIVE, matching the sweep direction
     * (interval grows when the OCXO runs below 10 MHz) */
    int32_t cmd_off = (int32_t)(-0.06 * lsbhz0);
    bool rate_measured = false;            /* true only after a validated transit measurement */
    /* Fallback rate = the rate actually COMMANDED (cmd_off LSB -> Hz -> ns/s;
     * x100 because 1 Hz at 10 MHz is 100 ns/s). Replaced by the measured
     * value in the 110 s window below when that read is sane. */
    double phase_rate = (double)cmd_off / lsbhz0 * 100.0;
    {
        /* NOTE: the picDIV is NOT armed yet. The rate windows below need only
         * TIM2 (frequency), not the ramp — and every second spent measuring
         * lets the phase walk away from wherever it was. Seen on air: after
         * ~350 s of rate windows the picPPS had overtaken the GPS edge, the
         * interval became ~a full second and the ramp sat saturated at 3.22 V
         * for the whole collection. The arm is done AFTER the rate is set,
         * immediately before sampling, so the transit always starts at ~0. */
        /* --- Establish a KNOWN sweep rate, by measurement, not by faith ---
         *
         * The phase drifts at (f_ocxo − f_gps)/f_gps, so the sweep rate is
         * fixed by the OCXO's offset from 10 MHz at the ramp PWM. Two earlier
         * attempts got this wrong:
         *
         *  - trusting cmd_off/lsb_per_hz: lsb_per_hz comes from the algo-7
         *    plant estimate and is a few percent off, so ns/V (∝ rate) drifted with it;
         *  - nulling a "baseline" read from avg100 before the ramp: avg100 is
         *    an average over the PREVIOUS 100 s, during which the discipline
         *    loop was still moving PWM. That baseline described history, not
         *    the present operating point — it swung ±0.2 Hz between runs and
         *    the nulling overshot by hundreds of LSB (rate came out 26–32
         *    ns/s instead of 4, so the window flew past in ~11 s and the fit
         *    had 5–7 points).
         *
         * Correct approach: hold PWM CONSTANT for a full 100 s window and read
         * avg100. That single number is the current offset, hence the exact
         * phase rate — no baseline, no lsb_per_hz. Then steer PWM to put the
         * rate near the target and verify with a second constant-PWM window.
         * The phase wraps freely during these windows; we ignore it and
         * re-arm picDIV before the sampling pass. */
        /* SLOW sweep. The phase voltage publishes in steps every ~4 s
         * (oversample+median), and a 10 MHz-clocked flip-flop detector has a
         * 100 ns unambiguous window. At the old 4 ns/s a sawtooth tooth
         * lasted only ~25 s ≈ 6 publications — every wrap fell inside a
         * median window, smeared into intermediate values, and the fit
         * averaged across many teeth (observed ns/V: 34 with a clean wrap
         * vs 104/421/441/531 without — random multiples of the truth).
         * 1.5 ns/s stretches one tooth to ~66 s ≈ 16 publications: the fit
         * has real shape and a wrap is a full-height negative step. */
        /* The 1k/1n ramp spans ~0–2000 ns before saturating, and avg100
         * quantises at 1 ns/s — so the sweep must be fast enough that the
         * quantisation is a small fraction of the rate (6 ns/s → ±8 %), yet
         * slow enough that the ~1500 ns usable window takes minutes, not
         * seconds (6 ns/s → ~250 s: fits the collection). */
        /* NEGATIVE target: with the pulse defined GPS-edge → next picPPS-edge,
         * an OCXO slightly BELOW 10 MHz delays each picPPS a bit more, so the
         * interval GROWS — after the arm (phase ≈ 0) the ramp then climbs
         * unambiguously from the bottom. 6 ns/s keeps the avg100 quantisation
         * (1 ns/s) at ±8 % and crosses the ~1.5 µs usable window in ~250 s. */
        const double RATE_TARGET = -6.0;     /* ns/s */
        const double RATE_MIN    = -9.0;     /* acceptance band (negative)   */
        const double RATE_MAX    = -4.0;

        uint16_t meas_pwm = saved_pwm;
        double   r        = 0.0;
        bool     r_ok     = false;

        /* Six tries, not three. The steer is proportional, so the rate closes on
         * the target geometrically — an observed run went -244, -57, -16 ns/s and
         * was one step from the band when the old three-iteration limit stopped
         * it. Each try costs 110 s, but a calibration that gives up just short of
         * success costs the whole run. */
        for (int iter = 0; iter < 6; iter++) {
            calib_status_setf("measuring phase rate at PWM %u", (unsigned)meas_pwm);
            g_calib_remaining = 110u;
            gpsdo_dac_write16(meas_pwm);
            wait_secs_pwm(110, meas_pwm);

            r_ok = false;
            if (xSemaphoreTake(xFreqMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                gpsdo_calc_averages(&gFreq);
                if (gFreq.full100) {
                    double dev = gFreq.avg100 - (double)BASE_FREQ;
                    r = dev / (double)BASE_FREQ * 1.0e9;      /* ns/s */
                    r_ok = true;
                }
                xSemaphoreGive(xFreqMutex);
            }
            if (!r_ok) {
                calib_status_setf("frequency average unavailable; retrying");
                continue;
            }

            calib_status_setf("phase rate measured; steering if needed");

            /* good enough to sweep with? */
            if (r >= RATE_MIN && r <= RATE_MAX) break;

            /* steer: Δf needed is (target − r) ns/s → Hz → LSB */
            double need_hz = (RATE_TARGET - r) / 100.0;       /* 1 ns/s = 10 mHz */
            int32_t dpwm   = (int32_t)(need_hz * lsbhz0);
            if (dpwm >  6000) dpwm =  6000;
            if (dpwm < -6000) dpwm = -6000;
            int32_t np = (int32_t)meas_pwm + dpwm;
            if (np > 65535) np = 65535; if (np < 1) np = 1;
            calib_status_setf("steering PWM by %ld toward target rate", (long)dpwm);
            meas_pwm = (uint16_t)np;
        }

        if (r_ok && r >= RATE_MIN && r <= RATE_MAX) {
            phase_rate    = r;            /* preliminary steering rate only */
            ramp_pwm      = meas_pwm;
        } else if (r_ok) {
            /* Ran out of tries but we DID measure, and meas_pwm already holds the
             * steered estimate for the target rate. Use it.
             *
             * The old code fell back to saved_pwm + cmd_off here, which assumes
             * saved_pwm sits at the lock point (rate ~0) so a fixed LSB offset
             * buys a known rate. That assumption fails whenever LC is run before
             * the oscillator is anywhere near 10 MHz: an observed run had
             * saved_pwm at -244 ns/s, converged the sweep to -16 ns/s at PWM
             * 40341, then threw that away and sampled at 32967 — back at -244
             * ns/s, where the phase crosses the whole detector window between
             * publications. Every arm attempt then landed on the rail and the
             * calibration aborted. Keeping the steered PWM preserves the work. */
            ramp_pwm   = meas_pwm;
            phase_rate = RATE_TARGET;      /* steered for, not verified */
            {
                char last[20], assumed[20];
                cal_fmt_float(last, sizeof(last), r, 2u);
                cal_fmt_float(assumed, sizeof(assumed), phase_rate, 2u);
                gpsdo_logf(GPSDO_LOG_WARN, "CAL",
                           "LTIC sweep rate did not reach the target band (last %s ns/s); proceeding at the steered PWM using %s ns/s.",
                           last, assumed);
            }
        } else {
            /* No usable measurement at all — fall back to the commanded offset
             * from the saved operating point, and say so plainly. */
            int32_t rp6 = (int32_t)saved_pwm + cmd_off;
            if (rp6 > 65535) rp6 = 65535; if (rp6 < 1) rp6 = 1;
            ramp_pwm   = (uint16_t)rp6;
            phase_rate = (double)cmd_off / lsbhz0 * 100.0;
            {
                char rate[20]; cal_fmt_float(rate, sizeof(rate), phase_rate, 2u);
                gpsdo_logf(GPSDO_LOG_WARN, "CAL",
                           "LTIC sweep rate could not be measured; using commanded rate %s ns/s.", rate);
            }
        }

        calib_status_setf("sampling detector ramp at PWM %u", (unsigned)ramp_pwm);
        gpsdo_dac_write16(ramp_pwm);
#ifdef GPSDO_PICDIV
        /* ARM LOTTERY. The picDIV sync parks the phase within ~±100 ns of the
         * GPS edge, but on a RANDOM side (edge race at sync). The flip-flop
         * pair only produces a pulse for a POSITIVE interval (GPS→picPPS):
         * land on the wrong side and the ramp reads either the bottom noise
         * (~0.06 V) or, one step later, a full-second pulse (3.28 V rail) —
         * both seen on air. Reversing the sweep does NOT help (it walks
         * further out); re-rolling the dice does. So: arm, look where we
         * landed, and re-arm until the ramp starts inside its live band
         * (~50 % per try; 6 tries ≈ 98 %). The sweep itself stays at the
         * MEASURED −6 ns/s, which grows the interval up the ramp. */
        {
            bool on_ramp = false;

            calib_status_setf("arming picDIV; waiting for detector ramp");
            /* Up to ~2 s to arm/release plus up to 120 s to reach the live
             * detector band. The arm helper itself does not tick wait_secs_pwm(). */
            g_calib_remaining = 122u;

            if (!arm_picdiv_and_wait()) {
                gpsdo_log_event(GPSDO_LOG_ERROR, "CAL", "LTIC calibration failed: picDIV could not be armed.");
                gpsdo_dac_write16(saved_pwm);
                return;
            }

            /* After sync the detector starts near zero phase.  Keep the sweep PWM
            * applied and let the measured frequency offset walk the phase naturally
            * into the usable detector range. */
            for (int s = 1; s <= 120 && !on_ramp; s++) {
                wait_secs_pwm(1, ramp_pwm);

                float v0 = g_ltic_voltage;

                if ((s % 5) == 0 || (v0 > 0.10f && v0 < 2.5f)) {
                    char vtxt[16];
                    cal_fmt_float(vtxt, sizeof(vtxt), (double)v0, 3u);
                    calib_status_setf("waiting for ramp: %ds, V=%s", s, vtxt);
                }

                if (v0 > 0.10f && v0 < 2.5f)
                    on_ramp = true;
            }

            if (!on_ramp) {
                gpsdo_log_event(GPSDO_LOG_ERROR, "CAL",
                                "LTIC calibration failed: detector phase did not enter the usable ramp within 120 s.");
                gpsdo_dac_write16(saved_pwm);
                return;
            }

            calib_status_setf("detector ramp acquired; collecting transit");
        }
#endif
        /* Brief settling before the measured transit starts. */
        g_calib_remaining = 3u;
        /* NO picDIV re-arm here — and that is deliberate. The statistics do
         * not need a deterministic bottom start (that was a line-fit
         * requirement); min/max/wraps come from the phase sawing FREELY, and
         * it was sawing healthily during the rate windows above. On air, a
         * re-arm at this point was followed by the phase creeping at
         * ~0.05 ns/s in a 0.47 V band for the whole 300 s collection while
         * TIM2 said 2 ns/s — the detector was NOT seeing the same signal
         * after the re-arm/sync. Removing the re-arm removes the suspect
         * element and keeps the exact conditions under which the rate was
         * measured. */
        wait_secs_pwm(3, ramp_pwm);
    }
    /* Fallback rate = the rate actually COMMANDED (cmd_off LSB → Hz → ns/s;
     * ×100 because 1 Hz at 10 MHz is 100 ns/s). Tracks the halved offset on
     * a retry pass — the old fixed 4.0 silently doubled the slope scale when
     * the avg100 refinement below could not run. Refined after the pass. */


    /* =====================================================================
     * RAMP-TRANSIT CALIBRATION (architecture confirmed by André's post and
     * DSO captures, EEVblog msg4111609):
     *
     *   The 74HC74 pair emits a PULSE whose width equals the phase interval
     *   between the GPSPPS edge and the PICPPS edge. That pulse charges
     *   C13 (1 nF) through D2+R8 (1 kΩ, τ≈1 µs) — the scope shows 0→1.75 V
     *   in ~600 ns. Vphase is sampled on the ramp PEAK ~300 µs after each
     *   PPS edge (ltic_read_fast in vFreqRelayTask); the cap self-clears
     *   through leakage (~25 ms) before the next pulse. So Vphase is a RAMP
     *   phase interval: it rises with growing phase and SATURATES — it never
     *   wraps, and its usable range is a property of the RC, not of any
     *   clock period. Both earlier models (line fit; fixed-100 ns sawtooth)
     *   were wrong for this hardware.
     *
     *   With the sweep rate measured (constant-PWM windows above), the whole
     *   calibration is one transit:
     *       span   = Vhigh − Vlow            (observed, trimmed)
     *       t10,t90 = first crossings of 10 % / 90 % of the span
     *       range  = rate × (t90 − t10) / 0.8   [ns]
     *       nsv    = range / span
     *       zero   = Vlow + span/2
     * ================================================================== */
    static float    s_v[300];
    static uint16_t s_t[300];
    static float    s_qerr[300];
    /* Expanded fit: exact primary fit samples + eligible bend rejects.
     * One entry at most per sweep second. Static to keep control stack small. */
    static_assert(LTIC_CAL_SECS <= 300u, "LC shadow buffer size");
    static float    s_shadow_v[300], s_shadow_qerr[300];
    static uint16_t s_shadow_t[300];
    static bool     s_shadow_extra[300];
    uint16_t shadow_cnt = 0;
    const auto shadow_append = [&](float v, float q, uint16_t t, bool extra) {
        if (shadow_cnt >= 300u) return;
        s_shadow_v[shadow_cnt] = v;
        s_shadow_qerr[shadow_cnt] = q;
        s_shadow_t[shadow_cnt] = t;
        s_shadow_extra[shadow_cnt++] = extra;
    };
    const bool saw_requested = g_qerr_enable;
    uint16_t saw_valid = 0;
    uint16_t cnt = 0, railed = 0;
    uint16_t skipped_held = 0, skipped_invalid = 0, skipped_repeat = 0;
    float v_prev = -1.0f, vlow = 3.3f, vhigh = 0.0f;
    int consec_rail = 0;
    bool saturated = false;

    /* Measure the actual OCXO frequency across the SAME interval used for
     * the LTIC ramp.  avg100 is adequate for steering toward the desired
     * sweep rate, but its 0.01 Hz grid is 1 ns/s at 10 MHz — too coarse for
     * the final ns/V calibration.  fcount64 is the cumulative TIM2 count at
     * GPSPPS; differencing it over the whole transit gives one-count
     * resolution over the complete measurement interval. */
    double ramp_endpoint_rate = 0.0;
    static LcRateTrace rate_trace;
    rate_trace.start(0, 0, false);

    if (xSemaphoreTake(xFreqMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        rate_trace.start(gFreq.fcount64, gFreq.ppscount,
                         gFreqSnap.fcount64 == gFreq.fcount64 &&
                         gFreqSnap.ppscount == gFreq.ppscount);
        xSemaphoreGive(xFreqMutex);
    } else {
        rate_trace.fault = "initial counter snapshot unavailable (mutex)";
    }

    /* Transit may finish early on sustained saturation. Until then the
     * countdown is simply the maximum remaining transit window. */
    g_calib_remaining = LTIC_CAL_SECS;
#ifdef GPSDO_PPS_CAPTURE
    static LcDigitalTrace<LTIC_CAL_SECS> digital_trace;
    digital_trace.reset();
#endif
    uint32_t last_sequence = ltic_cal_sample().sequence;
    unsigned ramp_elapsed = 0;
    for (uint16_t t = 1; t <= LTIC_CAL_SECS; t++) {
        wait_secs_pwm(1, ramp_pwm);
        ramp_elapsed = t;
        const ltic_cal_sample_t sample = ltic_cal_sample();
        /* Independent of ADC validity and the 2 mV deduplication filter.
         * No blocking wait or logging for the intermediate snapshots. */
        if (rate_trace.consistent) {
            if (xSemaphoreTake(xFreqMutex, 0) == pdTRUE) {
                rate_trace.add(gFreq.fcount64, gFreq.ppscount,
                               gFreqSnap.fcount64 == gFreq.fcount64 &&
                               gFreqSnap.ppscount == gFreq.ppscount);
                xSemaphoreGive(xFreqMutex);
            } else ++rate_trace.missed;
        }
        const bool new_sample = sample.sequence != last_sequence;
        last_sequence = sample.sequence;
        if (!new_sample || !sample.voltage_ok || !isfinite(sample.voltage)) {
            /* Capture the actual rejected linear estimate, never the held
             * or fallback voltage. Use the same rail limits as primary LC.
             * No extra dedup of rejected PPS: preserve the exact A subset. */
            if (new_sample && sample.bend_ok && isfinite(sample.bend_voltage) &&
                sample.bend_voltage > 0.02f && sample.bend_voltage < 3.28f) {
                const float q = sample.bend_qerr_ok && isfinite(sample.bend_qerr_ns)
                              ? sample.bend_qerr_ns : NAN;
                shadow_append(sample.bend_voltage, q, t, true);
            }
            if (!new_sample) ++skipped_repeat;
            else if (sample.kept) ++skipped_held;
            else ++skipped_invalid;
            consec_rail = 0;
            continue;
        }
        const float v = sample.voltage, qerr = sample.qerr_ns;
        const bool qerr_ok = sample.qerr_ok && isfinite(qerr);
        if (v >= 3.28f || v <= 0.02f) {
            railed++;
            /* end-of-transit: sustained rail (either end) after real data */
            if (cnt >= 10 && ++consec_rail >= 8) { saturated = true; break; }
            v_prev = v; continue;
        }
        consec_rail = 0;
#ifdef GPSDO_PPS_CAPTURE
        // Same accepted PPS as the analog snapshot, before voltage dedup.
        // If a new sample arrived between reads, reject rather than join it
        // to the wrong voltage. No dependence on qErr or telemetry settings.
        const PpsLticSyncSample digital = gpsdo_pps_ltic_sync_sample();
        digital_trace.add(digital, sample.sequence, v, millis());
#endif
        if (v_prev >= 0.0f && fabsf(v - v_prev) <= 0.002f) continue;   /* dedup steps */
        if (cnt < 300) {
            s_v[cnt] = v; s_t[cnt] = t;
            s_qerr[cnt] = qerr_ok ? qerr : NAN;
            if (qerr_ok) ++saw_valid;
            shadow_append(v, s_qerr[cnt], t, false);
            cnt++;
        }
        if (v < vlow)  vlow  = v;
        if (v > vhigh) vhigh = v;
        v_prev = v;
        /* Live progress reports the most recently collected primary fit sample
         * and its paired qErr; deduplicated and railed readings are excluded. */
        {
            char vtxt[16], qtxt[16];
            cal_fmt_float(vtxt, sizeof(vtxt), (double)v, 3u);
            if (qerr_ok) cal_fmt_float(qtxt, sizeof(qtxt), qerr, 1u);
            else strcpy(qtxt, "n/a");
            calib_status_setf("transit %us: V=%s, samples=%u, qErr=%s",
                              (unsigned)t, vtxt, (unsigned)cnt, qtxt);
        }
    }

    /* Refine the sweep rate from the raw cumulative counter over the complete
     * ramp.  The two snapshots refer to GPSPPS capture points, so dividing
     * their count difference by the PPS difference gives the true average
     * OCXO frequency over exactly that interval. */
    uint64_t ramp_count1 = 0;
    uint32_t ramp_pps1 = 0;
    if (xSemaphoreTake(xFreqMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        ramp_count1 = gFreq.fcount64;
        ramp_pps1 = gFreq.ppscount;
        rate_trace.add(ramp_count1, ramp_pps1,
                       gFreqSnap.fcount64 == ramp_count1 &&
                       gFreqSnap.ppscount == ramp_pps1);
        xSemaphoreGive(xFreqMutex);
    } else {
        rate_trace.reject("final counter snapshot unavailable (mutex)");
    }

    const char *rate_fault = lc_validate_endpoint(rate_trace, ramp_count1,
                                                  ramp_pps1, ramp_elapsed,
                                                  ramp_endpoint_rate);
    if (rate_fault) {
        gpsdo_dac_write16(saved_pwm);
        gpsdo_logf(GPSDO_LOG_ERROR, "CAL",
                   "LTIC calibration failed: %s; sweep rate not verified, result not saved.",
                   rate_fault);
        gpsdo_logf(GPSDO_LOG_INFO, "CAL",
                   "LTIC counter coverage at failure: %u observations, %u duplicates, %u mutex misses; transit %u s, first/last PPS %lu/%lu.",
                   rate_trace.n, rate_trace.duplicates, rate_trace.missed, ramp_elapsed,
                   (unsigned long)rate_trace.pps0, (unsigned long)ramp_pps1);
        return;
    }

    const uint32_t dt = ramp_pps1 - rate_trace.pps0;
    phase_rate = ramp_endpoint_rate;
    rate_measured = true;
    const char *reason = lc_select_rate(rate_trace, dt, ramp_endpoint_rate, phase_rate);
    if (reason) {
        char rate[20]; cal_fmt_float(rate, sizeof(rate), phase_rate, 4u);
        gpsdo_logf(GPSDO_LOG_WARN, "CAL",
                   "LTIC sweep rate: %s ns/s over %lu PPS (validated endpoints; %s).",
                   rate, (unsigned long)dt, reason);
    } else {
        char rate[20]; cal_fmt_float(rate, sizeof(rate), phase_rate, 4u);
        gpsdo_logf(GPSDO_LOG_INFO, "CAL",
                   "LTIC sweep rate: %s ns/s over %lu PPS (counter regression).",
                   rate, (unsigned long)dt);
    }

    if (railed > 0)
        gpsdo_logf(GPSDO_LOG_INFO, "CAL",
                   "LTIC transit skipped %u railed samples.", (unsigned)railed);
    gpsdo_logf(GPSDO_LOG_INFO, "CAL",
               "LTIC transit collected %u fit samples; skipped %u held, %u invalid and %u repeated readings.",
               (unsigned)cnt, (unsigned)skipped_held, (unsigned)skipped_invalid,
               (unsigned)skipped_repeat);
    calib_status_setf("transit collected %u samples%s", (unsigned)cnt,
                      saturated ? "; saturation reached" : "");

    if (cnt < LTIC_CAL_MIN_POINTS) {
        gpsdo_log_event(GPSDO_LOG_ERROR, "CAL",
                        "LTIC calibration failed: too few usable transit points; previous calibration unchanged.");
        gpsdo_dac_write16(saved_pwm);
        return;
    }

    double span = (double)(vhigh - vlow);
    /* Direction of the transit is a BUILD property: depending on which PPS
     * starts and which stops the pulse, a rising OCXO frequency can either
     * widen or SHRINK the interval (seen on air: V fell 0.485→0.378 at a
     * positive rate). Detect the trend and take the 10 %/90 % crossings in
     * that direction — the maths is symmetric. */
    bool falling = false;
    if (cnt >= 4) {
        float head = 0, tail = 0; uint16_t q = cnt / 4;
        for (uint16_t i = 0; i < q; i++)          head += s_v[i];
        for (uint16_t i = cnt - q; i < cnt; i++)  tail += s_v[i];
        falling = (tail < head);
    }
    float v10 = falling ? (vhigh - 0.10f * (float)span) : (vlow + 0.10f * (float)span);
    float v90 = falling ? (vhigh - 0.90f * (float)span) : (vlow + 0.90f * (float)span);
    uint16_t t10 = 0, t90 = 0;
    for (uint16_t i = 0; i < cnt; i++) {
        if (falling) {
            if (!t10 && s_v[i] <= v10) t10 = s_t[i];
            if (!t90 && s_v[i] <= v90) { t90 = s_t[i]; break; }
        } else {
            if (!t10 && s_v[i] >= v10) t10 = s_t[i];
            if (!t90 && s_v[i] >= v90) { t90 = s_t[i]; break; }
        }
    }
    if (falling)
        gpsdo_log_event(GPSDO_LOG_INFO, "CAL", "LTIC detector transit direction: falling.");
    double range_ns = 0.0, nsv = 0.0, reference_v = (double)vlow + 0.5 * span;
    /* A first sample already beyond the retrospectively derived 10% point
     * implies a later excursion toward the start end of the ramp. The first
     * crossing is then not a trustworthy transit measurement. */
    const bool transit_start_ok = t10 > s_t[0];
    bool transit_ok = transit_start_ok && (t90 > t10) && (t90 - t10) >= 5;
    if (transit_ok && fabs(phase_rate) > 0.1)
        range_ns = fabs(phase_rate) * (double)(t90 - t10) / 0.8;

    /* --- Option D (universal): anchor at 0.632·Vsat + LOCAL-slope ns/V ----
     * ns/V from the whole-transit average (range/span) drifts ~20 % run to
     * run because the exponential ramp has no single slope and the arm parks
     * the phase at a random height. We instead read ns/V from the LOCAL slope
     * dV/dt in a narrow window around a fixed OPERATING POINT.
     *
     * That operating point is derived from the physics, not hard-coded. The
     * detector is an RC charge ramp, V(φ) = Vsat·(1 − e^(−φ/τ)), so the point
     * φ = τ — where V = Vsat·(1 − 1/e) = 0.632·Vsat — is a universal, per-board
     * anchor: the same fractional height on every exponential detector,
     * whatever its Vsat. (An earlier build hard-coded 1.85 V, which only worked
     * because Marek's and Dan Wiering's detectors both happen to have
     * Vsat ≈ 2.93 V → 0.632·Vsat ≈ 1.85 V. A detector with Vsat = 2.0 V would
     * anchor at 1.26 V and the fixed 1.85 V would miss its ramp entirely.)
     * We recover Vsat with a 1-D scan: for each candidate Vsat, linearise
     * y = −ln(1 − V/Vsat) against t and pick the Vsat with the lowest
     * regression residual. The first LC (or explicit LC R) determines
     * anchor = 0.632·Vsat. Ordinary recalibration retains the existing anchor
     * and fits sensitivity there, so uncertainty in Vsat does not move the
     * phase-lock voltage. Physics/derivation credit: GML-5.2.
     * Never save a fallback midpoint or whole-ramp sensitivity as a local
     * calibration if the chosen anchor cannot be measured. */
    int anchor_n = 0;
    double fitted_vsat = 0.0;
    double fitted_b = 0.0;  /* exponential fit coefficient [1/s] */
    bool anchor_from_vsat = false;
    struct RampFit {
        double vsat, b, anchor, nsv, rms_mv, candidate_vsat, candidate_anchor;
        int anchor_n;
        bool anchor_from_vsat;
        double model_a, model_b;  /* prediction on common data for fit selection */
    };
    const auto fit_ramp = [&](bool correct_saw, bool paired_only,
                              const float *s_v, const uint16_t *s_t,
                              const float *s_qerr, uint16_t cnt,
                              float vlow, float vhigh, double span) -> RampFit {
        RampFit fit = {};
        (void)vlow; (void)span;  /* model search still uses the original vhigh grid */
        /* Existing phase convention: raw phase increases with V and
         * corrected phase = raw phase - qErr. Therefore the measured V
         * belongs at t + qErr / signed raw-phase rate on the ideal ramp.
         * Use the observed ramp direction, not the frequency-error sign. */
        const double signed_rate = falling ? -fabs(phase_rate) : fabs(phase_rate);
        const auto sample_time = [&](uint16_t i) -> double {
            return (double)s_t[i] + (correct_saw ? (double)s_qerr[i] / signed_rate : 0.0);
        };
        const auto use_sample = [&](uint16_t i) -> bool {
            return !paired_only || isfinite(s_qerr[i]);
        };
        /* 1-D Vsat fit: minimise the residual of the linearised charge curve */
        double best_res = 1e300, best_vsat = 0.0;
        double best_a = 0.0, best_b = 0.0;
        for (double vs = (double)vhigh + 0.01; vs <= 3.30; vs += 0.01) {
            double sx = 0, sy = 0, sxx = 0, sxy = 0; int m = 0; bool ok = true;
            for (uint16_t i = 0; i < cnt; i++) {
                if (!use_sample(i)) continue;
                double v = (double)s_v[i];
                if (v >= vs) { ok = false; break; }
                double y = -log(1.0 - v / vs), x = sample_time(i);
                sx += x; sy += y; sxx += x * x; sxy += x * y; m++;
            }
            if (!ok || m < 5) continue;
            double den = (double)m * sxx - sx * sx;
            if (fabs(den) < 1e-9) continue;
            double B = ((double)m * sxy - sx * sy) / den;
            double A = (sy - B * sx) / (double)m;
            double res = 0.0;
            for (uint16_t i = 0; i < cnt; i++) {
                if (!use_sample(i)) continue;
                double v = (double)s_v[i];
                if (v >= vs) continue;
                double y = -log(1.0 - v / vs), x = sample_time(i);
                double e = y - (A + B * x); res += e * e;
            }
            if (res < best_res) { best_res = res; best_vsat = vs; best_a = A; best_b = B; }
        }
        /* All fits in this LC use the retained voltage if one exists.
         * On initial calibration or LC R use the original adaptive anchor.
         * Check coverage on the actual fit population, including qErr filtering. */
        const double anchor_v = retain_anchor ? retained_anchor : 0.63212 * best_vsat;
        fit.model_a = best_a;
        fit.model_b = best_b;
        fit.candidate_vsat = best_vsat;
        fit.candidate_anchor = anchor_v;
        fit.anchor = anchor_v;
        if (isfinite(best_vsat) && best_vsat > 0.0 && isfinite(anchor_v) &&
            anchor_v > 0.0 && anchor_v < best_vsat && isfinite(best_b) &&
            (falling ? best_b < -1e-9 : best_b > 1e-9)) {
            double sx = 0, sy = 0, sxx = 0, sxy = 0;
            double local_low = anchor_v, local_high = anchor_v;
            unsigned below = 0, above = 0;
            for (uint16_t i = 0; i < cnt; i++) {
                if (!use_sample(i)) continue;
                const double vv = (double)s_v[i];
                if (fabs(vv - anchor_v) <= LTIC_ANCHOR_WIN_V) {
                    const double tt = sample_time(i);
                    sx += tt; sy += vv; sxx += tt * tt; sxy += tt * vv; fit.anchor_n++;
                    if (vv < anchor_v) ++below;
                    if (vv > anchor_v) ++above;
                    local_low = fmin(local_low, vv);
                    local_high = fmax(local_high, vv);
                }
            }
            /* Retain the original 50 mV bracketing margin, but require
             * it in the local samples actually used, not just sweep extrema. */
            const double denom = (double)fit.anchor_n * sxx - sx * sx;
            if (fit.anchor_n >= 5 && below >= 2 && above >= 2 &&
                local_low <= anchor_v - 0.05 && local_high >= anchor_v + 0.05 &&
                fabs(denom) > 1e-9) {
                const double dvdt = ((double)fit.anchor_n * sxy - sx * sy) / denom;
                if (isfinite(dvdt) && (falling ? dvdt < -1e-6 : dvdt > 1e-6)) {
                    fit.nsv = fabs(phase_rate) / fabs(dvdt);
                    fit.vsat = best_vsat;
                    fit.b = best_b;
                    /* This flag now means a valid model AND a measured
                     * local slope at the chosen (possibly retained) anchor. */
                    fit.anchor_from_vsat = true;
                }
            }
        }
        if (!fit.anchor_from_vsat) fit.anchor_n = 0;
        /* Compare fits in the original voltage domain, not the transformed
         * domain whose scaling changes with fitted Vsat. */
        if (best_vsat > 0.0) {
            double sum = 0.0;
            unsigned used = 0;
            for (uint16_t i = 0; i < cnt; ++i) {
                if (!use_sample(i)) continue;
                const double pred = best_vsat * (1.0 - exp(-(best_a + best_b * sample_time(i))));
                const double e = (double)s_v[i] - pred;
                sum += e * e;
                ++used;
            }
            if (used > 0) fit.rms_mv = 1000.0 * sqrt(sum / (double)used);
        }
        return fit;
    };
    const RampFit raw = fit_ramp(false, false, s_v, s_t, s_qerr, cnt, vlow, vhigh, span);
    bool selected_corrected = false;
    RampFit selected = raw;
    /* Conservative initial coverage floor: no imputation of missing qErr.
     * Compare both fits on exactly the same paired sample set. The all-point
     * uncorrected fit remains the fallback if coverage/quality is insufficient. */
    const bool saw_ready = saw_requested && g_qerr_enable &&
                           saw_valid >= LTIC_CAL_MIN_POINTS &&
                           (unsigned)saw_valid * 10u >= (unsigned)cnt * 9u &&
                           rate_measured && isfinite(phase_rate) && fabs(phase_rate) > 0.1;
    if (saw_ready) {
        const RampFit raw_paired = saw_valid == cnt ? raw : fit_ramp(false, true, s_v, s_t, s_qerr, cnt, vlow, vhigh, span);
        const RampFit corrected = fit_ramp(true, true, s_v, s_t, s_qerr, cnt, vlow, vhigh, span);
        if (corrected.anchor_from_vsat && corrected.anchor_n >= 5 &&
            isfinite(corrected.nsv) && corrected.nsv > 20.0 && corrected.nsv < 5000.0 &&
            isfinite(corrected.b) && (falling ? corrected.b < -1e-9 : corrected.b > 1e-9) &&
            isfinite(corrected.rms_mv)) {
            if (!(raw_paired.candidate_vsat > 0.0) || !isfinite(raw_paired.rms_mv) ||
                corrected.rms_mv > raw_paired.rms_mv) {
                gpsdo_log_event(GPSDO_LOG_WARN, "CAL",
                                "LTIC sawtooth correction did not improve a comparable fit; using the uncorrected fit.");
            } else {
                selected = corrected;
                selected_corrected = true;
                char before[20], after[20];
                cal_fmt_float(before, sizeof(before), raw_paired.rms_mv, 2u);
                cal_fmt_float(after, sizeof(after), corrected.rms_mv, 2u);
                gpsdo_logf(GPSDO_LOG_INFO, "CAL",
                           "LTIC sawtooth correction applied to %u samples (RMS %s to %s mV).",
                           (unsigned)saw_valid, before, after);
            }
        } else {
            gpsdo_log_event(GPSDO_LOG_WARN, "CAL",
                            "LTIC sawtooth-corrected fit is unusable; using the uncorrected fit.");
        }
    } else if (saw_requested) {
        gpsdo_logf(GPSDO_LOG_WARN, "CAL",
                   "LTIC sawtooth correction unavailable (%u of %u usable pairs or no measured rate); using the uncorrected fit.",
                   (unsigned)saw_valid, (unsigned)cnt);
    } else {
        gpsdo_log_event(GPSDO_LOG_INFO, "CAL", "LTIC sawtooth correction disabled.");
    }
    /* Restore OCXO control before the additional regression. Calibration
     * remains active until the usual finalisation and persistence path. */
    gpsdo_dac_write16(saved_pwm);
    bool expanded_selected = false;
    const auto choose_expanded = [&]() {
        if (!rate_measured || !isfinite(phase_rate) || fabs(phase_rate) <= 0.1 ||
            !transit_ok || span <= 0.30 || span > 3.4 || !selected.anchor_from_vsat ||
            selected.anchor_n < 5 || !isfinite(selected.nsv) ||
            selected.nsv <= 20.0 || selected.nsv >= 5000.0 ||
            !isfinite(selected.model_b) ||
            (falling ? selected.model_b >= -1e-9 : selected.model_b <= 1e-9)) {
            gpsdo_log_event(GPSDO_LOG_INFO, "CAL",
                            "LTIC expanded fit unavailable: primary transit or model unusable.");
            return;
        }
        float shadow_low = vlow, shadow_high = vhigh;
        unsigned added_used = 0, primary_used = 0;
        for (uint16_t i = 0; i < shadow_cnt; ++i) {
            if (selected_corrected && !isfinite(s_shadow_qerr[i])) continue;
            if (s_shadow_extra[i]) {
                ++added_used;
                if (s_shadow_v[i] < shadow_low) shadow_low = s_shadow_v[i];
                if (s_shadow_v[i] > shadow_high) shadow_high = s_shadow_v[i];
            } else ++primary_used;
        }
        if (!added_used) {
            gpsdo_log_event(GPSDO_LOG_INFO, "CAL",
                            "LTIC expanded fit unavailable: no usable additional candidates.");
            return;
        }
        if (selected_corrected && (primary_used + added_used) * 10u < (unsigned)shadow_cnt * 9u) {
            gpsdo_log_event(GPSDO_LOG_INFO, "CAL",
                            "LTIC expanded fit unavailable: insufficient sawtooth pairs.");
            return;
        }
        const double shadow_span = (double)(shadow_high - shadow_low);
        const RampFit shadow = fit_ramp(selected_corrected, selected_corrected,
                                       s_shadow_v, s_shadow_t, s_shadow_qerr,
                                       shadow_cnt, shadow_low, shadow_high, shadow_span);
        const auto model_ok = [&](const RampFit &f) {
            return isfinite(f.candidate_vsat) && f.candidate_vsat > 0.0 &&
                   isfinite(f.model_a) && isfinite(f.model_b) &&
                   (falling ? f.model_b < -1e-9 : f.model_b > 1e-9) &&
                   isfinite(f.rms_mv);
        };
        if (!model_ok(selected) || !model_ok(shadow)) {
            gpsdo_log_event(GPSDO_LOG_INFO, "CAL",
                            "LTIC expanded fit unavailable: invalid exponential regression.");
            return;
        }
        /* Score both models on IDENTICAL observations, separately for the
         * accepted subset and the additional rejected subset. A's error on the
         * latter is out-of-fit; B's is in-fit. Neither is an independent truth. */
        double sse_a[2] = {}, sse_b[2] = {};
        unsigned score_n[2] = {};
        const double signed_rate = falling ? -fabs(phase_rate) : fabs(phase_rate);
        for (uint16_t i = 0; i < shadow_cnt; ++i) {
            if (selected_corrected && !isfinite(s_shadow_qerr[i])) continue;
            const double t = (double)s_shadow_t[i] +
                (selected_corrected ? (double)s_shadow_qerr[i] / signed_rate : 0.0);
            const double va = selected.candidate_vsat * (1.0 - exp(-(selected.model_a + selected.model_b * t)));
            const double vb = shadow.candidate_vsat * (1.0 - exp(-(shadow.model_a + shadow.model_b * t)));
            const unsigned k = s_shadow_extra[i] ? 1u : 0u;
            const double ea = (double)s_shadow_v[i] - va, eb = (double)s_shadow_v[i] - vb;
            sse_a[k] += ea * ea; sse_b[k] += eb * eb; ++score_n[k];
        }
        /* The expanded model may only replace A if it agrees with A and is
         * supported by the same data. These are conservative agreement limits,
         * not universal detector specifications. Do not change SAW mode here. */
        if (!score_n[0] || !score_n[1] || !isfinite(range_ns) || range_ns <= 0.0) return;
        const double rms_a = 1000.0 * sqrt(sse_a[0] / score_n[0]);
        const double rms_b = 1000.0 * sqrt(sse_b[0] / score_n[0]);
        const double rms_reject_a = 1000.0 * sqrt(sse_a[1] / score_n[1]);
        const double rms_all_a = 1000.0 * sqrt((sse_a[0] + sse_a[1]) / (score_n[0] + score_n[1]));
        const double rms_all_b = 1000.0 * sqrt((sse_b[0] + sse_b[1]) / (score_n[0] + score_n[1]));
        const float b10 = falling ? shadow_high - 0.10f * (float)shadow_span : shadow_low + 0.10f * (float)shadow_span;
        const float b90 = falling ? shadow_high - 0.90f * (float)shadow_span : shadow_low + 0.90f * (float)shadow_span;
        uint16_t first = 0, bt10 = 0, bt90 = 0;
        for (uint16_t i = 0; i < shadow_cnt; ++i) {
            /* Use consistent bounds: primary transit geometry includes even
             * unpaired primary points; extra points must be usable by B. */
            if (s_shadow_extra[i] && selected_corrected && !isfinite(s_shadow_qerr[i])) continue;
            if (!first) first = s_shadow_t[i];
            if (!bt10 && (falling ? s_shadow_v[i] <= b10 : s_shadow_v[i] >= b10)) bt10 = s_shadow_t[i];
            if (!bt90 && (falling ? s_shadow_v[i] <= b90 : s_shadow_v[i] >= b90)) bt90 = s_shadow_t[i];
        }
        const bool b_transit_ok = first && bt10 > first && bt90 > bt10 && bt90 - bt10 >= 5;
        const double b_range = b_transit_ok ? fabs(phase_rate) * (double)(bt90 - bt10) / 0.8 : 0.0;
        const double b_tau = fabs(phase_rate / shadow.model_b);
        const double b_local_tau = shadow.nsv * (shadow.vsat - shadow.anchor);
        const double ba = shadow.vsat - (double)b10, bb = shadow.vsat - (double)b90;
        /* Apply the existing local/whole-ramp sanity guard before selection,
         * so B cannot cause an otherwise avoidable whole-ramp fallback. */
        const double log_span = ba > 0.0 && bb > 0.0 ? log(ba / bb) : 0.0;
        const double expected_ratio = log_span > 1e-9 && shadow.vsat > shadow.anchor
            ? 0.8 * shadow_span / ((shadow.vsat - shadow.anchor) * log_span) : 0.0;
        const double actual_ratio = b_range > 0.0 ? shadow.nsv * shadow_span / b_range : 0.0;
        const char *reason = nullptr;
        if (!b_transit_ok || shadow_span <= 0.30 || shadow_span > 3.4 ||
            fabs(b_range / range_ns - 1.0) > 0.10)
            reason = "transit geometry inconsistent";
        else if (!shadow.anchor_from_vsat || shadow.anchor_n < 5 ||
                 !isfinite(shadow.nsv) || shadow.nsv <= 20.0 || shadow.nsv >= 5000.0 ||
                 !isfinite(b_local_tau) || b_local_tau <= 0.0 || !isfinite(b_tau) || b_tau <= 0.0 ||
                 fabs(b_local_tau / b_tau - 1.0) > 0.15 ||
                 (expected_ratio > 0.0 && (actual_ratio < 0.60 * expected_ratio || actual_ratio > 1.40 * expected_ratio)))
            reason = "local slope or timing model inconsistent";
        else if (fabs(shadow.nsv / selected.nsv - 1.0) > 0.05 ||
                 fabs(shadow.vsat / selected.vsat - 1.0) > 0.03 ||
                 fabs(b_tau / fabs(phase_rate / selected.model_b) - 1.0) > 0.05)
            reason = "calibration parameters differ from accepted-only fit";
        else if (!isfinite(rms_a) || !isfinite(rms_b) || !isfinite(rms_reject_a) ||
                 !isfinite(rms_all_a) || !isfinite(rms_all_b) ||
                 rms_b > rms_a + fmax(0.5, 0.10 * rms_a) ||
                 rms_reject_a > fmax(2.0 * rms_a, rms_a + 2.0) ||
                 rms_all_b > rms_all_a + 0.10)
            reason = "voltage residuals inconsistent";
        if (reason) {
            gpsdo_logf(GPSDO_LOG_WARN, "CAL",
                       "LTIC expanded fit declined: %s; using accepted samples only.", reason);
            return;
        }
        selected = shadow;
        vlow = shadow_low; vhigh = shadow_high; span = shadow_span;
        v10 = b10; v90 = b90; t10 = bt10; t90 = bt90; range_ns = b_range;
        gpsdo_logf(GPSDO_LOG_INFO, "CAL",
                   "LTIC expanded fit: %u accepted and %u recovered bend-rejected samples.",
                   primary_used, added_used);
        expanded_selected = true;
    };
    choose_expanded();
    if (!expanded_selected)
        gpsdo_log_event(GPSDO_LOG_INFO, "CAL", "LTIC fit uses accepted samples only.");
    if (selected.candidate_vsat > 0.0 && isfinite(selected.rms_mv)) {
        char rms[20]; cal_fmt_float(rms, sizeof(rms), selected.rms_mv, 2u);
        gpsdo_logf(GPSDO_LOG_INFO, "CAL", "LTIC voltage fit RMS: %s mV; %d local slope samples.",
                   rms, selected.anchor_n);
    }
    anchor_n = selected.anchor_n;
    fitted_vsat = selected.vsat;
    fitted_b = selected.b;
    anchor_from_vsat = selected.anchor_from_vsat;
    nsv = selected.nsv;
    reference_v = selected.anchor;
    if (selected.candidate_vsat > 0.0) {
        char vs[20], av[20];
        cal_fmt_float(vs, sizeof(vs), selected.candidate_vsat, 3u);
        cal_fmt_float(av, sizeof(av), selected.candidate_anchor, 4u);
        gpsdo_logf(GPSDO_LOG_INFO, "CAL",
                   "LTIC detector model: Vsat %s V, anchor %s V (%s).", vs, av,
                   retain_anchor ? "retained" : "new");
    }
    /* Sanity-check the local anchor slope against the fitted exponential
    * geometry.
    *
    * range_ns/span is not a bound on the local dphi/dV. For
    *
    *     V = Vsat * (1 - exp(-phi/tau))
    *
    * dphi/dV increases with voltage, and depending on how much of the ramp was
    * swept the anchor slope may legitimately be either above or below the
    * range/span value.
    *
    * Compare their RATIO with the ratio predicted by the fitted Vsat and the
    * exact 10%-90% geometry used above. Keep a generous tolerance because the
    * real detector is not an ideal single-pole exponential; this guard is only
    * intended to reject a grossly disturbed local fit. */
    if (nsv > 0.0 && anchor_from_vsat && span > 0.05 && range_ns > 0.0) {
        double avg_nsv = range_ns / span;

        double a = fitted_vsat - (double)v10;
        double b = fitted_vsat - (double)v90;

        if (avg_nsv > 0.0 && a > 0.0 && b > 0.0) {
            double log_span = log(a / b);

            if (log_span > 1e-9) {
                double expected_ratio =
                    (0.8 * span) /
                    ((fitted_vsat - reference_v) * log_span);

                double actual_ratio = nsv / avg_nsv;

                if (actual_ratio < 0.60 * expected_ratio ||
                    actual_ratio > 1.40 * expected_ratio) {

                    char actual[20], expected[20];
                    cal_fmt_float(actual, sizeof(actual), actual_ratio, 3u);
                    cal_fmt_float(expected, sizeof(expected), expected_ratio, 3u);
                    gpsdo_logf(GPSDO_LOG_WARN, "CAL",
                               "LTIC local slope ratio %s differs from model prediction %s; calibration cannot be saved.",
                               actual, expected);

                    nsv = avg_nsv;
                    anchor_n = 0;
                }
            }
        }
    }
    const bool timing_local_slope = anchor_n >= 5 && nsv > 0.0;
    if (nsv <= 0.0 && span > 0.05) {              /* fallback: whole-ramp avg */
        nsv = range_ns / span;
        gpsdo_log_event(GPSDO_LOG_WARN, "CAL",
                        "LTIC local slope unavailable; whole-ramp average is diagnostic only.");
    }
    {
        char rate[20]; cal_fmt_float(rate, sizeof(rate), phase_rate, 2u);
        gpsdo_logf(GPSDO_LOG_INFO, "CAL",
                   "LTIC transit: %u s to %u s at %s ns/s.",
                   (unsigned)t10, (unsigned)t90, rate);
    }

    /* Warn on substantial disagreement with the fitted RC model. This
     * diagnostic does not change the selected local sensitivity. */
    if (anchor_from_vsat && timing_local_slope && isfinite(fitted_b) &&
        fabs(fitted_b) > 1e-9 && fitted_vsat > reference_v) {
        const double tau_fit = fabs(phase_rate / fitted_b);
        const double tau_local = nsv * (fitted_vsat - reference_v);
        if (isfinite(tau_fit) && tau_fit > 0.0 && isfinite(tau_local)) {
            const double mismatch_pct = 100.0 * fabs(tau_local / tau_fit - 1.0);
            if (mismatch_pct > 15.0) {
                char pct[20]; cal_fmt_float(pct, sizeof(pct), mismatch_pct, 1u);
                gpsdo_logf(GPSDO_LOG_WARN, "CAL",
                           "LTIC local sensitivity differs from the detector model by %s%%; check calibration repeatability.", pct);
            }
        }
    }
    {
        char nsv_txt[20], reference_txt[20], span_txt[20], range_txt[20];
        cal_fmt_float(nsv_txt, sizeof(nsv_txt), nsv, 3u);
        cal_fmt_float(reference_txt, sizeof(reference_txt), reference_v, 4u);
        cal_fmt_float(span_txt, sizeof(span_txt), span, 3u);
        cal_fmt_float(range_txt, sizeof(range_txt), range_ns, 1u);
        gpsdo_logf(GPSDO_LOG_INFO, "CAL",
                   "LTIC result: %s ns/V, reference %s V, span %s V, range %s ns (%s).",
                   nsv_txt, reference_txt, span_txt, range_txt,
                   timing_local_slope ? "local anchor slope" : "whole-ramp average, not saved");
    }

    if (xSemaphoreTake(xFreqMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
        gFreq.flush_requested = true;
        xSemaphoreGive(xFreqMutex);
    }
    calib_status_setf("validating and saving detector calibration");

    {
        bool span_sane = span > 0.30 && span <= 3.4;   /* ramp: expect ~1.5-3 V */
        bool nsv_sane  = nsv > 20.0 && nsv < 5000.0;
        const bool anchor_ok = anchor_from_vsat && timing_local_slope &&
                               (!retain_anchor || reference_v == retained_anchor);
        if (span_sane && transit_ok && nsv_sane && rate_measured && anchor_ok) {
            /* LC measures both signs independently:
             *   phase_rate : dPhase/dt from the frequency measurement
             *   falling    : sign of dV/dt from the detector transit
             *
             * sign(dPhase/dV) is therefore the detector polarity.  Only a
             * fully passing LC may replace a previously known polarity. */
            const int8_t detected_polarity =
                ((phase_rate < 0.0) != falling) ? -1 : +1;

            LticCal_t cal = {};
            cal.ns_per_volt = (float)nsv;
            cal.reference_voltage_v = (float)reference_v;
            cal.range_ns    = (float)range_ns;
            cal.polarity = detected_polarity;
            /* Save the selected RC model, not an assumed 0.63212 ratio:
             * ordinary LC may retain an anchor from an earlier fit. The
             * time constant is obtained from the validated sweep rate and
             * the selected exponential fit coefficient. No PPS adjustment
             * is performed here. */
            if (isfinite(fitted_b) && fabs(fitted_b) > 1e-9)
                hw_cal_ltic_set_model(cal, fitted_vsat, fabs(phase_rate / fitted_b));

            PpsTimingCal_t pps_cal = {};
            pps_cal.reference_voltage_v = cal.reference_voltage_v;
#ifdef GPSDO_PPS_CAPTURE
            // Increasing OCXO frequency advances its PPS; digital delay
            // therefore has the opposite sign to the analog PWM-phase polarity.
            // Both paths fit the final reference voltage independently.
            {
                const LcDigitalFit fit = digital_trace.fit(false, cal.reference_voltage_v,
                                                           cal.ns_per_volt, -detected_polarity);
                lc_report_digital(fit, "PICPPS");
                if (fit.valid()) {
                    pps_cal.picpps_delay_ns = (float)fit.delay_ns;
                    pps_cal.picpps_valid = true;
                }
            }
            {
                const LcDigitalFit fit = digital_trace.fit(true, cal.reference_voltage_v,
                                                           cal.ns_per_volt, -detected_polarity);
                lc_report_digital(fit, "UTCPPS");
                if (fit.valid()) {
                    pps_cal.utcpps_delay_ns = (float)fit.delay_ns;
                    pps_cal.utcpps_valid = true;
                }
            }
#endif
            gpsdo_logf(GPSDO_LOG_INFO, "CAL",
                       "LTIC detector polarity: %d.", (int)cal.polarity);
            /* The models are logically separate but must be saved together.
             * Replace both digital results on every passing analog LC, even
             * if a fit failed or digital capture was not compiled in. A failed
             * analog LC never reaches this update. */
            const bool installed = hw_cal_set_lc(cal, pps_cal);
            const bool hw_cal_saved = installed && hw_cal_save();
#ifdef GPSDO_PPS_CAPTURE
            const PpsTimingCal_t current_pps = hw_cal_pps_timing();
            if (installed && (current_pps.picpps_valid || current_pps.utcpps_valid)) {
                if (hw_cal_saved)
                    gpsdo_log_event(GPSDO_LOG_INFO, "CAL", "Digital PPS timing calibration saved.");
                else
                    gpsdo_log_event(GPSDO_LOG_WARN, "CAL", "Digital PPS timing calibration available in RAM; saving failed.");
            }
#endif
            if (hw_cal_ltic_timing_valid()) {
                char tau[20], offset[20];
                cal_fmt_float(tau, sizeof(tau), g_ltic_cal.tau_ns, 1u);
                cal_fmt_float(offset, sizeof(offset), g_ltic_cal.timing_offset_ns, 1u);
                gpsdo_logf(GPSDO_LOG_INFO, "CAL",
                           "LTIC timing model: RC time constant %s ns, operating-point delay %s ns.",
                           tau, offset);
            } else {
                gpsdo_log_event(GPSDO_LOG_WARN, "CAL",
                                "LTIC timing model unavailable; detector calibration can still be used.");
            }

            /* Valid in RAM is enough to operate this boot. A save failure is
             * reported separately and will cause calibration to be retried on
             * the next boot, but it is not a detector-calibration failure. */
            s_lc_last_passed = installed && hw_cal_ltic_valid();

            if (!installed)
                gpsdo_log_event(GPSDO_LOG_ERROR, "CAL", "LTIC calibration result could not be installed.");
            else if (hw_cal_saved)
                gpsdo_log_event(GPSDO_LOG_INFO, "CAL",
                                "LTIC calibration passed and was saved.");
            else
                gpsdo_log_event(GPSDO_LOG_WARN, "CAL",
                                "LTIC calibration passed, but saving the calibration failed.");
        } else {
            char reason[160] = "";
            if (!span_sane)     strncat(reason, "voltage span too small; ", sizeof(reason) - strlen(reason) - 1u);
            if (!transit_start_ok) strncat(reason, "10% crossing not bracketed at transit start; ", sizeof(reason) - strlen(reason) - 1u);
            else if (!transit_ok) strncat(reason, "no clean 10-90% transit; ", sizeof(reason) - strlen(reason) - 1u);
            if (!anchor_ok)     strncat(reason, "operating point or local slope not validated; ", sizeof(reason) - strlen(reason) - 1u);
            if (!nsv_sane)      strncat(reason, "slope implausible; ", sizeof(reason) - strlen(reason) - 1u);
            if (!rate_measured) strncat(reason, "sweep rate not measured; ", sizeof(reason) - strlen(reason) - 1u);
            gpsdo_logf(GPSDO_LOG_WARN, "CAL",
                       "LTIC calibration result is weak: %scheck detector/RC and re-run LC; result was not saved.",
                       reason);
        }
    }
}

/* Preserve a valid previous calibration after a failed recalibration.
 * If no usable calibration exists, fall back to frequency-only Algorithm 0.
 * Never overwrite the previous flash record on failure. */
static void handle_lc_failure(void)
{
    if (s_lc_last_passed)
        return;

    /* A re-calibration failure does not invalidate calibration that was
     * valid before this LC attempt. Restore the runtime values and validity
     * flag through the normal setter. The saved flash record is untouched. */
    if (s_lc_previous_valid) {
        if (!hw_cal_set_ltic(s_lc_previous)) {
            gpsdo_log_event(
            GPSDO_LOG_ERROR, "CAL",
            "Previous valid LTIC calibration could not be restored after failed recalibration.");
        } else {
            gpsdo_log_event(
            GPSDO_LOG_WARN, "CAL",
            "LTIC recalibration failed; keeping the previous valid calibration.");
            return;
        }
    }

    /* No valid LC existed before this attempt (or restoration unexpectedly
     * failed): retain the existing safe fallback behavior. */
    g_ltic_cal.ns_per_volt = 0.0f;
    g_ltic_cal.reference_voltage_v = 0.0f;
    g_ltic_cal.range_ns    = 0.0f;
    g_ltic_cal.polarity    = 0;
    hw_cal_ltic_clear_timing();
    hw_cal_pps_clear();

    gpsdo_log_event(GPSDO_LOG_ERROR, "CAL",
                    "LTIC calibration failed; Algorithms 11-13 are unavailable for this boot.");

    uint8_t old_algo = 0;
    if (xSemaphoreTake(xCtrlMutex, portMAX_DELAY) == pdTRUE) {
        old_algo = gCtrl.active_algo;
        if (old_algo >= 11u && old_algo <= 13u)
            gCtrl.active_algo = 0u;
        xSemaphoreGive(xCtrlMutex);
    }

    if (old_algo >= 11u && old_algo <= 13u) {
        gpsdo_log_event(GPSDO_LOG_WARN, "CAL",
                        "Falling back to Algorithm 0 (frequency-only control).");
        algo_request_restart();
    }
}
#endif /* GPSDO_LTIC */

/* ---- OCXO warmup ------------------------------------------------------ */
static void do_warmup(void)
{
    /* OCXO warmup pre-check.
     * ControlTask starts at a higher priority than SensorTask, so give the
     * sensor task a brief chance to publish its first temperature before
     * deciding that the oscillator is cold. Usually this takes one yield;
     * one second is only the safety ceiling if the reading is unavailable. */
    extern float g_ocxo_temp;
    const float OCXO_WARM_TEMP_C = 51.0f;

    for (uint8_t n = 0; n < 20u && g_ocxo_temp == 0.0f; n++)
        vTaskDelay(pdMS_TO_TICKS(50));

    bool warmup_ended_hot = (g_ocxo_temp >= OCXO_WARM_TEMP_C);

    if (!warmup_ended_hot) {
        gpsdo_logf(GPSDO_LOG_INFO, "OCXO",
                   "Warming up; maximum %us.",
                   (unsigned)OCXO_WARMUP_SECS);
        g_warmup_active = true;

        /* vTaskDelayUntil (not vTaskDelay) so each tick is a true 1 s apart: the
         * ADC sampling below plus any preemption would otherwise be ADDED to the
         * delay, and the countdown would run slower than the clock — 300 displayed
         * seconds taking noticeably longer than 300 real ones. */
        TickType_t wake = xTaskGetTickCount();

        for (uint16_t i = OCXO_WARMUP_SECS; i > 0; i--) {
            g_warmup_remaining = i;

            /* Temperature is the authority. A warm reboot should not
             * force an already-hot 53 C oscillator through the fixed
             * startup delay again. Zero/unavailable temperature simply
             * leaves the original countdown as the safety fallback. */
            if (g_ocxo_temp >= OCXO_WARM_TEMP_C) {
                warmup_ended_hot = true;
                break;
            }

            /* Keep the analogue readings live while we wait. Warmup runs BEFORE the
             * control task's main loop, which is where Vctl/Vcc/Vdd are normally
             * sampled — so without this the displays showed 0.000 V for the whole
             * warmup (the ADC averages had never been filled). Same pattern as
             * wait_secs_pwm() uses during calibration. */
            vTaskSuspendAll();
            int16_t wu_vctl = movavg_update(&s_avg_vctl,
                                            read_vctl_adc_settled());
#ifdef GPSDO_VCC
            int16_t wu_vcc = movavg_update(&s_avg_vcc,
                                           (int16_t)analogRead(PIN_VCC_DIV2));
#endif
#ifdef GPSDO_VDD
            int16_t wu_vdd = movavg_update(&s_avg_vdd,
                                           (int16_t)analogRead(AVREF));
#endif
            xTaskResumeAll();

            if (xSemaphoreTake(xCtrlMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                gCtrl.avg_vctl_adc = wu_vctl;
#ifdef GPSDO_VCC
                gCtrl.avg_vcc_adc = wu_vcc;
#endif
#ifdef GPSDO_VDD
                gCtrl.avg_vdd_adc = wu_vdd;
#endif
                xSemaphoreGive(xCtrlMutex);
            }

            vTaskDelayUntil(&wake, pdMS_TO_TICKS(1000));
        }
    }

    g_warmup_remaining = 0;

    /* Measurements collected while the OCXO is warming must not qualify the
     * oscillator for discipline. Keep GPS/PPS processing alive, but start the
     * frequency qualification window fresh from the warmed oscillator.
     *
     * Invalidate the published snapshot immediately as well as requesting the
     * real ring-buffer flush. This prevents a stale full100=true from briefly
     * allowing WARMUP -> DISCIPLINE before FreqRelayTask services the flush. */
    if (xSemaphoreTake(xFreqMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
        gFreq.flush_requested = true;

        gFreqSnap.calcfreq64  = 0;
        gFreqSnap.calcfreqint = 0;
        gFreqSnap.avg10       = 0.0;
        gFreqSnap.avg100      = 0.0;
        gFreqSnap.avg1000     = 0.0;
        gFreqSnap.avg10000    = 0.0;
        gFreqSnap.avg20000    = 0.0;
        gFreqSnap.full10      = false;
        gFreqSnap.full100     = false;
        gFreqSnap.full1000    = false;
        gFreqSnap.full10000   = false;
        gFreqSnap.full20000   = false;
        gFreqSnap.ppscount    = 0;

        xSemaphoreGive(xFreqMutex);
    }

    g_warmup_active = false;
    xEventGroupSetBits(xSysEvents, EVT_OCXO_WARM);

    if (warmup_ended_hot) {
        // Avoid %f here: the embedded printf path may be built without
        // floating-point formatting support. Log integer tenths instead.
        int temp_tenths = (int)(g_ocxo_temp * 10.0f +
                                (g_ocxo_temp >= 0.0f ? 0.5f : -0.5f));
        int temp_whole = temp_tenths / 10;
        unsigned temp_frac = (unsigned)(
            temp_tenths < 0 ? -(temp_tenths % 10) : (temp_tenths % 10));

        gpsdo_logf(GPSDO_LOG_INFO, "OCXO",
                   "Warm at %d.%uC; warmup complete.",
                   temp_whole, temp_frac);
    } else {
        gpsdo_log_event(GPSDO_LOG_INFO, "OCXO",
                        "Warmup complete after maximum delay.");
    }
}

/* ---- Control task ----------------------------------------------------- */
#ifdef GPSDO_PICDIV
/* Automatic reference recovery normally preserves the running PICPPS.
 * Algorithm 0 has no phase loop, so after a recovered reference it gets
 * one delayed picDIV re-arm, but only after frequency has re-qualified.
 *
 * Keep these two values identical to the ACQ -> FLCK entry rule in
 * gpsdo_control_state.cpp. This recovery behavior is intentionally separate
 * from lock-state semantics. */
static bool     s_algo0_rearm_pending = false;
static uint32_t s_algo0_freq_good_since_ms = 0u;
static const double   ALGO0_REARM_FREQ_ERR_HZ = 0.02;
static const uint32_t ALGO0_REARM_FREQ_GOOD_MS = 30000u;
#endif

static bool s_reference_recovery_log_pending = false;

static void log_reference_recovery_handoff(double avg100, uint8_t algo)
{
    const double freq_hz = avg100 - (double)BASE_FREQ;
    const long freq_mhz =
        (long)(freq_hz * 1000.0 + (freq_hz >= 0.0 ? 0.5 : -0.5));

    const char freq_sign = (freq_mhz < 0) ? '-' : '+';
    const unsigned long freq_abs_mhz =
        (unsigned long)(freq_mhz < 0 ? -freq_mhz : freq_mhz);
    const unsigned long freq_whole = freq_abs_mhz / 1000UL;
    const unsigned long freq_frac  = freq_abs_mhz % 1000UL;

#ifdef GPSDO_LTIC
    switch (algo) {
        case 11: {
            const double ph = (double)g_lars_phase_filt;
            const long ph_ns = (long)(ph + (ph >= 0.0 ? 0.5 : -0.5));

            gpsdo_logf(
                GPSDO_LOG_INFO, "GPS",
                "Reference recovered; frequency %c%lu.%03lu Hz, "
                "Algorithm 11 Ph %+ld ns; returning control.",
                freq_sign, freq_whole, freq_frac, ph_ns);
            return;
        }

        case 12: {
            double ph = 0.0;
            if (mlacc_phase_mean(&ph)) {
                const long ph_ns =
                    (long)(ph + (ph >= 0.0 ? 0.5 : -0.5));

                gpsdo_logf(
                    GPSDO_LOG_INFO, "GPS",
                    "Reference recovered; frequency %c%lu.%03lu Hz, "
                    "Algorithm 12 Ph %+ld ns; returning control.",
                    freq_sign, freq_whole, freq_frac, ph_ns);
            } else {
                gpsdo_logf(
                    GPSDO_LOG_INFO, "GPS",
                    "Reference recovered; frequency %c%lu.%03lu Hz, "
                    "Algorithm 12 Ph unavailable; returning control.",
                    freq_sign, freq_whole, freq_frac);
            }
            return;
        }

        case 13: {
            kf_stats_t k = {};
            kf_get_stats(&k);

            const double ph = (double)k.phase_ns;
            const long ph_ns = (long)(ph + (ph >= 0.0 ? 0.5 : -0.5));

            gpsdo_logf(
                GPSDO_LOG_INFO, "GPS",
                "Reference recovered; frequency %c%lu.%03lu Hz, "
                "Algorithm 13 Ph %+ld ns; returning control.",
                freq_sign, freq_whole, freq_frac, ph_ns);
            return;
        }

        default:
            break;
    }
#endif

    gpsdo_logf(
        GPSDO_LOG_INFO, "GPS",
        "Reference recovered; frequency %c%lu.%03lu Hz; "
        "returning control to Algorithm %u.",
        freq_sign, freq_whole, freq_frac, (unsigned)algo);
}

/* Keep calibration busy through result installation, persistence and failure
 * recovery. In particular, a CLI write must not invalidate an in-flight LC
 * result or race the shared CT/LTIC/digital flash record. */
static void calibration_finished(EventBits_t request)
{
    g_calib_remaining = 0;
    g_calib_kind = CALIB_NONE;
    g_calib_active = false;
    xEventGroupClearBits(xSysEvents, request);
}

/* Control owns the reference transition, not the GPS UART task. Keep
 * averaging/calibration/discipline paused until the receiver transaction and
 * a conservative sequence of consecutive PPS intervals have completed. */
static void service_pps_timing(bool reference_ok)
{
    static PptSettleGuard settle = {};
    static bool settling = false;
    if (g_pps_timing_transition) {
        if (gpsdo_pps_timing_busy() || (xEventGroupGetBits(xSysEvents) & EVT_TUNNEL_MODE)) {
            settling = false;
            return;
        }
        if (!settling) {
            settle.start(gUpPpsMs);
            settling = true;
        }
        if (!settle.observe(millis(), gUpPpsMs, reference_ok)) return;
        // Relay has discarded all transition intervals; the next valid count
        // starts a new average. Re-seed existing algorithms, no math changes.
        algo_request_restart();
        health_reset();
        g_pps_timing_transition = false;
        settling = false;
        gpsdo_log_event(GPSDO_LOG_INFO, "GPS",
                        "GPSPPS timing settled; rebuilding frequency averages.");
        return;
    }
    if (!reference_ok || g_calib_active || g_calib_edit_active || g_warmup_active ||
        s_arm_active || gpsdo_pps_timing_busy() ||
        (xEventGroupGetBits(xSysEvents) & (EVT_NEED_CT | EVT_NEED_LTIC_CAL | EVT_ARM_PICDIV | EVT_TUNNEL_MODE)))
        return;
    const PpsOffsetPlan plan = gpsdo_pps_timing_plan(hw_cal_pps_timing());
    if (!gpsdo_pps_timing_check_update(plan.receiver_ns)) return;
    // Publish the guard before GPS can write or FreqRelay can consume a step.
    g_pps_timing_transition = true;
    if (!gpsdo_pps_timing_apply(plan.receiver_ns)) {
        g_pps_timing_transition = false;
        return;
    }
    gpsdo_log_event(GPSDO_LOG_INFO, "GPS",
                    "Changing GPSPPS timing; pausing discipline and frequency averaging.");
}

void vControlTask(void *pvParameters)
{
    (void)pvParameters;

    /* ---- Warmup — runs whenever enabled (WU 1, default). A valid EEPROM
     * used to skip it silently, but a cold OCXO after power-on drifts
     * thermally for minutes regardless of stored settings; the recalled PWM
     * is already applied, so the oven warms at its proper operating point.
     * Operators who restart often can disable with `WU 0` + `ES`. ---- */
    if (g_warmup_enable)
        do_warmup();
    else
        xEventGroupSetBits(xSysEvents, EVT_OCXO_WARM);

    /* Automatic board calibration is attempted once per boot, and only with
     * a usable GPS/PPS reference. CT must succeed before LC is attempted.
     * Manual CT/LC commands continue to use the same event bits below. */
    bool auto_ct_attempted = false;
#ifdef GPSDO_LTIC
    bool auto_lc_attempted = false;
    bool auto_pps_lc_checked = false;
#endif

    for (;;)
    {
        bool fix_ok = false;
        if (xSemaphoreTake(xGpsMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            fix_ok = gGps.pos_valid;
            xSemaphoreGive(xGpsMutex);
        }
        const uint32_t last_pps_ms = gUpPpsMs;
        const bool pps_ok =
            (last_pps_ms != 0u) &&
            ((uint32_t)(millis() - last_pps_ms) < PPS_LOST_TIMEOUT_MS);
        const bool calibration_reference_ok = fix_ok && pps_ok;
        service_pps_timing(calibration_reference_ok);

        if (!g_pps_timing_transition && !auto_ct_attempted &&
            !hw_cal_k_valid() &&
            calibration_reference_ok) {
            auto_ct_attempted = true;
            gpsdo_log_event(GPSDO_LOG_INFO, "CAL",
                            "No valid CT calibration found; starting CT automatically.");
            xEventGroupSetBits(xSysEvents, EVT_NEED_CT);
        }

        if (!g_pps_timing_transition && (xEventGroupGetBits(xSysEvents) & EVT_NEED_CT)) {
            if (g_calib_edit_active) {
                vTaskDelay(pdMS_TO_TICKS(10));
                continue;
            }
            do_calibrate_tune();
            calibration_finished(EVT_NEED_CT);
            continue;  // refresh the GPS reference before LC
        }

#ifdef GPSDO_LTIC
        /* CT provides the plant slope used by LC, so never auto-run LC first.
         * Check missing digital calibration once per boot (or newly enabled
         * AUTO). Do not loop if an independent digital fit fails. A deliberate
         * manual LTIC edit later invalidates the offset but is not overwritten
         * by a surprise automatic LC in the same operating session. */
        if (!g_ppt_auto) auto_pps_lc_checked = false;
#ifdef GPSDO_PPS_CAPTURE
        const bool capture_enabled = true;
#else
        const bool capture_enabled = false;
#endif
        const bool phase_control = gCtrl.active_algo >= 11u && gCtrl.active_algo <= 13u;
        bool digital_missing = false;
        if (!g_pps_timing_transition && !auto_pps_lc_checked && !g_calib_edit_active && calibration_reference_ok &&
            hw_cal_k_valid() && ppt_auto_lc_eligible(g_ppt_auto, phase_control,
                gpsdo_pps_timing_supported(), capture_enabled)) {
            auto_pps_lc_checked = true;
            digital_missing = !hw_cal_pps_timing().utcpps_valid;
        }
        const bool analog_missing = !hw_cal_ltic_valid();
        if (!g_pps_timing_transition && hw_cal_k_valid() && calibration_reference_ok &&
            ((analog_missing && !auto_lc_attempted) || (!analog_missing && digital_missing))) {
            auto_lc_attempted = true;
            gpsdo_log_event(GPSDO_LOG_INFO, "CAL", !hw_cal_ltic_valid()
                ? "No valid LTIC calibration found; starting LC automatically."
                : "UTCPPS delay measurement missing; starting LC automatically.");
            xEventGroupSetBits(xSysEvents, EVT_NEED_LTIC_CAL);
        }

        if (!g_pps_timing_transition && (xEventGroupGetBits(xSysEvents) & EVT_NEED_LTIC_CAL)) {
            if (g_calib_edit_active) {
                vTaskDelay(pdMS_TO_TICKS(10));
                continue;
            }
            auto_lc_attempted = true;
            if (g_ppt_auto) auto_pps_lc_checked = true;
            do_ltic_calibrate();
            if (!s_lc_last_passed)
                handle_lc_failure();
            else {
                gpsdo_pps_timing_retry();
                if (g_ppt_auto && phase_control && gpsdo_pps_timing_supported() &&
                    !hw_cal_pps_timing().utcpps_valid)
                    gpsdo_log_event(GPSDO_LOG_WARN, "CAL",
                                    "UTCPPS delay measurement unavailable; continuing without automatic compensation.");
            }
            calibration_finished(EVT_NEED_LTIC_CAL);
            // Re-evaluate the freshly installed delay before any discipline.
            continue;
        }
#endif

        /* ---- picDIV arm sequence ----------------------------------------
         *
         * Per picDIV spec (PD11/PD13/PD17): holding Arm (pin 4) LOW for
         * >1 s stops the divider; it then synchronizes its output to the
         * next rising edge of Sync (pin 5), which is wired to GPS 1PPS.
         *
         * Critical conditions checked here:
         *  1. GPS fix must be present — with no 1PPS on Sync the divider
         *     stays stopped forever (dead output).  Arming is deferred
         *     until fix returns (event bit stays set).
         *  2. A dedicated bool flag (not the timestamp) tracks the pulse,
         *     avoiding a stuck-LOW edge case at millis() wrap.
         *  3. Arm LOW duration: PICDIV_ARM_MS (1001 ms) checked on a
         *     200 ms loop → actual LOW time 1.0–1.2 s, per spec.
         *
         * NOTE on long-term sync: the picDIV output is phase-coherent
         * frequency — phase performs a random walk and the picDIV 1PPS
         * bound phase, or re-arm (AP) when drift accumulates.
         * ---------------------------------------------------------------- */
#ifdef GPSDO_PICDIV
        if (!g_pps_timing_transition) service_picdiv_arm();
#else
        if (!g_pps_timing_transition && (xEventGroupGetBits(xSysEvents) & EVT_ARM_PICDIV))
            xEventGroupClearBits(xSysEvents, EVT_ARM_PICDIV);
#endif
        /* ---- ADC readings ---- */
        {
            /* SCHEDULER SUSPENDED FOR THE CONVERSIONS. These share ADC1 with
             * the LTIC phase read on PA1, and the core's analogRead()
             * reconfigures the channel on a shared handle without any
             * interlock - see the long note in ltic_read_fast(). Preempting
             * that read corrupts a phase measurement; being preempted here
             * corrupted this average, visibly: 1.800 V -> 1.620 V, exactly
             * 0.9x, which is one conversion returning zero into a 10-deep
             * moving average, seven times in the 03.09 10:08 capture.
             *
             * Keep this section short: while the scheduler is suspended the
             * LTIC phase task cannot run, so diagnostic ADC bursts do not belong
             * here.  The Vctl helper's median rejects the observed impulsive
             * conversion errors instead. */
            vTaskSuspendAll();

            int16_t raw = read_vctl_adc_settled();
            int16_t avg_vctl = movavg_update(&s_avg_vctl, raw);

#ifdef GPSDO_VCC
            raw = (int16_t)analogRead(PIN_VCC_DIV2);
            int16_t avg_vcc = movavg_update(&s_avg_vcc, raw);
#else
            int16_t avg_vcc = 0;
#endif
#ifdef GPSDO_VDD
            raw = (int16_t)analogRead(AVREF);
            int16_t avg_vdd = movavg_update(&s_avg_vdd, raw);
#else
            int16_t avg_vdd = 0;
#endif
            xTaskResumeAll();
            if (xSemaphoreTake(xCtrlMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                gCtrl.avg_vctl_adc = avg_vctl;
                gCtrl.avg_vcc_adc  = avg_vcc;
                gCtrl.avg_vdd_adc  = avg_vdd;
                xSemaphoreGive(xCtrlMutex);
            }
        }

        /* ---- Auto-holdover: engage on GPS timing loss, disengage on recovery ----
         * A usable GPS reference requires both a valid position state and a recent
         * physical 1PPS on PB10. The reference-valid state below therefore
         * must not be confused with the navigation fix alone.
         *
         * Loss qualification:
         *   no PPS for PPS_LOST_TIMEOUT_MS -> enter auto-holdover
         *
         * Recovery qualification:
         *   while in auto-holdover, require continuously arriving PPS edges for
         *   PPS_LOST_TIMEOUT_MS before leaving holdover. A gap longer than
         *   PICDIV_PPS_FRESH_MS resets the recovery qualification.
         *
         * Initial acquisition after boot remains immediate.
         */
        {
            static bool     prev_ref_valid       = false;
            static bool     discipline_established = false;
            static uint32_t recovery_start_ms    = 0;
            static uint32_t recovery_last_pps_ms = 0;

            bool pos_valid = false;
            if (xSemaphoreTake(xGpsMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                pos_valid = gGps.pos_valid;
                xSemaphoreGive(xGpsMutex);
            }

            uint32_t now_ms      = millis();
            uint32_t last_pps_ms = gUpPpsMs;

            bool pps_recent =
                (last_pps_ms != 0u) &&
                ((now_ms - last_pps_ms) < PPS_LOST_TIMEOUT_MS);

            bool ref_valid = pos_valid && pps_recent;

            bool freq_ready = false;
            if (xSemaphoreTake(xFreqMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                freq_ready = gFreq.full100 && !g_pps_timing_transition;
                xSemaphoreGive(xFreqMutex);
            }

            bool auto_ho = false;
            uint8_t active_algo = 0xFFu;
            if (xSemaphoreTake(xCtrlMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                auto_ho = gCtrl.holdover_auto;
                active_algo = gCtrl.active_algo;
                xSemaphoreGive(xCtrlMutex);
            }

            if (!auto_ho) {
                /* Normal operation / initial acquisition. */
                recovery_start_ms    = 0;
                recovery_last_pps_ms = 0;

                if (ref_valid && freq_ready && !g_warmup_active && !g_calib_active)
                    discipline_established = true;

                if (prev_ref_valid && !ref_valid) {
                    if (discipline_established) {
                        /* We previously reached discipline: preserving the
                         * last known-good control state is real holdover. */
                        if (xSemaphoreTake(xCtrlMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                            gCtrl.holdover_mode = true;
                            gCtrl.holdover_auto = true;
                            xSemaphoreGive(xCtrlMutex);
                        }
#ifdef GPSDO_PICDIV
                        s_algo0_rearm_pending = false;
                        s_algo0_freq_good_since_ms = 0u;
#endif

                        gpsdo_log_event(GPSDO_LOG_WARN, "GPS",
                                        "GPS reference lost; automatic holdover engaged.");
                        s_reference_recovery_log_pending = false;
                    }
                    /* Before first discipline this is acquisition loss, not
                     * holdover; control state falls back to WAIT_GPS/WAIT_PPS. */
                    prev_ref_valid = false;

                } else if (!prev_ref_valid && ref_valid) {
                    /* First usable GPS reference after startup — no recovery delay needed. */
#ifdef GPSDO_PICDIV
                    xEventGroupSetBits(xSysEvents, EVT_ARM_PICDIV);
#endif
                    gpsdo_log_event(GPSDO_LOG_INFO, "GPS",
                                    "GPS reference acquired.");
                    prev_ref_valid = true;

                } else {
                    prev_ref_valid = ref_valid;
                }

            } else {
                /* Auto-holdover is active. Qualify recovery from actual new
                 * physical PPS edges, not merely from a fresh timestamp. */

                if (pos_valid && last_pps_ms != 0u &&
                    last_pps_ms != recovery_last_pps_ms) {

                    if (recovery_last_pps_ms == 0u ||
                        (last_pps_ms - recovery_last_pps_ms) >
                            PICDIV_PPS_FRESH_MS) {
                        /* First returning PPS, or sequence was broken. */
                        recovery_start_ms = last_pps_ms;
                    }

                    recovery_last_pps_ms = last_pps_ms;
                }

                /* If the returning PPS stream stops, abandon qualification. */
                if (recovery_start_ms != 0u &&
                    (now_ms - recovery_last_pps_ms) >
                        PICDIV_PPS_FRESH_MS) {
                    recovery_start_ms = 0;
                }

                bool recovery_ok =
                    pos_valid &&
                    recovery_start_ms != 0u &&
                    (recovery_last_pps_ms - recovery_start_ms) >=
                        PPS_LOST_TIMEOUT_MS;

                if (recovery_ok) {
                    if (xSemaphoreTake(xCtrlMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                        gCtrl.holdover_mode = false;
                        gCtrl.holdover_auto = false;
                        xSemaphoreGive(xCtrlMutex);

                        /* Report the qualified reference separately from the
                         * later handoff to the disciplining algorithm. Some
                         * frequency samples may already have been collected
                         * during PPS qualification. */
                        gpsdo_log_event(GPSDO_LOG_INFO, "GPS", freq_ready
                            ? "GPS reference restored; frequency average available."
                            : "GPS reference restored; rebuilding frequency average.");
                    }

#ifdef GPSDO_PICDIV
                    /* Preserve PICPPS for phase-capable algorithms. Algorithm 0
                     * cannot steer phase, so queue one re-arm after its frequency
                     * has met the normal FLCK entry condition. */
                    s_algo0_rearm_pending = (active_algo == 0u);
                    s_algo0_freq_good_since_ms = 0u;
#endif

                    s_reference_recovery_log_pending = true;

                    prev_ref_valid       = true;
                    recovery_start_ms    = 0;
                    recovery_last_pps_ms = 0;
                } else {
                    /* Do not let individual returning pulses look like a full
                     * recovery to the transition detector. */
                    prev_ref_valid = false;
                }
            }

            /* ---- Timezone: recompute the UTC→local offset.
             * Cheap (5 Hz, pure arithmetic) and re-run every pass so a DST
             * transition takes effect on its own, without a reboot. All
             * three modes land here; only AUTO_EU actually looks at the
             * position, but resolving centrally means g_time_offset_min has
             * exactly one writer. Manual mode needs no fix — the user gave
             * us the number. */
            if (ref_valid || g_tz_mode == TZ_MODE_MANUAL) {
                float lat = 0, lon = 0;
                uint8_t  gd = 0, gmo = 0, gh = 0, gmi = 0; uint16_t gy = 0;
                bool tvalid = (g_tz_mode == TZ_MODE_MANUAL);
                if (xSemaphoreTake(xGpsMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                    lat = gGps.lat;  lon = gGps.lon;
                    gd  = gGps.day;  gmo = gGps.month;
                    gy  = gGps.year; gh  = gGps.hours; gmi = gGps.mins;
                    tvalid = tvalid || gGps.valid;
                    xSemaphoreGive(xGpsMutex);
                }
                if (tvalid)
                    g_time_offset_min = tz_resolve(lat, lon, gd, gmo, gy, gh, gmi);
            }
        }

        /* ---- Frequency averaging ---- */
        {
            bool adjust = false;
            uint32_t pps = 0;
            uint8_t  algo = 0;
            uint16_t old_pwm = 0;
            bool holdover = false;
            bool full100 = false;
            double avg100 = 0.0;

            if (xSemaphoreTake(xFreqMutex, pdMS_TO_TICKS(20)) == pdTRUE) {
                gpsdo_calc_averages(&gFreq);
                adjust  = gFreq.must_adjust && gFreq.full100;
                pps     = gFreq.ppscount;
                full100 = gFreq.full100;
                avg100  = gFreq.avg100;
                if (adjust) gFreq.must_adjust = false;
                xSemaphoreGive(xFreqMutex);
            }
            if (xSemaphoreTake(xCtrlMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                algo     = gCtrl.active_algo;
                old_pwm  = gCtrl.pwm_output;
                holdover = gCtrl.holdover_mode;
                xSemaphoreGive(xCtrlMutex);
            }

#ifdef GPSDO_PICDIV
            /* Algorithm 0 post-recovery re-arm.
             *
             * Do not reset PICPPS merely because GPS returned. First let the
             * frequency-only controller recover the OCXO. Arm once only after:
             *   - Algorithm 0 is still selected,
             *   - holdover is no longer active,
             *   - no calibration is running,
             *   - a fresh 100 s average exists,
             *   - GPS position + physical PPS are currently usable,
             *   - |100 s frequency error| <= 0.02 Hz continuously for 30 s.
             *
             * Algorithms 11-13 never enter this path; their existing phase
             * recovery logic decides whether picDIV ever needs re-arming. */
            if (s_algo0_rearm_pending) {
                if (algo != 0u) {
                    s_algo0_rearm_pending = false;
                    s_algo0_freq_good_since_ms = 0u;
                } else if (holdover || g_calib_active || !full100) {
                    s_algo0_freq_good_since_ms = 0u;
                } else {
                    bool pos_ok = false;
                    if (xSemaphoreTake(xGpsMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
                        pos_ok = gGps.pos_valid;
                        xSemaphoreGive(xGpsMutex);
                    }

                    const uint32_t now = millis();
                    const uint32_t last_pps_ms = gUpPpsMs;
                    const bool ref_ok =
                        pos_ok &&
                        last_pps_ms != 0u &&
                        (uint32_t)(now - last_pps_ms) < PICDIV_PPS_FRESH_MS;

                    const double ferr = fabs(avg100 - (double)BASE_FREQ);

                    if (ref_ok && ferr <= ALGO0_REARM_FREQ_ERR_HZ) {
                        if (s_algo0_freq_good_since_ms == 0u)
                            s_algo0_freq_good_since_ms = now;

                        if ((uint32_t)(now - s_algo0_freq_good_since_ms) >=
                                ALGO0_REARM_FREQ_GOOD_MS) {
                            xEventGroupSetBits(xSysEvents, EVT_ARM_PICDIV);
                            s_algo0_rearm_pending = false;
                            s_algo0_freq_good_since_ms = 0u;
                            gpsdo_log_event(
                                GPSDO_LOG_INFO, "PICDIV",
                                "Algorithm 0 frequency recovered; re-synchronizing PICPPS.");
                        }
                    } else {
                        s_algo0_freq_good_since_ms = 0u;
                    }
                }
            }
#endif

            /* Do NOT run the discipline loop while an LTIC/OCXO calibration
             * is sweeping PWM: LC drives its own known offset and measures
             * the phase response, so a simultaneous loop correction fights
             * the sweep and corrupts the slope/range (seen on air: running LC
             * under LA 10 gave rate ±1 ns/s and absurd range 1502/3518 ns).
             * g_calib_active is set for the whole LC/CT sequence. */
            bool calibration_ok = hw_cal_k_valid();
#ifdef GPSDO_LTIC
            if (algo >= 11u && algo <= 13u)
                calibration_ok = calibration_ok && hw_cal_ltic_valid();
#endif

            if (adjust && !holdover && !g_calib_active && !g_calib_edit_active &&
                !g_pps_timing_transition && calibration_ok) {
                uint16_t new_pwm = adjustVctlPWM(old_pwm, pps, algo);
                if (s_reference_recovery_log_pending) {
                    log_reference_recovery_handoff(avg100, algo);
                    s_reference_recovery_log_pending = false;
                }
                if (g_vctl_fine_valid && gpsdo_dac_fine_available()) {
                    /* FINE PATH. The algorithm computed a target below one
                     * 16-bit step, so write it whole rather than rounding it
                     * away. This is the only call site of the 21 that does —
                     * the sweeps, ramps, holdover steps and SP all state
                     * whole-LSB intents and go on using write16().
                     *
                     * gCtrl.pwm_output is still the ROUNDED view, because it is
                     * what the displays, the telemetry line and the flash ring
                     * read. It is updated only when that view actually moves;
                     * a correction that changes nothing but the fraction still
                     * reaches the pin, it just does not make the display
                     * flicker between two codes for no reason. */
                    gpsdo_dac_write16f(g_vctl_fine);
                    uint16_t shown = gpsdo_dac_last16();
                    if (shown != old_pwm) {
                        if (xSemaphoreTake(xCtrlMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                            gCtrl.pwm_output = shown;
                            xSemaphoreGive(xCtrlMutex);
                        }
                    }
                } else if (new_pwm != old_pwm) {
                    gpsdo_dac_write16(new_pwm);
                    if (xSemaphoreTake(xCtrlMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
                        gCtrl.pwm_output = new_pwm;
                        /* trendstr is updated inside adjustVctlPWM via extern */
                        xSemaphoreGive(xCtrlMutex);
                    }
                }
            }
        }

        vTaskDelay(pdMS_TO_TICKS(200));   /* re-check at 5 Hz */

        /* persist learned/calibration data to the flash ring with hysteresis
         * (no-op when the ring is disabled or nothing has changed enough) */
        if (!g_calib_edit_active) live_store_tick((uint32_t)millis());
    }
}
