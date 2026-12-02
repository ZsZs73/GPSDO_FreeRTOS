/**
 * gpsdo_tasks.cpp — Sensor, Display and Uptime tasks
 *
 * Part of GPSDO FreeRTOS
 * Author:   J. M. Niewiński
 * GitHub:   https://github.com/jmnlabs/GPSDO_FreeRTOS
 * Based on: GPSDO v0.06c by André Balsa
 * AI:       Claude Opus 5 (Anthropic), GLM-5.3 Max (Z.ai), Qwen3.8-Max
 *
 *
 * vSensorTask   — reads sensor measurements every 2 s under xWireMutex
 * vDisplayTask  — drives OLED, TFT, serial report, and LEDs
 * vUptimeTask   — holdover-only uptime tick (the PPS drives it otherwise)
 *
 * Display update uses dirty-flag comparison per row — only changed rows
 * trigger I2C writes, minimising bus traffic.
 *
 * OLED: two alternating pages (GPS / sensors), version splash at boot,
 *       then local time clock (LMT:hh:mm:ss DAY) on row 0.
 * Alarm LED: 4-state machine (on / off / slow pulse / fast pulse).
 */

#include "gpsdo_config.h"
#include "gpsdo_serial_tx.h"
#include "gpsdo_state.h"
#include "gpsdo_control_state.h"
#include "gpsdo_log.h"
#include "gpsdo_hw.h"
#include "gpsdo_health.h"
#include "gpsdo_ubx_timtp.h"
#include "gpsdo_ltic.h"
#include "gpsdo_pps_capture.h"
#include "gpsdo_algorithms.h"
#include "gpsdo_gps.h"
#include "gpsdo_hw_cal.h"      /* shared LTIC detector calibration */
#include "gpsdo_dac.h"
#include "gpsdo_adc.h"
#include <Arduino.h>
#include <string.h>
#include <math.h>
#include <Wire.h>

/* ---- LTIC globals (Lars TIC) ------------------------------------------ */
#ifdef GPSDO_LTIC
volatile bool g_ltic_must_read = false;
int16_t       g_ltic_adc_raw   = 0;
int16_t       g_ltic_adc_avg   = 0;
float         g_ltic_voltage   = 0.0f;
/* THE SAWTOOTH THAT BELONGS TO THIS PULSE, LATCHED AT THE PULSE.
 *
 * Both display paths — the serial report and the TFT phase row — used to call
 * ubx_timtp_correction_ns() at the moment they were drawn, which returns
 * whatever qErr was decoded most recently. That is fine for the report, which
 * is gated on a change of ppscount and therefore runs on the first wake after
 * the pulse. It is wrong for the TFT, which redraws on EVERY wake of
 * vDisplayTask — and one of those wakes comes from the GPS parser, after the
 * receiver's serial burst has been consumed. The TIM-TP frame is inside that
 * burst, so by then g_qerr_ns has already advanced to the NEXT pulse, while
 * g_ltic_voltage is still this pulse's ramp. The panel was subtracting
 * qErr(N+1) from phase(N).
 *
 * On a receiver whose sawtooth is slow that would merely be imprecise. On this
 * one successive values are anti-correlated (corr = -0.30, period near 2-3 s),
 * so the wrong pulse's qErr ADDS the sawtooth instead of removing it: measured
 * 25.08, subtracting the neighbouring pulse takes the residual from 11.46 ns
 * to 13.6 ns, which is worse than applying no correction at all. Hence a panel
 * reading visibly larger than the log line printed in the same second, which
 * is what put us onto it.
 *
 * ltic_read_fast() runs ~50 us after the PPS edge, before the burst that
 * carries the next frame, so g_qerr_ns there is still this pulse's. Latch it
 * once and let every reader use the latch: the two paths then agree with each
 * other and with the loop by construction, whenever they happen to be drawn. */
static float  s_ltic_qerr_ns   = 0.0f;
static bool   s_ltic_qerr_valid = false; /* validity of the qErr captured with Vphase */
volatile bool g_ltic_kept        = false; /* true when the previous accepted Vphase is reused */
static bool s_ltic_lc_qerr_ok = false;
static bool s_ltic_lc_voltage_ok = false;
static uint32_t s_ltic_lc_sequence = 0;
static uint32_t s_ltic_lc_last_frame = 0;
static float s_ltic_lc_bend_voltage = 0.0f, s_ltic_lc_bend_qerr_ns = 0.0f;
static bool s_ltic_lc_bend_ok = false, s_ltic_lc_bend_qerr_ok = false;

#ifdef GPSDO_PPS_CAPTURE
/* Synchronized measurement snapshot. Written by FreqRelay after the existing
 * LTIC publication; read by DisplayTask and ControlTask under a short
 * task critical section.
 * Do not use the report time, gFreqSnap.ppscount, or a separate PPD query
 * as a sample identifier. The frequency counter can be flushed by F. */
static PpsLticSyncSample s_pps_ltic_sync = {};

PpsLticSyncSample gpsdo_pps_ltic_sync_sample() {
    taskENTER_CRITICAL();
    const PpsLticSyncSample sample = s_pps_ltic_sync;
    taskEXIT_CRITICAL();
    return sample;
}

/* Reporting is opt-in and volatile. Acquisition is independent of this flag. */
static bool s_pps_sync_report_enabled = false;

bool gpsdo_pps_sync_report_enabled() {
    taskENTER_CRITICAL();
    const bool enabled = s_pps_sync_report_enabled;
    taskEXIT_CRITICAL();
    return enabled;
}

void gpsdo_pps_sync_report_set(bool enabled) {
    taskENTER_CRITICAL();
    s_pps_sync_report_enabled = enabled;
    taskEXIT_CRITICAL();
}
#endif

ltic_cal_sample_t ltic_cal_sample()
{
    taskENTER_CRITICAL();
    const ltic_cal_sample_t sample = {
        g_ltic_voltage, s_ltic_qerr_ns, s_ltic_lc_sequence,
        s_ltic_lc_voltage_ok, s_ltic_lc_qerr_ok && g_qerr_enable,
        g_ltic_kept,
        s_ltic_lc_bend_voltage, s_ltic_lc_bend_qerr_ns,
        s_ltic_lc_bend_ok, s_ltic_lc_bend_qerr_ok && g_qerr_enable
    };
    taskEXIT_CRITICAL();
    return sample;
}

/* ltic_read_fast — read PA1 (the TIC ramp) ~50 µs after the PPS edge, from
 * vFreqRelayTask (which is woken directly by the GPSPPS ISR). Oversamples
 * within the one PPS slot, takes the median, applies an outlier/dead-zone
 * gate, and publishes g_ltic_voltage. Crucially it does NOT discharge and
 * NEVER switches the pin to open-drain: the Kaashoek detector self-clears
 * through leakage (~25 ms << 1 s pulse spacing), and driving the pin low was
 * both unnecessary and a way to corrupt the very charge we want to measure.
 * The pin stays INPUT_ANALOG for the whole life of the program. */

extern volatile uint32_t g_pps_ccr3;

#define LTIC_PRECHARGE_TICKS  600u
#define LTIC_PRE_TICKS        100u
#define LTIC_SETTLE_TICKS      50u
#define LTIC_WAIT_TICKS       200u
#define LTIC_REACH_TICKS     3000u
#define LTIC_CARRY_TICKS    10000u
#define LTIC_FIT_SLACK          3u
#define LTIC_FIT_MIN           16
#define LTIC_FIT_OUTLIER      6.0f
#define LTIC_FIT_DROPS         20   /* upstream robust fit: isolated glitches may be dropped */
#define LTIC_FIT_THIRD       6.0f   /* minimum offset for one periodic third [ADC codes] */
#define LTIC_FIT_THIRD_SIG   3.0f   /* and minimum significance versus burst noise */
#define LTIC_BEND_MAX        5.0f   /* edge bend must differ this much from board's normal */
#define LTIC_BEND_TRACK        32   /* slow bend-reference tracking time [bursts] */
#define LTIC_BEND_CLIP       1.0f   /* max one burst contributes to slow tracking [codes] */
#define LTIC_BEND_WIN          15   /* median window for a sustained bend-level change */
#define LTIC_HOLD_MAX           3u
#define LTIC_VREFINT_CH        17u
#define LTIC_ADC_GUARD       1000u
#define LTIC_MASK_GUARD      1000u
#define LTIC_SPIN_GUARD     50000u

static_assert(LTIC_EDGE_N >= LTIC_FIT_MIN &&
              LTIC_EDGE_N >= LTIC_OVERSAMPLE &&
              LTIC_EDGE_N <= 64,
              "LTIC edge buffer/fitted-mask size");
static_assert(LTIC_ADC_CHANNEL < 10, "LTIC ADC channel must use SMPR2");

#if defined(ADC1_COMMON)
  #define LTIC_ADC_COMMON ADC1_COMMON
#elif defined(ADC123_COMMON)
  #define LTIC_ADC_COMMON ADC123_COMMON
#else
  #define LTIC_ADC_COMMON ADC
#endif

uint8_t g_ltic_read_mode = LTIC_READ_EDGE;
float    g_ltic_bend = 0.0f;
float    g_ltic_bend_ref = 0.0f;
uint32_t g_ltic_bend_rejects = 0u;
uint32_t g_ltic_third_rejects = 0u;

/* Upstream-style outcome counts. FreqRelay is the only writer; the CLI copies
 * them with the scheduler held. Diagnostics only: no acceptance behavior. */
static ltic_counts_t s_ltic_counts = {};
static ltic_bend_diag_t s_ltic_bend_diag = {};

enum {
    LTIC_WHY_NONE = 0,
    LTIC_WHY_FEW,
    LTIC_WHY_OFF,
    LTIC_WHY_BEND,
    LTIC_WHY_OTHER
};

static uint32_t s_ltic_cap1 = 0u, s_ltic_cap0 = 0u;
static bool     s_ltic_cap_ok = false;
static uint32_t s_ltic_tref = 0u;
static int16_t  s_ltic_bvref = -1;
static uint8_t  s_ltic_bn = 0u;
static int16_t  s_ltic_code[LTIC_EDGE_N];
static uint16_t s_ltic_t[LTIC_EDGE_N];
static uint8_t  s_ltic_dur[LTIC_EDGE_N];

static void ltic_adc_on(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_ADC1EN;
    (void)RCC->APB2ENR;
    LTIC_ADC_COMMON->CCR = (LTIC_ADC_COMMON->CCR & ~ADC_CCR_ADCPRE)
                         | ADC_CCR_ADCPRE_0 | ADC_CCR_TSVREFE;
    ADC1->CR1 = 0u;
    ADC1->SMPR1 |= (7u << (3u * (LTIC_VREFINT_CH - 10u)));
    ADC1->SMPR2 = (ADC1->SMPR2 & ~(7u << (3u * LTIC_ADC_CHANNEL)))
                | (1u << (3u * LTIC_ADC_CHANNEL));
    ADC1->SQR1 = 0u;
    ADC1->SQR3 = LTIC_ADC_CHANNEL;
    ADC1->CR2  = ADC_CR2_EOCS | ADC_CR2_ADON;
}

static void ltic_adc_off(void)
{
    ADC1->CR2 = 0u;
    RCC->APB2RSTR |= RCC_APB2RSTR_ADCRST;
    RCC->APB2RSTR &= ~RCC_APB2RSTR_ADCRST;
    RCC->APB2ENR &= ~RCC_APB2ENR_ADC1EN;
}

static inline int32_t ltic_adc_conv(void)
{
    ADC1->CR2 = ADC_CR2_EOCS | ADC_CR2_ADON | ADC_CR2_SWSTART;
    for (uint32_t g = 0u; !(ADC1->SR & ADC_SR_EOC); )
        if (++g > LTIC_ADC_GUARD) return -1;
    return (int32_t)(ADC1->DR & 0x0FFFu);
}

static int16_t ltic_precharge(void)
{
    ADC1->SQR3 = LTIC_VREFINT_CH;
    int32_t v = ltic_adc_conv();
    ADC1->SQR3 = LTIC_ADC_CHANNEL;
    return (int16_t)v;
}

static uint8_t ltic_burst(uint32_t ref)
{
    uint8_t n = 0u;
    while (n < LTIC_EDGE_N) {
        uint32_t a = TIM2->CNT;
        int32_t v = ltic_adc_conv();
        uint32_t b = TIM2->CNT;
        if (v < 0) break;

        uint32_t t = a - ref;
        uint32_t d = b - a;
        s_ltic_code[n] = (int16_t)v;
        s_ltic_t[n] = (uint16_t)(t > 65535u ? 65535u : t);
        s_ltic_dur[n] = (uint8_t)(d > 255u ? 255u : d);
        ++n;
    }
    return n;
}

static int ltic_spin_to(uint32_t at)
{
    for (uint32_t g = 0u; (int32_t)(TIM2->CNT - at) < 0; ) {
        if (g_pps_ccr3 != s_ltic_cap1) return 1;
        if (++g > LTIC_SPIN_GUARD) return 2;
    }
    return (g_pps_ccr3 == s_ltic_cap1) ? 0 : 1;
}

bool ltic_edge_sync(void)
{
    if (g_ltic_read_mode != LTIC_READ_EDGE) return false;

    if (!s_ltic_cap_ok ||
        g_pps_ccr3 != s_ltic_cap1 ||
        (xEventGroupGetBits(xSysEvents) & EVT_TUNNEL_MODE)) {
        s_ltic_counts.untried++;
        return false;
    }

    const uint32_t sec = s_ltic_cap1 - s_ltic_cap0;
    const uint32_t ms = sec / 1000u;
    if (ms == 0u) {
        s_ltic_counts.untried++;
        return false;
    }

    const uint32_t edge = s_ltic_cap1 + sec;
    const int32_t rem = (int32_t)(edge - TIM2->CNT);
    if (rem < 3 * (int32_t)ms || rem > (int32_t)sec) {
        s_ltic_counts.untried++;
        return false;
    }

    vTaskDelay(pdMS_TO_TICKS((uint32_t)rem / ms - 1u));

    bool got = false;
    int why = 3;                            /* 1 early, 2 TIM2 stuck, 3 missed */

    vTaskSuspendAll();
    ltic_adc_on();

    why = ltic_spin_to(edge - LTIC_PRECHARGE_TICKS);
    if (why == 0) {
        s_ltic_bvref = ltic_precharge();
        why = ltic_spin_to(edge - LTIC_PRE_TICKS);
        if (why == 0) {
            taskENTER_CRITICAL();
            __disable_irq();

            if (g_pps_ccr3 == s_ltic_cap1) {
                uint32_t g = 0u;
                while (!(TIM2->SR & TIM_SR_CC3IF)
                       && (int32_t)(TIM2->CNT - (edge + LTIC_WAIT_TICKS)) <= 0
                       && ++g <= LTIC_MASK_GUARD) {
                }

                if (TIM2->SR & TIM_SR_CC3IF) {
                    s_ltic_tref = TIM2->CNT;
                    g = 0u;
                    while ((int32_t)(TIM2->CNT -
                                     (s_ltic_tref + LTIC_SETTLE_TICKS)) < 0
                           && ++g <= LTIC_MASK_GUARD) {
                    }

                    __enable_irq();
                    s_ltic_bn = ltic_burst(s_ltic_tref);
                    got = true;
                } else {
                    why = (g > LTIC_MASK_GUARD) ? 2 : 3;
                }
            } else {
                why = 1;
            }

            __enable_irq();
            taskEXIT_CRITICAL();
        }
    }

    if (got)           s_ltic_counts.caught++;
    else if (why == 1) s_ltic_counts.early++;
    else if (why == 2) s_ltic_counts.stuck++;
    else               s_ltic_counts.missed++;

    ltic_adc_off();
    xTaskResumeAll();
    return got;
}


static int16_t ltic_median(const int16_t *x, int n)
{
    static int16_t sorted[LTIC_EDGE_N];
    if (n <= 0) return 0;
    for (int i = 0; i < n; ++i) {
        int16_t v = x[i];
        int j = i;
        while (j > 0 && sorted[j - 1] > v) {
            sorted[j] = sorted[j - 1];
            --j;
        }
        sorted[j] = v;
    }
    return sorted[n / 2];
}

/* Median of v[0..n-1], sorting in place. */
static float ltic_fmedian(float *v, int n)
{
    for (int i = 1; i < n; ++i) {
        const float a = v[i];
        int j = i;
        while (j > 0 && v[j - 1] > a) {
            v[j] = v[j - 1];
            --j;
        }
        v[j] = a;
    }
    return (n & 1) ? v[n / 2]
                   : 0.5f * (v[n / 2 - 1] + v[n / 2]);
}

/* Upstream periodic-third rejection. */
static int ltic_third(const float *r, uint64_t use, int n, float *off)
{
    static float v[LTIC_EDGE_N];
    float gm[3];
    *off = 0.0f;

    for (int g = 0; g < 3; ++g) {
        int c = 0;
        for (int i = g; i < n; i += 3)
            if ((use >> i) & 1u)
                v[c++] = r[i];
        if (c < LTIC_FIT_MIN / 2) return -1;
        gm[g] = ltic_fmedian(v, c);
    }

    int m = 0;
    for (int i = 0; i < n; ++i)
        if ((use >> i) & 1u)
            v[m++] = fabsf(r[i] - gm[i % 3]);

    const float noise = 1.4826f * ltic_fmedian(v, m);

    int worst = 0;
    float other_diff = 0.0f;
    for (int g = 0; g < 3; ++g) {
        const float a = gm[(g + 1) % 3];
        const float b = gm[(g + 2) % 3];
        const float o = gm[g] - 0.5f * (a + b);
        if (worst == 0 || fabsf(o) > fabsf(*off)) {
            *off = o;
            other_diff = fabsf(a - b);
            worst = g + 1;
        }
    }

    const float thr =
        fmaxf(LTIC_FIT_THIRD, LTIC_FIT_THIRD_SIG * noise);

    if (fabsf(*off) <= thr) return 0;
    if (other_diff > fminf(thr, 0.5f * fabsf(*off))) return 0;

    const float mid =
        0.5f * (gm[worst % 3] + gm[(worst + 1) % 3]);

    int c = 0, k = 0;
    for (int i = worst - 1; i < n; i += 3) {
        if ((use >> i) & 1u) {
            ++c;
            if ((r[i] - mid) * *off > 0.5f * *off * *off)
                ++k;
        }
    }

    if (3 * k < 2 * c) return 0;
    return worst;
}

static bool ltic_fit(const int16_t *x, const uint16_t *t, const uint8_t *dur,
                     int n, bool bend_gate, float bend_ref,
                     float *bend_out, bool *bend_rejected,
                     float *bend_err_out, float *bend_sig_out,
                     int *third_out, float *third_off_out,
                     float *level, float *slope, uint8_t *why_out)
{
    static float resid[LTIC_EDGE_N];
    static float work[LTIC_EDGE_N];

    *bend_out = 0.0f;
    *bend_rejected = false;
    *bend_err_out = 0.0f;
    *bend_sig_out = 0.0f;
    *third_out = -1;
    *third_off_out = 0.0f;
    *why_out = LTIC_WHY_NONE;

    if (n < LTIC_FIT_MIN) {
        *why_out = LTIC_WHY_FEW;
        return false;
    }

    uint8_t dmin = 255u;
    for (int i = 0; i < n; ++i)
        if (dur[i] < dmin) dmin = dur[i];

    uint64_t use = 0u;
    for (int i = 0; i < n; ++i)
        if (dur[i] <= (uint8_t)(dmin + LTIC_FIT_SLACK))
            use |= ((uint64_t)1u << i);

    bool third_judged = false;

    for (int drop = 0; ; ++drop) {
        int m = 0;
        float st = 0.0f, sx = 0.0f;

        for (int i = 0; i < n; ++i) if ((use >> i) & 1u) {
            ++m;
            st += (float)t[i];
            sx += (float)x[i];
        }
        if (m < LTIC_FIT_MIN) {
            *why_out = LTIC_WHY_FEW;
            return false;
        }

        const float mt = st / (float)m;
        const float mx = sx / (float)m;

        float stt = 0.0f, stx = 0.0f;
        for (int i = 0; i < n; ++i) if ((use >> i) & 1u) {
            const float dt = (float)t[i] - mt;
            stt += dt * dt;
            stx += dt * ((float)x[i] - mx);
        }
        if (!(stt > 0.0f)) {
            *why_out = LTIC_WHY_OTHER;
            return false;
        }

        const float k = stx / stt;
        const float at = mx - k * mt;

        int nr = 0;
        for (int i = 0; i < n; ++i) if ((use >> i) & 1u) {
            const float r = (float)x[i] - (at + k * (float)t[i]);
            resid[i] = r;

            int j = nr++;
            while (j > 0 && work[j - 1] > r) {
                work[j] = work[j - 1];
                --j;
            }
            work[j] = r;
        }

        const float rmed = (nr & 1)
            ? work[nr / 2]
            : 0.5f * (work[nr / 2 - 1] + work[nr / 2]);

        int na = 0, worst = -1;
        float worst_abs = 0.0f;

        for (int i = 0; i < n; ++i) if ((use >> i) & 1u) {
            const float a = fabsf(resid[i] - rmed);

            if (a > worst_abs) {
                worst_abs = a;
                worst = i;
            }

            int j = na++;
            while (j > 0 && work[j - 1] > a) {
                work[j] = work[j - 1];
                --j;
            }
            work[j] = a;
        }

        const float mad = 1.4826f * ((na & 1)
            ? work[na / 2]
            : 0.5f * (work[na / 2 - 1] + work[na / 2]));

        if (!third_judged) {
            third_judged = true;
            *third_out = ltic_third(resid, use, n, third_off_out);

            if (*third_out > 0) {
                for (int i = *third_out - 1; i < n; i += 3)
                    use &= ~((uint64_t)1u << i);

                drop = -1;
                continue;
            }
        }

        if (worst_abs <= fmaxf(LTIC_FIT_OUTLIER, 4.0f * mad)) {
            float q3[3] = { 0.0f, 0.0f, 0.0f };
            float t0 = 0.0f, t1 = 0.0f, dd = 0.0f;
            int c3[3] = { 0, 0, 0 };
            int j = 0, ip = -1;

            for (int i = 0; i < n; ++i)
                if ((use >> i) & 1u) {
                    const int gi = (3 * j) / m;
                    if (j++ == 0) t0 = (float)t[i];
                    t1 = (float)t[i];
                    q3[gi] += resid[i];
                    c3[gi]++;

                    if (ip >= 0) {
                        const float e = resid[i] - resid[ip];
                        dd += e * e;
                    }
                    ip = i;
                }

            const float q =
                0.5f * (q3[0] / (float)c3[0] +
                        q3[2] / (float)c3[2]) -
                q3[1] / (float)c3[1];

            const float h = 0.5f * (t1 - t0);
            if (!(h > 0.0f) || m < 2) {
                *why_out = LTIC_WHY_OTHER;
                return false;
            }

            const float sn =
                sqrtf(dd / (2.0f * (float)(m - 1)));

            const float g =
                2.25f * mt * mt / (h * h) - 0.75f;

            const float bend = q * g;

            *level = at;
            *slope = k;
            *bend_out = bend;

            const float bend_err = bend - bend_ref;
            const float sig_unit =
                sn * sqrtf(4.5f / (float)m);
            const float sig_num =
                fabsf(q - bend_ref / g);

            *bend_err_out = bend_err;
            *bend_sig_out =
                (sig_unit > 0.0f)
                    ? sig_num / sig_unit
                    : (sig_num > 0.0f ? 999.0f : 0.0f);

            if (bend_gate &&
                fabsf(q - bend_ref / g) >
                    5.0f * sn * sqrtf(4.5f / (float)m) &&
                fabsf(bend - bend_ref) > LTIC_BEND_MAX) {
                *bend_rejected = true;
                *why_out = LTIC_WHY_BEND;
                return false;
            }

            if (at > -0.5f && at < 4095.5f)
                return true;

            *why_out = LTIC_WHY_OTHER;
            return false;
        }

        if (drop >= LTIC_FIT_DROPS || worst < 0) {
            *why_out = LTIC_WHY_OFF;
            return false;
        }

        use &= ~((uint64_t)1u << worst);
    }
}


static float ltic_bend_track(float ref, float bend,
                             float level, float lo, float hi)
{
    if (!(level >= lo && level <= hi))
        return ref;

    float e = bend - ref;

    if (e >  LTIC_BEND_CLIP) e =  LTIC_BEND_CLIP;
    if (e < -LTIC_BEND_CLIP) e = -LTIC_BEND_CLIP;

    return ref + e / (float)LTIC_BEND_TRACK;
}

typedef struct {
    float b[LTIC_BEND_WIN];
    uint8_t n, i;
} ltic_bend_win_t;

static float ltic_bend_follow(float ref, float bend,
                              float level, float lo, float hi,
                              ltic_bend_win_t *w, bool *moved)
{
    *moved = false;

    if (!(level >= lo && level <= hi))
        return ref;

    w->b[w->i] = bend;
    w->i = (uint8_t)((w->i + 1u) % LTIC_BEND_WIN);

    if (w->n < LTIC_BEND_WIN)
        w->n++;

    if (w->n == LTIC_BEND_WIN) {
        static float v[LTIC_BEND_WIN];

        for (int k = 0; k < LTIC_BEND_WIN; ++k)
            v[k] = w->b[k];

        const float med = ltic_fmedian(v, LTIC_BEND_WIN);

        if (fabsf(med - ref) > LTIC_BEND_MAX) {
            *moved = true;
            return med;
        }
    }

    return ltic_bend_track(ref, bend, level, lo, hi);
}


static void ltic_band_codes(float *lo, float *hi)
{
    float vlo = 0.02f, vhi = 3.28f;

    if (g_ltic_cal.range_ns > 1.0f && g_ltic_cal.ns_per_volt > 1.0f) {
        const float span_v = g_ltic_cal.range_ns / g_ltic_cal.ns_per_volt;
        const float a = g_ltic_cal.reference_voltage_v - 0.55f * span_v;
        const float b = g_ltic_cal.reference_voltage_v + 0.55f * span_v;

        if (a > vlo) vlo = a;
        if (b < vhi) vhi = b;
    }

    *lo = vlo * (4096.0f / 3.3f);
    *hi = vhi * (4096.0f / 3.3f);
}

void ltic_counts_get(ltic_counts_t *out)
{
    vTaskSuspendAll();
    *out = s_ltic_counts;
    xTaskResumeAll();
}

/* Diagnostic-only view of the bend gate. FreqRelay is the sole writer.
 * The CLI snapshots/resets it with the scheduler held, so no serial output is
 * generated by the measurement path itself. */
void ltic_bend_diag_reset(void)
{
    vTaskSuspendAll();
    memset(&s_ltic_bend_diag, 0, sizeof(s_ltic_bend_diag));
    xTaskResumeAll();
}

static float ltic_bend_diag_abs_quantile(const ltic_bend_diag_t *d,
                                           uint32_t num, uint32_t den)
{
    if (d->n == 0u || den == 0u)
        return 0.0f;

    uint32_t target =
        (uint32_t)(((uint64_t)d->n * (uint64_t)num + (uint64_t)den - 1u)
                   / (uint64_t)den);
    if (target == 0u) target = 1u;

    uint32_t cum = 0u;
    for (int i = 0; i <= LTIC_BEND_ERR_HIST_BINS; ++i) {
        cum += d->err_abs_hist[i];
        if (cum >= target) {
            if (i >= LTIC_BEND_ERR_HIST_BINS)
                return (float)LTIC_BEND_ERR_HIST_BINS *
                       LTIC_BEND_ERR_HIST_STEP;

            /* Bucket midpoint; quantiles are approximate to 0.25 code. */
            return ((float)i + 0.5f) * LTIC_BEND_ERR_HIST_STEP;
        }
    }

    return (float)LTIC_BEND_ERR_HIST_BINS * LTIC_BEND_ERR_HIST_STEP;
}

void ltic_bend_diag_get(ltic_bend_diag_t *out)
{
    vTaskSuspendAll();
    *out = s_ltic_bend_diag;
    xTaskResumeAll();

    out->bend_max = LTIC_BEND_MAX;

    out->bend_level_slope = 0.0f;
    out->bend_level_corr  = 0.0f;
    out->err_level_slope  = 0.0f;
    out->err_level_corr   = 0.0f;
    out->err_std          = 0.0f;
    out->err_abs_p50      = 0.0f;
    out->err_abs_p90      = 0.0f;
    out->err_abs_p95      = 0.0f;
    out->err_abs_p99      = 0.0f;

    if (out->n > 1u && out->m2_err >= 0.0f)
        out->err_std = sqrtf(out->m2_err / (float)(out->n - 1u));

    if (out->n > 0u) {
        out->err_abs_p50 = ltic_bend_diag_abs_quantile(out, 50u, 100u);
        out->err_abs_p90 = ltic_bend_diag_abs_quantile(out, 90u, 100u);
        out->err_abs_p95 = ltic_bend_diag_abs_quantile(out, 95u, 100u);
        out->err_abs_p99 = ltic_bend_diag_abs_quantile(out, 99u, 100u);
    }

    if (out->m2_level > 0.0f) {
        out->bend_level_slope = out->cov_level_bend / out->m2_level;
        out->err_level_slope  = out->cov_level_err  / out->m2_level;

        if (out->m2_bend > 0.0f)
            out->bend_level_corr =
                out->cov_level_bend / sqrtf(out->m2_level * out->m2_bend);
        if (out->m2_err > 0.0f)
            out->err_level_corr =
                out->cov_level_err / sqrtf(out->m2_level * out->m2_err);
    }
}

static void ltic_bend_diag_add(float level, float bend, float bend_err,
                               float bend_sig, float lo, float hi,
                               bool rejected)
{
    ltic_bend_diag_t *d = &s_ltic_bend_diag;

    const bool bend_hi = fabsf(bend_err) > LTIC_BEND_MAX;
    const bool sig_hi  = bend_sig > 5.0f;
    const bool both    = bend_hi && sig_hi;

    if (!bend_hi && !sig_hi)      d->neither++;
    else if (bend_hi && !sig_hi)  d->bend_only++;
    else if (!bend_hi && sig_hi)  d->sigma_only++;
    else                           d->both++;

    if (rejected)
        d->rejected++;

    if (rejected != both)
        d->mismatch++;

    const uint32_t n = ++d->n;

    if (n == 1u) {
        d->level_min = d->level_max = level;
        d->mean_level = level;
        d->mean_bend  = bend;
        d->mean_err   = bend_err;
    } else {
        if (level < d->level_min) d->level_min = level;
        if (level > d->level_max) d->level_max = level;

        const float fn = (float)n;
        const float dx = level    - d->mean_level;
        const float dy = bend     - d->mean_bend;
        const float de = bend_err - d->mean_err;

        d->mean_level += dx / fn;
        d->mean_bend  += dy / fn;
        d->mean_err   += de / fn;

        d->m2_level += dx * (level    - d->mean_level);
        d->m2_bend  += dy * (bend     - d->mean_bend);
        d->m2_err   += de * (bend_err - d->mean_err);
        d->cov_level_bend += dx * (bend     - d->mean_bend);
        d->cov_level_err  += dx * (bend_err - d->mean_err);
    }

    d->band_lo = lo;
    d->band_hi = hi;

    if (level < lo) {
        d->below_band++;
    } else if (level > hi) {
        d->above_band++;
    } else if (hi > lo) {
        int b = (int)(((level - lo) * (float)LTIC_BEND_DIAG_BINS) / (hi - lo));
        if (b < 0) b = 0;
        if (b >= LTIC_BEND_DIAG_BINS) b = LTIC_BEND_DIAG_BINS - 1;

        d->bin[b].n++;
        if (rejected) d->bin[b].reject++;
        d->bin[b].bend_sum += bend;
        d->bin[b].err_sum  += bend_err;
    }

    const float all_ae = fabsf(bend_err);
    int hb = (int)(all_ae / LTIC_BEND_ERR_HIST_STEP);
    if (hb < 0) hb = 0;
    if (hb > LTIC_BEND_ERR_HIST_BINS) hb = LTIC_BEND_ERR_HIST_BINS;
    d->err_abs_hist[hb]++;

    if (bend_err < 0.0f) d->err_neg++;
    else if (bend_err > 0.0f) d->err_pos++;

    if (all_ae > LTIC_BEND_MAX) {
        if (bend_err < 0.0f) d->err_hi_neg++;
        else if (bend_err > 0.0f) d->err_hi_pos++;
    }

    if (rejected) {
        const float ae = all_ae;

        if (d->rejected == 1u) {
            d->rej_err_min = d->rej_err_max = ae;
            d->rej_sig_min = d->rej_sig_max = bend_sig;
        } else {
            if (ae       < d->rej_err_min) d->rej_err_min = ae;
            if (ae       > d->rej_err_max) d->rej_err_max = ae;
            if (bend_sig < d->rej_sig_min) d->rej_sig_min = bend_sig;
            if (bend_sig > d->rej_sig_max) d->rej_sig_max = bend_sig;
        }

        if      (ae < 5.0f) d->err_lt5++;
        else if (ae < 8.0f) d->err_5_8++;
        else                d->err_8_up++;

        if      (bend_sig < 6.0f)  d->sig_5_6++;
        else if (bend_sig < 10.0f) d->sig_6_10++;
        else                       d->sig_10_up++;
    }
}


void ltic_read_fast(bool synced)
{
    const uint32_t cap = g_pps_ccr3;
    const bool fresh = (cap != s_ltic_cap1);

    if (fresh) {
        s_ltic_cap0 = s_ltic_cap1;
        s_ltic_cap1 = cap;
        const uint32_t d = s_ltic_cap1 - s_ltic_cap0;
        s_ltic_cap_ok = (d > FREQ_LOWER && d < FREQ_UPPER);
    } else {
        s_ltic_cap_ok = false;
    }

    float est = 0.0f;
    bool hold = false;
    bool lc_estimate_ok = false;
    bool lc_bend_ok = false;
    float lc_bend_level = 0.0f;

    static uint8_t s_hold = 0u;
    static float s_last_slope_per_tick = 0.0f;
    static bool s_last_slope_ok = false;
    static float s_bend_ref = 0.0f;
    static ltic_bend_win_t s_bend_win = {};

    if (g_ltic_read_mode == LTIC_READ_MEDIAN) {
        vTaskSuspendAll();
        delayMicroseconds(50);

        int16_t samples[LTIC_OVERSAMPLE];
        int16_t med =
            gpsdo_adc_read_median_settled(PIN_LTIC_VPHASE,
                                          samples,
                                          LTIC_OVERSAMPLE);

        xTaskResumeAll();

        est = (float)med;
        lc_estimate_ok = fresh;  /* preserve explicitly selected median mode */
        synced = false;
    } else {
        int32_t lag = 0;

        if (!fresh)
            s_ltic_counts.noedge++;

        if (!synced) {
            vTaskSuspendAll();
            ltic_adc_on();
            delayMicroseconds(10);
            s_ltic_bvref = ltic_precharge();

            taskENTER_CRITICAL();
            s_ltic_tref = fresh ? cap : TIM2->CNT;
            s_ltic_bn = ltic_burst(s_ltic_tref);
            taskEXIT_CRITICAL();

            ltic_adc_off();
            xTaskResumeAll();
        } else {
            lag = (int32_t)(s_ltic_tref - cap);
        }

        const int n = (int)s_ltic_bn;
        const int16_t med = ltic_median(s_ltic_code, n);
        est = (float)med;

        const bool known =
            fresh && n > 0 && lag >= 0 && lag < (int32_t)LTIC_PRE_TICKS;

        if (known && lag != 0) {
            for (int i = 0; i < n; ++i) {
                uint32_t tt = (uint32_t)s_ltic_t[i] + (uint32_t)lag;
                s_ltic_t[i] = (uint16_t)(tt > 65535u ? 65535u : tt);
            }
        }

        const bool timed =
            known && n > 0 && s_ltic_t[0] <= LTIC_REACH_TICKS;

        float level = 0.0f, slope = 0.0f, bend = 0.0f;
        float bend_err = 0.0f, bend_sig = 0.0f;
        float third_off = 0.0f;
        bool bend_rejected = false;
        bool bend_moved = false;
        int third = -1;
        uint8_t fit_why = LTIC_WHY_NONE;

        const bool fit_ok =
            timed && ltic_fit(s_ltic_code, s_ltic_t, s_ltic_dur,
                              n, synced, s_bend_ref,
                              &bend, &bend_rejected,
                              &bend_err, &bend_sig,
                              &third, &third_off,
                              &level, &slope, &fit_why);
        lc_estimate_ok = timed && synced && fit_ok;
        /* The bend gate returns before the final ADC-range check. Repeat
         * that check for the expanded-fit candidate, without rerunning the fit. */
        if (fresh && g_calib_active && g_calib_kind == CALIB_LC &&
            timed && synced && !fit_ok && bend_rejected &&
            fit_why == LTIC_WHY_BEND && isfinite(level) &&
            level > -0.5f && level < 4095.5f) {
            lc_bend_level = level;
            lc_bend_ok = true;
        }

        if (third > 0) {
            ++g_ltic_third_rejects;
            ++s_ltic_counts.third;
        }

        if (timed && synced && (fit_ok || bend_rejected)) {
            float lo, hi;
            ltic_band_codes(&lo, &hi);

            /* Record exactly what the gate judged, against the pre-update
             * reference. This has no effect on acceptance or reference tracking. */
            ltic_bend_diag_add(level, bend, bend_err, bend_sig,
                               lo, hi, bend_rejected);

            s_bend_ref =
                ltic_bend_follow(s_bend_ref, bend, level,
                                 lo, hi, &s_bend_win, &bend_moved);

            if (bend_moved)
                ++s_ltic_counts.bendjump;

            g_ltic_bend = bend;
            g_ltic_bend_ref = s_bend_ref;

            if (bend_rejected)
                ++g_ltic_bend_rejects;
        }

        if (fresh) {
            if (fit_ok) {
                ++s_ltic_counts.line;
            } else if (!timed) {
                if (n < LTIC_FIT_MIN) ++s_ltic_counts.few;
                else                  ++s_ltic_counts.other;
            } else if (fit_why == LTIC_WHY_FEW) {
                ++s_ltic_counts.few;
            } else if (fit_why == LTIC_WHY_OFF) {
                ++s_ltic_counts.off;
            } else if (fit_why == LTIC_WHY_BEND) {
                ++s_ltic_counts.bend;
            } else {
                ++s_ltic_counts.other;
            }
        }

        (void)third_off;

        if (fit_ok) {
            est = level;
            s_last_slope_per_tick = slope;
            s_last_slope_ok = true;
        } else if (known && n > 0 && s_last_slope_ok) {
            const int mid = n - 1 - n / 2;
            if (s_ltic_t[mid] <= LTIC_CARRY_TICKS)
                est = (float)med -
                      s_last_slope_per_tick * (float)s_ltic_t[mid];
        }

        if (fit_ok && synced) {
            s_hold = 0u;
        } else if (fresh && s_hold < LTIC_HOLD_MAX) {
            ++s_hold;
            hold = true;
        }
    }

    if (est < 0.0f) est = 0.0f;
    if (est > 4095.0f) est = 4095.0f;

    g_ltic_adc_raw = (int16_t)lroundf(est);

    static float last_ok = -1.0f, pending = -1.0f;

    int16_t thr = 120;
    if (g_ltic_cal.range_ns > 1.0f && g_ltic_cal.ns_per_volt > 1.0f) {
        float span_v = g_ltic_cal.range_ns / g_ltic_cal.ns_per_volt;
        thr = (int16_t)(0.25f * span_v * 4096.0f / 3.3f);
        if (thr < 60)  thr = 60;
        if (thr > 400) thr = 400;
    }

    /* Do not bypass the independent voltage-jump guard in the shadow fit.
     * Only admit candidates inside the normal one-step acceptance band;
     * do not simulate/modify pending, last_ok, or hold state. */
    lc_bend_ok = lc_bend_ok && last_ok >= 0.0f &&
                 fabsf(lc_bend_level - last_ok) <= (float)thr;

    float accepted;
    bool kept = false;

    if (hold && last_ok >= 0.0f) {
        accepted = last_ok;
        kept = true;
    } else if (last_ok < 0.0f || fabsf(est - last_ok) <= (float)thr) {
        accepted = est;
        pending = -1.0f;
    } else if (pending >= 0.0f && fabsf(est - pending) <= (float)thr) {
        accepted = est;
        pending = -1.0f;
    } else {
        pending = est;
        accepted = last_ok;
        kept = true;
    }

    if (kept)
        ++s_ltic_counts.kept;

    last_ok = accepted;
    g_ltic_adc_avg = (int16_t)lroundf(accepted);
    taskENTER_CRITICAL();
    g_ltic_kept    = kept;
    g_ltic_voltage = (accepted / 4096.0f) * 3.3f;

    /* A kept Vphase keeps the sawtooth correction that belongs to it.
     * Only a newly accepted phase reading takes the current qErr. */
    if (kept) {
        ubx_timtp_latch_keep(gFreqSnap.ppscount);
    } else {
        s_ltic_qerr_valid = g_qerr_enable && g_qerr_valid;
        s_ltic_qerr_ns = ubx_timtp_correction_ns();
        ubx_timtp_latch(gFreqSnap.ppscount);
    }
    /* LC consumes only new, accepted estimates, not held or fallback
     * voltages. Keep voltage and qErr validity independent. Normal discipline
     * still uses exactly the same published voltage and correction as before. */
    const uint32_t frame = g_qerr_count;
    s_ltic_lc_voltage_ok = fresh && !kept && lc_estimate_ok;
    s_ltic_lc_qerr_ok = s_ltic_lc_voltage_ok && s_ltic_qerr_valid &&
                        frame != s_ltic_lc_last_frame;
    s_ltic_lc_bend_ok = lc_bend_ok;
    s_ltic_lc_bend_voltage = lc_bend_ok ? lc_bend_level * (3.3f / 4096.0f) : 0.0f;
    /* Current PPS qErr, not the retained correction for a held voltage.
     * Same frame freshness test as the primary LC snapshot; no latch update. */
    s_ltic_lc_bend_qerr_ok = lc_bend_ok && g_qerr_enable && g_qerr_valid &&
                             frame != s_ltic_lc_last_frame;
    s_ltic_lc_bend_qerr_ns = s_ltic_lc_bend_qerr_ok ? ubx_timtp_correction_ns() : 0.0f;
    if (fresh) {
        ++s_ltic_lc_sequence;
        s_ltic_lc_last_frame = frame;
    }
    taskEXIT_CRITICAL();

#ifdef GPSDO_LTIC_ACTIVE_RESET
    pinMode(PIN_LTIC_VPHASE, OUTPUT);
    digitalWrite(PIN_LTIC_VPHASE, LOW);
    delayMicroseconds(LTIC_RESET_US);
    pinMode(PIN_LTIC_VPHASE, INPUT_ANALOG);
#endif

#ifdef GPSDO_PPS_CAPTURE
    // Reuse the LC acceptance criteria for the independent digital fit.
    // A held, fallback, railed or mistimed voltage is not a new measurement.
    // The full-width TIM2 count and DWT epoch must identify the same GPS edge
    // that was used by TIM3, independently for each output path.
    // FreqRelay is the sole writer and remains the highest-priority task.
    static PpsLticSyncSample next;
    next = {};
    next.sequence = s_ltic_lc_sequence;
    next.sampled_ms = millis();
    next.voltage_ok = s_ltic_lc_voltage_ok && s_ltic_cap_ok &&
                      isfinite(g_ltic_voltage) &&
                      g_ltic_voltage > 0.02f && g_ltic_voltage < 3.28f;
    if (next.voltage_ok) {
        next.voltage = g_ltic_voltage;
        // This is the correction already latched with the accepted voltage,
        // not an independently proven receiver TIM-TP-to-UTC association.
        next.qerr_ok = s_ltic_lc_qerr_ok && isfinite(s_ltic_qerr_ns) &&
                       next.sampled_ms - g_qerr_last_ms <= 1500u;
        next.qerr_ns = next.qerr_ok ? s_ltic_qerr_ns : 0.0f;
        next.digital = gpsdo_pps_capture_match(cap);
    }
    taskENTER_CRITICAL();
    s_pps_ltic_sync = next;
    taskEXIT_CRITICAL();
#endif
}


/* THE PHASE AS A DISPLAY MAY REPORT IT - ONE COPY, BECAUSE TWO DISAGREED.
 *
 * The panel and the serial report each derived dph from g_ltic_voltage down
 * their own path, and they drifted apart twice. First over the sawtooth: the
 * panel subtracted it and the report did not, so the same instant read a whole
 * qErr differently on the two. Then over the BAND, which is what this function
 * is really for.
 *
 * ns_per_volt is a LOCAL slope. LC reads it in a narrow window around the
 * anchor it places at 0.632*Vsat, because the ramp is V = Vsat*(1 - e^(-t/tau))
 * and an exponential has no single slope. Far from that anchor the curve
 * flattens and a linear reading UNDERSTATES the phase; past Vsat the stop pulse
 * has missed the window entirely and the cap charges on to the supply rail, at
 * which point the number means nothing whatever. The 15%..85% band is where the
 * local slope stays within about a third of its anchor value.
 *
 * Band validity and raw voltage-to-phase conversion now come from
 * gpsdo_ltic.cpp, the same helper used by the control path. This wrapper only
 * adds the qErr latched with the displayed Vphase. */
static bool ltic_display_phase(double *ns_out)
{
    /* The control loops and the displays must agree on what is a valid LTIC
     * sample. gpsdo_ltic owns that detector-specific decision, including the
     * calibrated 15%..85% Vsat band and the raw voltage-to-phase conversion.
     *
     * The display adds only its latched qErr: that value was captured with the
     * displayed Vphase, whereas a live TIM-TP global may already describe the
     * following pulse by the time this function runs.
     */
    bool valid = false;
    double ns = ltic_phase_raw_ns(&valid, NULL);

    /* Do not present an uncalibrated fallback conversion as detector phase. */
    if (g_ltic_cal.ns_per_volt <= 1.0f ||
        g_ltic_cal.reference_voltage_v <= 0.001f)
        valid = false;

    /* No correction when disabled or unavailable; never use a newer pulse's
     * qErr to correct this accepted Vphase. */
    const bool qerr_ok = g_qerr_enable && g_qerr_valid && s_ltic_qerr_valid;
    if (ns_out)
        *ns_out = ns - (qerr_ok ? (double)s_ltic_qerr_ns : 0.0);

    return valid;
}

#endif /* GPSDO_LTIC */

extern float g_pressure_offset;
extern float g_altitude_offset;

/* ======================================================================
 * vSensorTask — reads slow I2C sensors every 2 s
 * ====================================================================== */
void vSensorTask(void *pvParameters)
{
    (void)pvParameters;

    /* ---- Hardware detection report (sensors) ----
     * Every optional I2C device reports both outcomes so the startup log
     * gives a complete picture of what was found on the bus.            */

    gpsdo_sensor_measurements_begin();

#ifdef GPSDO_LTIC
    /* Initialise PA1 as analog input and take the first reading */
    pinMode(PIN_LTIC_VPHASE, INPUT_ANALOG);
    /* Same interlock as everywhere else that touches ADC1: this one's value is
     * thrown away, but the conversion itself can still land in the middle of
     * ControlTask's and corrupt THAT. */
    vTaskSuspendAll();
    analogRead(PIN_LTIC_VPHASE);   /* dummy read to settle ADC mux */
    xTaskResumeAll();
    /* PA1 setup only; external detector presence is not inferable here. */
#endif

    for (;;)
    {
        if (xSemaphoreTake(xWireMutex, pdMS_TO_TICKS(100)) == pdTRUE) {
            gpsdo_sensor_measurements_read();
            xSemaphoreGive(xWireMutex);
        }

#ifdef GPSDO_LTIC
        /* Vphase is now sampled in vFreqRelayTask ~300 µs after the PPS edge
         * (ltic_read_fast), on the ramp peak. The old read here fired from
         * this 2 s loop — far too late for a <1 ms peak — and its open-drain
         * discharge actively corrupted the charge. Disabled; the flag is left
         * for compatibility but no longer drives a read/discharge. */
        g_ltic_must_read = false;
#endif
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
}

/* ======================================================================
 * Uptime — counted from the PPS, formatted on demand
 *
 * See the block comment on Uptime_t in gpsdo_state.h for the measurement that
 * motivated this and the reason the two writers need no lock.
 * ====================================================================== */
extern SemaphoreHandle_t xTwoHzSemaphore;

/* Seconds between MCU-clock checks. 1024 rather than 1000 so the ppm is a
 * shift, and long enough that the 1 ms resolution of millis() contributes
 * under 1 ppm to the result. */
#define UP_CLKCHK_S   1024u

/* Advance the clock one second on a VALIDATED PPS.
 *
 * Called from the frequency task at the point where ppscount is incremented,
 * i.e. only for a pulse whose interval the OCXO measured as plausible. A
 * spurious edge or a lost fix therefore does not move the clock; the holdover
 * path below picks it up 1.5 s later instead. */
/* When the clock last advanced, from EITHER path, in millis(). This is the
 * whole of the shared state: ONE anchor, not one per source.
 *
 * The first version kept a separate holdover baseline that was reset whenever
 * the PPS spoke, so a single missing pulse was simply dropped — the holdover
 * path woke 1.5 s later, found no baseline, started a fresh one and credited
 * nothing. Simulated at 2 % of pulses missing over an hour it lost 77 seconds,
 * which is worse than the free-running counter it replaced. Anchoring both
 * sources to the same instant fixes it by construction: the holdover path adds
 * whole seconds measured FROM THE LAST ONE COUNTED, wherever it came from, so
 * a gap in the pulses is made up rather than skipped, and the next pulse
 * re-anchors the phase to GPS.
 *
 * The handover is also the one place a second can be counted TWICE: holdover
 * credits a second, the first pulse back arrives 300 ms later and credits
 * another, and one second of wall time has become two. A second is worth
 * crediting at most once,
 * so require 750 ms since the last one: no real pulse ever fails that, pulses
 * being 1000 ms apart, and exactly the one pulse that lands inside a holdover
 * second does. (500 ms was the first attempt and let the case through — the
 * traced handover put the holdover tick at 10501 ms and the first pulse at
 * 11001, exactly on the boundary.) */
static uint32_t s_up_last_ms = 0;

static inline void up_advance(uint32_t at_ms)
{
    gUpSecs++;
    s_up_last_ms = at_ms ? at_ms : 1u;   /* 0 is the "never" sentinel */
}

void uptime_tick_pps(void)
{
    uint32_t now = millis();
    if (s_up_last_ms == 0u || (uint32_t)(now - s_up_last_ms) >= 750u)
        up_advance(now);
    gUpPpsMs = now ? now : 1u;           /* 0 is reserved for "no PPS yet" */

    /* MCU clock against GPS, as a by-product. millis() runs on the same clock
     * as everything else the MCU times, and the PPS is the reference, so the
     * difference over a known number of pulses IS the ppm error. Reported by
     * the CLI; nothing in the loop uses it. */
    static uint32_t chk_ms  = 0;
    static uint32_t chk_cnt = 0;
    if (chk_ms == 0u) { chk_ms = gUpPpsMs; chk_cnt = 0u; return; }
    if (++chk_cnt >= UP_CLKCHK_S) {
        uint32_t elapsed = gUpPpsMs - chk_ms;        /* MCU ms over 1024 GPS s */
        int32_t  err     = (int32_t)elapsed - (int32_t)(UP_CLKCHK_S * 1000u);
        gMcuPpm  = (err * 1000) / (int32_t)UP_CLKCHK_S;   /* err/1.024e6 * 1e6 */
        chk_ms   = gUpPpsMs;
        chk_cnt  = 0u;
    }
}

/* Format the counter. Pure function of gUpSecs — no shared state, no lock, so
 * the caller gets the value as it is at the moment it asks rather than as some
 * other task last left it. That is what removes the beat: the report task
 * calls this on the same PPS that advanced the counter. */
void uptime_snapshot(Uptime_t *out)
{
    uint32_t t = gUpSecs;

    uint32_t days  = t / 86400u; t -= days * 86400u;
    uint8_t  hours = (uint8_t)(t / 3600u); t -= (uint32_t)hours * 3600u;
    uint8_t  mins  = (uint8_t)(t / 60u);
    uint8_t  secs  = (uint8_t)(t - (uint32_t)mins * 60u);

    out->days  = (uint16_t)days;
    out->hours = hours;
    out->mins  = mins;
    out->secs  = secs;

    out->time_str[0] = '0' + hours / 10;
    out->time_str[1] = '0' + hours % 10;
    out->time_str[2] = ':';
    out->time_str[3] = '0' + mins  / 10;
    out->time_str[4] = '0' + mins  % 10;
    out->time_str[5] = ':';
    out->time_str[6] = '0' + secs  / 10;
    out->time_str[7] = '0' + secs  % 10;
    out->time_str[8] = '\0';

    /* Three digits is 2.7 years; clamp rather than print a wrapped number that
     * looks like a fresh boot. */
    uint32_t d = (days > 999u) ? 999u : days;
    out->days_str[0] = '0' + (char)(d / 100u);
    out->days_str[1] = '0' + (char)((d % 100u) / 10u);
    out->days_str[2] = '0' + (char)(d % 10u);
    out->days_str[3] = 'd';
    out->days_str[4] = '\0';
}

/* ======================================================================
 * vUptimeTask — HOLDOVER ONLY. The PPS advances the clock whenever there is
 * one; this task exists so that losing GPS stops the discipline, not the
 * clock.
 *
 * The previous version counted here unconditionally, and dropped the second
 * outright when the uptime mutex was busy — `continue` on a 5 ms timeout, with
 * no record that a tick had been owed. Nothing here can silently lose a second
 * any more: there is no mutex to miss, and the catch-up loop below settles a
 * backlog rather than discarding it.
 * ====================================================================== */
void vUptimeTask(void *pvParameters)
{
    (void)pvParameters;

    /* No half-second parity filter any more. The old one advanced the clock on
     * every second tick and therefore depended on never missing one — and
     * xTwoHzSemaphore is a BINARY semaphore, so a give that arrives before the
     * previous take is simply dropped, which inverts the parity and shifts the
     * whole clock by half a second. What is counted below is elapsed
     * milliseconds, so a missed tick, a late tick or a doubled tick all come
     * out the same. */
    for (;;)
    {
        xSemaphoreTake(xTwoHzSemaphore, portMAX_DELAY);

        /* Before the PPS test below, not after: this loop skips its body
         * whenever the PPS has already counted the second, and the load
         * measurement must not skip with it. */
        cpu_second_tick();

        uint32_t last = gUpPpsMs;
        if (last != 0u && (millis() - last) < 1500u)
            continue;                     /* the PPS has this second */

        /* Holdover, or the first seconds of a cold boot. Count from the
         * crystal and remember when, so a long stall — a blocked task, a
         * flash erase — is made up rather than lost. */
        uint32_t now = millis();
        if (s_up_last_ms == 0u) {
            /* Cold boot, before anything has been counted: there is no elapsed
             * time to make up, so set the anchor and credit nothing. */
            s_up_last_ms = now ? now : 1u;
            continue;
        }
        /* Whole seconds since the last one counted, anchored to that instant so
         * the remainder is carried rather than discarded. A missed tick, a late
         * tick or a doubled tick all come out the same, and a task stalled for a
         * minute makes the minute up. */
        while ((int32_t)(now - s_up_last_ms) >= 1000)
            up_advance(s_up_last_ms + 1000u);
    }
}

/* ======================================================================
 * Serial report helpers
 *
 * All output is assembled into a static buffer (SBUF_SIZE bytes) and
 * flushed with a single Serial.write() call.
 * ====================================================================== */

#define REPORT_SERIAL g_serial

#define SBUF_SIZE 640

/* Append a C-string */
static int sa(char *buf, int pos, const char *s)
{
    while (*s && pos < SBUF_SIZE - 2) buf[pos++] = *s++;
    return pos;
}

/* Append a decimal integer */
static int si(char *buf, int pos, int32_t v)
{
    static char tmp[14];
    ltoa((long)v, tmp, 10);
    return sa(buf, pos, tmp);
}

/* Append unsigned 64-bit */
static int su64(char *buf, int pos, uint64_t v)
{
    static char tmp[22];
    uint32_t hi = (uint32_t)(v >> 32);
    uint32_t lo = (uint32_t)(v & 0xFFFFFFFFUL);
    if (hi > 0)
        snprintf(tmp, sizeof(tmp), "%lu%010lu", (unsigned long)hi, (unsigned long)lo);
    else
        snprintf(tmp, sizeof(tmp), "%lu", (unsigned long)lo);
    return sa(buf, pos, tmp);
}

/* Append double with given decimal places */
static int sd(char *buf, int pos, double v, int dec)
{
    /* dtostrf: Arduino-native, always safe with newlib-nano.
     * Width=-1 = minimum width (no padding). */
    static char tmp[32];
    dtostrf(v, -1, dec, tmp);
    return sa(buf, pos, tmp);
}

/* Append two-digit zero-padded uint8 */
static int s2(char *buf, int pos, uint8_t v)
{
    buf[pos++] = '0' + v / 10;
    buf[pos++] = '0' + v % 10;
    return pos;
}

/* Write a report without ever blocking the caller for long.
 *
 * STM32duino's USBSerial::write() loops while the transmit queue is full for
 * as long as the host is connected. A host that has enumerated the CDC port
 * but is not draining it — a closed terminal, a Windows box that opened the
 * port and walked away, a `screen` session someone suspended — therefore
 * stops the calling task dead, inside the write, after the mutex is taken.
 * The 30 ms mutex timeout does not help: the block is on the far side of it.
 *
 * The task that calls this is vDisplayTask, which also drives the OLED and
 * TFT. So the visible symptom of "USB connected, host
 * not reading" is that the DISPLAY FREEZES, which reads as a crashed board and
 * is nothing of the kind. Reported from the field by Dave (Solder_Junkie) on
 * EEVblog, whose board ran fine until a USB cable went in.
 *
 * The first cut of this guard asked availableForWrite() once and dropped the
 * WHOLE report when it returned less than the report size. That silenced the
 * 1 Hz telemetry on USB CDC entirely: the CDC transmit queue is
 * USB_FS_MAX_PACKET_SIZE * CDC_TRANSMIT_QUEUE_BUFFER_PACKET_NUMBER = 64 * 2
 * = 128 bytes (stm32duino 2.12.0 defaults), the human report is 400+ — so room
 * was always 128 and always less than n, and no report ever went out. On a
 * UART with the 512-byte TX buffer of build_opt.h it happened to fit, which
 * is why the failure looked configuration-dependent.
 *
 * So write in CHUNKS no larger than what the port says it can take now, and
 * give up on the remainder after the per-port write budget. A draining host
 * empties the 128-byte queue in well under a millisecond of polling, so the
 * whole report goes out in a few iterations; a host that is not reading
 * stalls the first chunk and the tail is dropped — which is the intended
 * behaviour, because telemetry is a live stream, not a log, and the next
 * report is a second away. HardwareSerial::write() blocks rather than drops
 * when its buffer fills, but a room-sized chunk never asks it to. */
/* Telemetry uses the same queued serial transport as CLI/LOG.
 * A full TX queue applies backpressure instead of discarding a report tail. */
static bool report_write(const uint8_t *buf, int n)
{
    if (n <= 0)
        return true;
    return REPORT_SERIAL.write(buf, (size_t)n) == (size_t)n;
}

/* ---- Tab-delimited report -------------------------------------------- */
static void print_tab_report(const GpsData_t *g, const FreqSnap_t *f,
                              const CtrlData_t *c, const Uptime_t *u)
{
    static uint64_t line_no = 0;
    static char buf[SBUF_SIZE];
    int p = 0;

    p = su64(buf, p, ++line_no);                    buf[p++] = '\t';
    p = si  (buf, p, g->day);                       buf[p++] = '/';
    p = si  (buf, p, g->month);                     buf[p++] = '/';
    p = si  (buf, p, g->year);                      buf[p++] = ' ';
    p = s2  (buf, p, g->hours);                     buf[p++] = ':';
    p = s2  (buf, p, g->mins);                      buf[p++] = ':';
    p = s2  (buf, p, g->secs);                      buf[p++] = '\t';
    p = sa  (buf, p, u->days_str);                  buf[p++] = ' ';
    p = sa  (buf, p, u->time_str);                  buf[p++] = '\t';
    p = su64(buf, p, f->fcount64);                  buf[p++] = '\t';
    p = su64(buf, p, f->calcfreq64);                buf[p++] = '\t';
    /* An average that has not filled its window yet is missing data, not 0 Hz. */
    if (f->full10)    { p = sd(buf, p, f->avg10,    1); }  buf[p++] = '\t';
    if (f->full100)   { p = sd(buf, p, f->avg100,   2); }  buf[p++] = '\t';
    if (f->full1000)  { p = sd(buf, p, f->avg1000,  3); }  buf[p++] = '\t';
    if (f->full10000) { p = sd(buf, p, f->avg10000, 4); }  buf[p++] = '\t';
    if (f->full20000) { p = sd(buf, p, f->avg20000, 5); }  buf[p++] = '\t';
    p = si  (buf, p, g->sats);                      buf[p++] = '\t';
    /* Tab format keeps numeric HDOP (99.99 in Time Mode) for machine
     * parsing/plotting; the human-readable report shows HDOP:TIME. */
    p = sd  (buf, p, (double)g->hdop/100.0, 2);     buf[p++] = '\t';
    p = si  (buf, p, c->pwm_output);                buf[p++] = '\t';
    p = sd(buf, p,
       ((double)c->avg_vctl_adc / 4096.0) *
       ((c->avg_vdd_adc > 0) ? ((1.21 * 4096.0) / (double)c->avg_vdd_adc) : 3.3),
       3);
buf[p++] = '\t';
    p = sd  (buf, p, (c->avg_vcc_adc /4096.0)*3.3*2.0, 2);    buf[p++] = '\t';
    p = sd  (buf, p, (1.21*4096.0)/(double)c->avg_vdd_adc, 3); buf[p++] = '\t';
    p = sd  (buf, p, g_encl_temp, 1);               buf[p++] = '\t';
    p = sd  (buf, p, g_encl_pres, 1);               buf[p++] = '\t';
    p = sd  (buf, p, g_ocxo_temp, 1);               buf[p++] = '\t';
    p = sd  (buf, p, g_encl_humi, 1);               buf[p++] = '\t';
    p = sd  (buf, p, g_ocxo_volt, 2);               buf[p++] = '\t';
    p = sd  (buf, p, g_ocxo_curr, 0);               buf[p++] = '\t';
#ifdef GPSDO_LTIC
    /* Vphase as 12-bit ADC value (matches André's original TIC column) */
    p = si(buf, p, g_ltic_adc_avg);
#else
    buf[p++] = '0';   /* TIC placeholder — GPSDO_LTIC not enabled */
#endif
    buf[p++] = '\r';  buf[p++] = '\n';

    if (xSemaphoreTake(xSerialMutex, portMAX_DELAY) == pdTRUE) {
        report_write((const uint8_t *)buf, p);
        xSemaphoreGive(xSerialMutex);
    }
}

/* ---- Human-readable report ------------------------------------------- */

static void control_progress_text(char *out, size_t n, const CtrlData_t *c,
                                  gpsdo_control_stage_t stage,
                                  gpsdo_lock_state_t lock_state)
{
    switch (stage) {
    case GPSDO_CONTROL_WARMUP:
        snprintf(out, n, "Control: OCXO warmup %us",
                 (unsigned)g_warmup_remaining);
        break;

    case GPSDO_CONTROL_CALIBRATION:
        if (!g_calib_active) {
            /* CALIBRATION is also the steady state after a blocking
             * prerequisite has failed or is missing. Report what is
             * required now; the [CAL] log already records why the previous
             * attempt failed. A queued manual/automatic request gets its own
             * transient wording instead of the ambiguous "pending". */
            if (!hw_cal_k_valid()) {
                snprintf(out, n, "Control: CT calibration required");
            }
#ifdef GPSDO_LTIC
            else if (c != NULL &&
                     c->active_algo >= 11u && c->active_algo <= 13u &&
                     !hw_cal_ltic_valid()) {
                snprintf(out, n, "Control: LC calibration required");
            }
#endif
            else {
                snprintf(out, n, "Control: calibration requested");
            }
            break;
        }

        switch (g_calib_kind) {
        case CALIB_CT:
            snprintf(out, n, "Control: CT cal %us",
                     (unsigned)g_calib_remaining);
            break;
        case CALIB_LC:
            snprintf(out, n, "Control: LTIC cal %us",
                     (unsigned)g_calib_remaining);
            break;
        default:
            snprintf(out, n, "Control: calibrating");
            break;
        }
        break;

    case GPSDO_CONTROL_WAIT_GPS:
        snprintf(out, n, "Control: waiting for GPS fix");
        break;

    case GPSDO_CONTROL_WAIT_PPS:
        snprintf(out, n, "Control: waiting for PPS");
        break;

    case GPSDO_CONTROL_WAIT_FREQ:
        {
            if (g_pps_timing_transition) {
                snprintf(out, n, "Control: settling GPSPPS timing");
                break;
            }
            const uint32_t have = gFreqSnap.ppscount;
            const uint32_t remaining = (have < 100u) ? (100u - have) : 0u;
            snprintf(out, n, "Control: waiting for frequency average (%lus)",
                     (unsigned long)remaining);
        }
        break;

    case GPSDO_CONTROL_HOLDOVER:
        snprintf(out, n, (c && c->holdover_auto)
                         ? "Control: auto holdover"
                         : "Control: manual holdover");
        break;

    case GPSDO_CONTROL_DISCIPLINE:
    default:
        switch (lock_state) {
        case GPSDO_LOCK_PLCK:
            snprintf(out, n, "Control: discipline  Phase lock");
            break;
        case GPSDO_LOCK_FLCK:
            snprintf(out, n, "Control: discipline  Freq lock");
            break;
        case GPSDO_LOCK_ACQ:
        default:
            snprintf(out, n, "Control: discipline  Acquire");
            break;
        }
        break;
    }
}

static const char *control_status_short_text(const CtrlData_t *c,
                                             gpsdo_control_stage_t stage,
                                             gpsdo_lock_state_t lock_state)
{
    switch (stage) {
    case GPSDO_CONTROL_WAIT_GPS:
        return "WGPS";
    case GPSDO_CONTROL_WAIT_PPS:
        return "WPPS";
    case GPSDO_CONTROL_WAIT_FREQ:
        return "WFREQ";
    case GPSDO_CONTROL_HOLDOVER:
        return (c && c->holdover_auto) ? "AHOLD" : "MHOLD";
    case GPSDO_CONTROL_DISCIPLINE:
        switch (lock_state) {
        case GPSDO_LOCK_PLCK: return "D-PLCK";
        case GPSDO_LOCK_FLCK: return "D-FLCK";
        case GPSDO_LOCK_ACQ:
        default:              return "D-ACQ";
        }
    case GPSDO_CONTROL_WARMUP:
        return "WARMUP";
    case GPSDO_CONTROL_CALIBRATION:
        return "CALIB";
    default:
        return "----";
    }
}

static void print_human_report(const GpsData_t *g, const FreqSnap_t *f,
                                const CtrlData_t *c, const Uptime_t *u,
                                gpsdo_control_stage_t stage,
                                gpsdo_lock_state_t lock_state,
                                bool phase_valid, double phase_ns)
{
    static char buf[SBUF_SIZE];
    int p = 0;

    /* Uptime + UTC date/time + GPS quality */
    p=sa(buf,p,"Up: "); p=sa(buf,p,u->days_str); buf[p++]=' ';
    p=sa(buf,p,u->time_str);
    if (g->valid) {
        p=sa(buf,p,"  UTC: ");
        p=si(buf,p,g->day);   buf[p++]='/';
        p=si(buf,p,g->month); buf[p++]='/';
        p=si(buf,p,g->year);  buf[p++]=' ';
        p=s2(buf,p,g->hours); buf[p++]=':';
        p=s2(buf,p,g->mins);  buf[p++]=':';
        p=s2(buf,p,g->secs);
    }
    p=sa(buf,p,"  GPS:");
    p=sa(buf,p,g->pos_valid ? "FIX" : "NOFIX");
    p=sa(buf,p,"  Sat:"); p=si(buf,p,g->sats);
    if (g->time_mode) {
        p=sa(buf,p,"  HDOP:TIME");
    } else if (g->pos_valid) {
        p=sa(buf,p,"  HDOP:"); p=sd(buf,p,(double)g->hdop/100.0,2);
    } else {
        p=sa(buf,p,"  HDOP:---");
    }
    buf[p++]='\r'; buf[p++]='\n';

    /* Control state is always shown; algorithm detail is appended only
     * once the selected algorithm actually owns the DAC. */
    {
        char ctl[64];
        control_progress_text(ctl, sizeof(ctl), c, stage, lock_state);
        p=sa(buf,p,ctl);

        if (g_calib_active) {
            char cal[64];
            calib_status_get(cal, sizeof(cal));
            if (cal[0] != '\0') {
                p=sa(buf,p," | ");
                p=sa(buf,p,cal);
            }
        }
    }
    if (stage == GPSDO_CONTROL_DISCIPLINE) {
    if (c->active_algo >= 11 && c->active_algo <= 13) {
            /* algorithm number + short name, so the log says which loop is learning */
            const char *algo_name = "?";
            switch (c->active_algo) {
                case 0:  algo_name = "primitive";   break;
    case 11: algo_name = "LTIC-Lars";   break;
                case 12: algo_name = "multi-level"; break;
                case 13: algo_name = "kalman";      break;
                default: break;
            }
            p=sa(buf,p,"  Algo:"); p=si(buf,p,c->active_algo);
            p=sa(buf,p," ("); p=sa(buf,p,algo_name); p=sa(buf,p,")");
            p=sa(buf,p,"  state="); p=sa(buf,p,c->trendstr);

            if (c->active_algo == 11) {
                /* Algo 11 (LTIC-Lars) runs its own PI loop and does NOT use the LRN
                 * feed-forward, so reporting drift/slope/damp here would be stale and
                 * misleading. Show what actually steers it: the frequency scale in
                 * use (auto from CT, or manual LG) and the filtered phase. */
                p=sa(buf,p,"  gain=");
                if (g_lars_gain_auto) p=sa(buf,p,"auto");
                else                  p=sd(buf,p,(double)g_lars.gain,3);
                p=sa(buf,p,"  scale="); p=sd(buf,p,(double)g_lars_scale,0);
                p=sa(buf,p,"  phase="); p=sd(buf,p,(double)g_lars_phase_filt,1);
                p=sa(buf,p,"ns");
            } else if (c->active_algo == 12) {
                /* Algo 12 has no phase detector and no LRN feed-forward. What matters
                 * is the raw count error it accumulates and which level last acted:
                 * a low level means it is correcting often, a high one that it has
                 * settled and is averaging for longer before touching anything. */
                /* static, NOT a local. The stack frame of this function is sized at
                 * compile time, so a struct declared in a branch that never executes
                 * still reserves its space on every call — and this runs inside
                 * vDisplayTask, which also carries four snapshot structs and
                 * display formatting. Keep this static so it does not add to the
                 * task stack on every call. */
                static mlacc_stats_t m;
                mlacc_get_stats(&m);
                p=sa(buf,p,"  ph="); p=si(buf,p,(int)g_last_offset); p=sa(buf,p,"ns");
                p=sa(buf,p,"  level="); p=si(buf,p,(int)m.last_action);
                p=sa(buf,p,"  corr="); p=si(buf,p,(int)m.corrections);
                p=sa(buf,p,"  arm="); p=si(buf,p,(int)m.arms);
                p=sa(buf,p,"  sig="); p=si(buf,p,(int)m.sigma_ns); p=sa(buf,p,"ns");
                p=sa(buf,p,"  zc="); p=si(buf,p,(int)m.zero_cross);
                p=sa(buf,p,"  secs="); p=si(buf,p,(int)m.seconds);
            } else if (c->active_algo == 13) {
                /* Algo 13 (Kalman). What matters is the ESTIMATE, not this second's
                 * reading: the phase and frequency the filter believes, how well it
                 * believes the phase (sigma), and whether it is being fed at all.
                 * static for the same stack reason as the algo-12 block above. */
                static kf_stats_t k;
                kf_get_stats(&k);
                p=sa(buf,p,"  ph="); p=sd(buf,p,(double)k.phase_ns,1); p=sa(buf,p,"ns");
                p=sa(buf,p,"  f="); p=sd(buf,p,(double)k.freq_ns_s * 1000.0,2);
                p=sa(buf,p,"ps/s  sig="); p=sd(buf,p,(double)k.sigma_ns,2);
                p=sa(buf,p,"ns  R="); p=sd(buf,p,(double)k.r_ns,2);
                p=sa(buf,p,"  rej="); p=si(buf,p,(int)k.rejects);
                /* The rate, not just the total: a gate quietly discarding a ninth
                 * of the readings is the kind of thing a cumulative counter hides
                 * for twelve hours. Only shown once it is worth looking at. */
                if (k.rej_pct >= 0.5f) { p=sa(buf,p,"("); p=sd(buf,p,(double)k.rej_pct,1); p=sa(buf,p,"%)"); }
                if (k.r_pinned) p=sa(buf,p,"  Rpin");
                if (k.arms) { p=sa(buf,p,"  arm="); p=si(buf,p,(int)k.arms); }
                if (k.holdover_s) { p=sa(buf,p,"  HOLD="); p=si(buf,p,(int)k.holdover_s);
                                    p=sa(buf,p,"s"); }
            }
            /* qErr is reported beside Vphase below, using the value latched on
             * this LTIC read cycle rather than whatever TIM-TP frame is latest
             * when the human report happens to be printed. */
        } else {
            p=sa(buf,p,"  Algo: 0 (primitive)");
            p=sa(buf,p,"  state="); p=sa(buf,p,c->trendstr);
        }
    }
    buf[p++]='\r'; buf[p++]='\n';

    /* Actuator + oscillator measurement */
    p=sa(buf,p,"PWM:"); p=si(buf,p,c->pwm_output);
    p=sa(buf,p,"  Vctl:"); p=sd(buf,p,
        ((double)c->avg_vctl_adc / 4096.0) *
        ((c->avg_vdd_adc > 0) ? ((1.21 * 4096.0) / (double)c->avg_vdd_adc) : 3.3),
        3);
    p=sa(buf,p,"V  Freq:");
    if (stage == GPSDO_CONTROL_WARMUP) {
        /* Warm-up measurements are intentionally hidden because they are
         * discarded at warm-up completion and are not valid qualification
         * data for the operator. */
        p=sa(buf,p,"---");
    } else {
        if (f->calcfreq64 > 0) { p=su64(buf,p,f->calcfreq64); p=sa(buf,p," Hz"); }
        else                   { p=sa(buf,p,"---"); }
        if (f->full10)    { p=sa(buf,p,"  10s:");  p=sd(buf,p,f->avg10,   1); }
        if (f->full100)   { p=sa(buf,p," 100s:");  p=sd(buf,p,f->avg100,  2); }
        if (f->full1000)  { p=sa(buf,p,"  1ks:");  p=sd(buf,p,f->avg1000, 3); }
        if (f->full10000) { p=sa(buf,p," 10ks:");  p=sd(buf,p,f->avg10000,4); }
    }
    buf[p++]='\r'; buf[p++]='\n';

    /* Sensors */
    p=sa(buf,p,"Encl:"); p=sd(buf,p,g_encl_temp,1); p=sa(buf,p,"C  ");
                        p=sd(buf,p,g_encl_pres,1); p=sa(buf,p,"hPa  ");
                        p=sd(buf,p,g_encl_humi,1); p=sa(buf,p,"%rH  ");
    p=sa(buf,p,"OCXO:"); p=sd(buf,p,g_ocxo_temp,1); p=sa(buf,p,"C  ");
                        p=sd(buf,p,g_ocxo_volt,2); p=sa(buf,p,"V  ");
                        p=sd(buf,p,g_ocxo_curr,0); p=sa(buf,p,"mA");
#ifdef GPSDO_LTIC
    if (stage == GPSDO_CONTROL_DISCIPLINE) {
        p=sa(buf,p,"  Vphase:");
        p=sd(buf,p,(double)g_ltic_voltage,3);
        p=sa(buf,p,"V");

        p=sa(buf,p," qErr:");
        if (!g_qerr_enable) {
            p=sa(buf,p,"off");
        } else if (g_qerr_valid && s_ltic_qerr_valid) {
            p=sd(buf,p,(double)s_ltic_qerr_ns,1);
            p=sa(buf,p,"ns");
        } else {
            p=sa(buf,p,"wait");
        }

        {
            if (g_ltic_cal.ns_per_volt > 1.0f) {
                p=sa(buf,p," dph:");
                if (phase_valid) {
                    p=sd(buf,p,phase_ns,1);
                    p=sa(buf,p,"ns");
                } else {
                    p=sa(buf,p,"ovf");
                }
            }
        }
        if (g_ltic_kept) p=sa(buf,p," LTIC:held");
    }
#else
    (void)phase_valid;
    (void)phase_ns;
#endif
    /* CPU load, appended LAST on purpose: every reader of this line — the
     * tuner, the log scrapers — searches for its field rather than anchoring at
     * the end, but adding a field in the middle is still the kind of change
     * that silently breaks somebody's regex. The end is free. */
    /* cpu_load_tick() used to be called here, which meant TAB (pause telemetry)
     * also paused the load measurement. It is driven from vUptimeTask now. */
    {
        uint8_t ld = cpu_load_pct();
        if (ld <= 100u) { p=sa(buf,p,"  CPU:"); p=si(buf,p,(int)ld); p=sa(buf,p,"%"); }
    }
    /* Per-task breakdown, only when TL 1 asked for it. Appended to the sensor
     * line rather than given one of its own so a capture keeps one row per
     * second and the tuner's parser does not have to learn a new line. */
    if (g_cpu_task_line) {
        /* static for the same stack reason as the algo-12 and algo-13 blocks
         * above: the sensor task has 384 words and this is 96 bytes. */
        static cpu_task_t ct[CPU_TASKS_MAX];
        uint8_t n = cpu_tasks_get(ct, CPU_TASKS_MAX);
        if (n) {
            p=sa(buf,p,"  TL:");
            for (uint8_t i = 0; i < n; i++) {
                p=sa(buf,p," "); p=sa(buf,p,ct[i].name); p=sa(buf,p,"=");
                p=sd(buf,p,(double)ct[i].pct100 / 100.0, 2); p=sa(buf,p,"%");
            }
        }
    }
    buf[p++]='\r'; buf[p++]='\n';
    if (xSemaphoreTake(xSerialMutex, portMAX_DELAY) == pdTRUE) {
#if defined(GPSDO_LTIC) && defined(GPSDO_PPS_CAPTURE)
        // Reuse the existing buffer and keep the whole report under one lock.
        // Reporting is optional; the synchronized snapshot is always updated.
        if (gpsdo_pps_sync_report_enabled()) {
            report_write((const uint8_t *)buf, p);
            static PpsLticSyncSample sample;
            taskENTER_CRITICAL();
            sample = s_pps_ltic_sync;
            taskEXIT_CRITICAL();
            p = 0;
            p = sa(buf,p,"PPSsync: ");
            if (millis() - sample.sampled_ms > 1500u || !sample.voltage_ok) {
                p = sa(buf,p,"no fresh LTIC sample");
            } else {
                p = sa(buf,p,"seq="); p = su64(buf,p,sample.sequence);
                p = sa(buf,p," V="); p = sd(buf,p,sample.voltage,4); p = sa(buf,p,"V");
                p = sa(buf,p," qErr=");
                if (sample.qerr_ok) {
                    p = sd(buf,p,sample.qerr_ns,1); p = sa(buf,p,"ns");
                } else p = sa(buf,p,"---");
                p = sa(buf,p," PICPPS=");
                if (sample.digital.picpps_ok && sample.digital.timer_hz) {
                    p = sd(buf,p,(double)sample.digital.picpps_ticks * 1.0e9 /
                                 sample.digital.timer_hz,1); p = sa(buf,p,"ns");
                } else p = sa(buf,p,"---");
                p = sa(buf,p," UTCPPS=");
                if (sample.digital.utcpps_ok && sample.digital.timer_hz) {
                    p = sd(buf,p,(double)sample.digital.utcpps_ticks * 1.0e9 /
                                 sample.digital.timer_hz,1); p = sa(buf,p,"ns");
                } else p = sa(buf,p,"---");
            }
            buf[p++]='\r'; buf[p++]='\n';
        }
#endif
        buf[p++]='\r'; buf[p++]='\n';
        report_write((const uint8_t *)buf, p);
        xSemaphoreGive(xSerialMutex);
    }
}

/* ======================================================================
 * OLED 128x64 I2C  (U8x8 library, 16 chars × 8 rows)
 *
 * Two alternating pages, switched every OLED_PAGE_SWITCH_SECS seconds:
 *
 *   Page A — GPS focus:
 *     Row 0: LMT:hh:mm:ss DAY      (local time + day; version shown 2 s at boot)
 *     Row 1: F 9999999.9999Hz      (frequency, best precision + Hz at pos 14-15)
 *     Row 2: La  52.12345          (latitude  OR "GPS: acquiring")
 *     Row 3: Lo  23.12345          (longitude OR "Sat: XX        ")
 *     Row 4: Al  175m Sat: 9       (alt+sats OR enclosure temp+pressure)
 *     Row 5: Up 000d 00:00:00      (uptime)
 *     Row 6: 12:34:56  23.4C       (UTC time + enclosure temperature)
 *     Row 7: PWM:40908 AHOLD       (PWM + control/lock state)
 *
 *   Page B — sensors focus:
 *     Row 0: LMT:hh.mm.ss DAY      (same)
 *     Row 1: F 9999999.9999Hz      (frequency, Hz at pos 14-15)
 *     Row 2: EN:23.4C 1013hPa      (enclosure: temp 1dec + pressure 0dec, 16 chars)
 *     Row 3: EN: 45.3%rH           (enclosure: humidity 1dec, 11 chars)
 *     Row 4: OX:55.0C12.05V250     (OCXO: temp 1dec + voltage 2dec + current 0dec, 16 chars)
 *     Row 5: Sat:09 HDOP:0.90     (GPS quality indicators)
 *     Row 6: UTC:hh:mm:ss DAY      (UTC time + day of week)
 *     Row 7: PWM:40908 AHOLD       (same as page A)
 *
 *
 * On page switch: dirty flags cleared for rows 2–6 to force redraw.
 * Row 0 (static title) written only at init.
 * Rows 1 and 7 (frequency and PWM) are identical on both pages and
 * redraw only if their value changes.
 * ====================================================================== */
#ifdef GPSDO_OLED
  #include <U8x8lib.h>

  #if defined(GPSDO_OLED_SH1106)
    static U8X8_SH1106_128X64_NONAME_HW_I2C  s_oled(U8X8_PIN_NONE);
  #elif defined(GPSDO_OLED_SSD1306)
    static U8X8_SSD1306_128X64_NONAME_HW_I2C s_oled(U8X8_PIN_NONE);
  #elif defined(GPSDO_OLED_SSD1309)
    static U8X8_SSD1309_128X64_NONAME0_HW_I2C s_oled(U8X8_PIN_NONE);
  #endif

  static bool s_oled_ok = false;
  static char oled_prev[8][17];   /* previous content per row (16 chars + NUL) */

  /* Write row only if content changed */
  static void oled_set_line(uint8_t row, const char *text)
  {
      char padded[17];
      int i = 0;
      while (text[i] && i < 16) { padded[i] = text[i]; i++; }
      while (i < 16) padded[i++] = ' ';
      padded[16] = '\0';

      if (memcmp(padded, oled_prev[row], 16) == 0) return;
      memcpy(oled_prev[row], padded, 17);

      s_oled.setCursor(0, row);
      s_oled.print(padded);
  }

  /* Invalidate dirty flags for rows first..last, forcing their redraw. */
  static void oled_invalidate_rows(uint8_t first, uint8_t last)
  {
      for (uint8_t r = first; r <= last; r++)
          memset(oled_prev[r], 0, sizeof(oled_prev[r]));
  }
#endif /* GPSDO_OLED */



extern int16_t g_time_offset_min;
extern bool   g_show_local_time;
extern volatile bool     g_calib_active;
extern volatile uint16_t g_calib_remaining;
extern volatile bool     g_warmup_active;
extern volatile uint16_t g_warmup_remaining;
extern volatile bool     g_svin_active;
extern volatile uint16_t g_svin_dur;
extern volatile uint16_t g_svin_acc_m;

/* -----------------------------------------------------------------------
 * day_of_week_str — Zeller's congruence → 3-letter English abbreviation.
 * Returns pointer to a static string: "Mon","Tue","Wed","Thu","Fri","Sat","Sun".
 * Handles the Gregorian calendar correctly for any date 2000-2099.
 * ----------------------------------------------------------------------- */
static const char *day_of_week_str(uint8_t day, uint8_t month, uint16_t year)
{
    static const char * const names[7] = {
        "Sun","Mon","Tue","Wed","Thu","Fri","Sat"
    };
    /* Zeller: shift Jan/Feb to month 13/14 of prior year */
    int m = month, y = (int)year;
    if (m < 3) { m += 12; y--; }
    int k = y % 100;
    int j = y / 100;
    int h = ((int)day + (13*(m+1))/5 + k + k/4 + j/4 - 2*j) % 7;
    if (h < 0) h += 7;
    /* h: 0=Sat,1=Sun,2=Mon,...,6=Fri → map to Sun=0 */
    static const int zeller_to_sun[7] = {6, 0, 1, 2, 3, 4, 5};
    return names[zeller_to_sun[h]];
}

/* -----------------------------------------------------------------------
 * apply_time_offset — add g_time_offset_min minutes to UTC h:m:s, adjusting
 * the date if that crosses midnight in either direction.
 *
 * Minutes, not hours: half-hour zones (India +5:30, Chatham +12:45) mean the
 * minutes field shifts too, so the old hours-only version could never be
 * right there. Working in total minutes-from-midnight also makes the wrap
 * arithmetic a plain loop instead of the tangle of ifs it replaced.
 * ----------------------------------------------------------------------- */
static uint8_t days_in(uint8_t mon, uint16_t yr)
{
    static const uint8_t dim[13] = { 0, 31,28,31,30,31,30,31,31,30,31,30,31 };
    if (mon < 1 || mon > 12) return 30;      /* garbage in — don't index off the end */
    uint8_t d = dim[mon];
    /* Proper leap rule, not just yr%4: 2100 is not a leap year, and this
     * firmware may well outlive the assumption. */
    if (mon == 2 && ((yr % 4 == 0 && yr % 100 != 0) || yr % 400 == 0)) d = 29;
    return d;
}

static void apply_time_offset(uint8_t  utc_h,  uint8_t utc_m,  uint8_t utc_s,
                               uint8_t  utc_day, uint8_t utc_mon, uint16_t utc_yr,
                               uint8_t *lh, uint8_t *lm, uint8_t *ls,
                               uint8_t *ld, uint8_t *lmo, uint16_t *lyr)
{
    int32_t tot  = (int32_t)utc_h * 60 + utc_m + g_time_offset_min;
    int8_t  dday = 0;
    while (tot <    0) { tot += 1440; dday--; }
    while (tot >= 1440) { tot -= 1440; dday++; }

    *lh = (uint8_t)(tot / 60);
    *lm = (uint8_t)(tot % 60);
    *ls = utc_s;
    *ld = utc_day; *lmo = utc_mon; *lyr = utc_yr;

    if (dday > 0) {
        (*ld)++;
        if (*ld > days_in(*lmo, *lyr)) {
            *ld = 1;
            if (++(*lmo) > 12) { *lmo = 1; (*lyr)++; }
        }
    } else if (dday < 0) {
        if (*ld > 1) {
            (*ld)--;
        } else {
            if (*lmo > 1) (*lmo)--; else { *lmo = 12; (*lyr)--; }
            *ld = days_in(*lmo, *lyr);
        }
    }
}

/* LTIC globals (defined in this file; referenced here for clarity) */
#ifdef GPSDO_LTIC
  /* g_ltic_voltage is defined as a global in this translation unit */
  /* g_ltic_adc_avg is also defined in this translation unit        */
#endif

/* ======================================================================
 * vDisplayTask
 *
 * Woken by vFreqRelayTask notification (~1 Hz per PPS) or after 1100 ms
 * fallback timeout. In tunnel mode, GpsTask sends the notification every
 * 1 s so all displays keep refreshing.
 * ====================================================================== */
void vDisplayTask(void *pvParameters)
{
    (void)pvParameters;

    /* ---- Hardware init ---- */

#ifdef GPSDO_OLED
    /* OLED init — must hold xWireMutex. s_oled.begin() touches the shared
     * Wire peripheral, so let the first sensor cycle finish and acquire the
     * mutex before initializing the display. */
    vTaskDelay(pdMS_TO_TICKS(200));
    s_oled_ok = gpsdo_hw_is_present(GPSDO_HW_OLED);
    if (s_oled_ok && xSemaphoreTake(xWireMutex, pdMS_TO_TICKS(500)) == pdTRUE) {
        s_oled.begin();               /* also calls Wire.begin()           */
        #if GPSDO_OLED_FLIP
            s_oled.setFlipMode(1);
        #endif
        if (s_oled_ok) {
            s_oled.clear();
            memset(oled_prev, 0, sizeof(oled_prev));
            /* Character-mode boot splash (U8x8, no graphics buffer):
             *   rows 0-1: big "GPSDO" via draw2x2String (uses a 2x2 font)
             *   row3: version   row5: sine accent   row7: footer
             * Replaced by the live clock once oled_splash_done. */
            s_oled.setFont(u8x8_font_chroma48medium8_r);
            s_oled.draw2x2String(3, 0, "GPSDO");        /* 10 cols, centred in 16 */
            { char vl[17]; int vlen = (int)strlen(PROGRAM_VERSION);
              int vcol = (16 - vlen) / 2; if (vcol < 0) vcol = 0;
              s_oled.drawString(vcol, 3, PROGRAM_VERSION); (void)vl; }
            s_oled.drawString(0, 5, "~~~~~~~~~~~~~~~~");
            s_oled.drawString(1, 6, "jmnlabs zszs73");   /* 14 ch, fits 16 col */
            s_oled.drawString(7, 7, "AI");
            /* Row 0 not cached → forced redraw to clock after splash */
        }
        xSemaphoreGive(xWireMutex);
        gpsdo_hw_set_initialized(GPSDO_HW_OLED, true);
    } else if (s_oled_ok) {
        s_oled_ok = false;
        gpsdo_hw_set_initialized(GPSDO_HW_OLED, false);
        gpsdo_log_event(
            GPSDO_LOG_WARN, "DISPLAY",
            "OLED was detected but initialization could not access the I2C bus; OLED output unavailable.");
    }
#endif /* GPSDO_OLED */





    /* ---- State for alternating displays ---- */
#ifdef GPSDO_OLED
    uint8_t  oled_page         = 0;              /* 0 = GPS focus, 1 = sensors */
    uint32_t oled_page_counter = 0;              /* PPS ticks on current page  */
    bool     oled_splash_done  = false;          /* true after 4.5-s version splash */
    uint32_t oled_splash_ms    = millis();       /* timestamp of OLED init       */
#endif

    /* Keep the display task awake fast enough for the 200 ms
     * auto-holdover alarm LED blink. */
    bool     fast_led_active = false;

    /* Telemetry has its own simple 1 Hz MCU-clock cadence. */
    uint32_t last_report_ms = millis();

    for (;;)
    {
        /* Display updates may still be woken early by task notifications or
         * animations. Never sleep past the next 1 Hz telemetry tick. */
        bool anim_active = g_warmup_active || g_svin_active || g_calib_active;
        uint32_t wake_ms = fast_led_active ? 100 : (anim_active ? 150 : 1100);

        uint32_t report_elapsed_ms = millis() - last_report_ms;
        uint32_t report_wait_ms =
            (report_elapsed_ms >= 1000u) ? 1u : (1000u - report_elapsed_ms);
        if (report_wait_ms < wake_ms)
            wake_ms = report_wait_ms;

        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(wake_ms));

        /* ---- Snapshot shared state ---- */
        FreqSnap_t snap_f;
        GpsData_t  snap_g;
        CtrlData_t snap_c;
        Uptime_t   snap_u;

        /* Keep the last valid control snapshot. A temporary xCtrlMutex
         * timeout must not leave snap_c uninitialised. */
        static CtrlData_t s_last_c;
        static bool       s_last_c_ok = false;

        memset(&snap_f, 0, sizeof(snap_f));
        memset(&snap_g, 0, sizeof(snap_g));
        memset(&snap_c, 0, sizeof(snap_c));

        if (xSemaphoreTake(xFreqMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            snap_f = gFreqSnap;
            xSemaphoreGive(xFreqMutex);
        }
        if (xSemaphoreTake(xGpsMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            snap_g = gGps;
            xSemaphoreGive(xGpsMutex);
        }
        if (xSemaphoreTake(xCtrlMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
            snap_c = gCtrl;
            xSemaphoreGive(xCtrlMutex);
            s_last_c = snap_c;
            s_last_c_ok = true;
        } else if (s_last_c_ok) {
            snap_c = s_last_c;
        }
        uptime_snapshot(&snap_u);   /* pure function of the counter; no lock */

        /* Qualify once per cycle, independently of serial/OLED output.
         * In particular, observe non-discipline stages so holdover and
         * calibration clear the qualification timers. Both outputs reuse
         * the same lock state and the report reuses the same phase sample. */
        const gpsdo_control_stage_t stage = gpsdo_control_stage();
        double phase_ns = 0.0;
        bool phase_valid = false;
#ifdef GPSDO_LTIC
        if (stage == GPSDO_CONTROL_DISCIPLINE)
            phase_valid = ltic_display_phase(&phase_ns);
#endif
        const gpsdo_lock_state_t lock_state = gpsdo_control_lock_update(
            stage, snap_c.active_algo, snap_f.full100, snap_f.avg100,
            phase_valid, phase_ns);

        fast_led_active = snap_c.holdover_auto;
        /* ---- Alarm LED state machine ----
         *
         * State | Condition                            | Behaviour
         * ------+--------------------------------------+----------------------
         * ON    | No GPS fix                           | Alarm on steady
         * OFF   | Fix OK, no holdover                  | Normal operation
         * SLOW  | Fix OK, manual holdover (user MH)    | 1000 ms pulse
         * FAST  | Fix lost during operation,           | 200 ms pulse
         *       | auto-holdover engaged                |
         *
         * When fix returns after auto-holdover, control task clears
         * holdover_auto and holdover_mode -> alarm turns OFF.
         */
        {
            static uint32_t led_blink_last = 0;
            static bool     led_blink_state = false;
            uint32_t now_ms = millis();

            bool fix     = snap_g.pos_valid;
            bool hold    = snap_c.holdover_mode;
            bool hold_auto = snap_c.holdover_auto;

            bool startup_pending =
                g_warmup_active || g_svin_active || g_calib_active;

            if (startup_pending || (!fix && !hold_auto)) {
                /* Startup not yet qualified, or no fix before auto-holdover — alarm */
                digitalWrite(PIN_ALARM_LED, HIGH);   /* ON steady */
                led_blink_state = false;
            } else if (fix && !hold) {
                /* Fix acquired, disciplined mode — normal operation */
                digitalWrite(PIN_ALARM_LED, LOW);    /* OFF */
                led_blink_state = false;
            } else if (hold && !hold_auto) {
                /* Manual holdover — slow pulse 1000 ms */
                if ((now_ms - led_blink_last) >= LED_SLOW_BLINK_MS) {
                    led_blink_last  = now_ms;
                    led_blink_state = !led_blink_state;
                    digitalWrite(PIN_ALARM_LED, led_blink_state ? HIGH : LOW);
                }
            } else {
                /* Auto-holdover (fix lost during operation) — fast pulse 200 ms */
                if ((now_ms - led_blink_last) >= LED_FAST_BLINK_MS) {
                    led_blink_last  = now_ms;
                    led_blink_state = !led_blink_state;
                    digitalWrite(PIN_ALARM_LED, led_blink_state ? HIGH : LOW);
                }
            }
        }

        /* ---- Serial report (skipped when paused via RP command, and —
         * without Bluetooth — muted during GPS tunnel so telemetry never
         * pollutes the NMEA/UBX stream on the shared USB port; with BT the
         * report lives on Serial2 and does not clash with the USB bridge) */
        EventBits_t bits = xEventGroupGetBits(xSysEvents);
#ifndef GPSDO_BLUETOOTH
        bool tunnel_mute = (bits & EVT_TUNNEL_MODE) != 0;
#else
        bool tunnel_mute = false;
#endif
        /* Telemetry is paced only by the MCU clock: one report per second.
         * PPS, GPS state and holdover affect the data, never the report cadence. */
        uint32_t report_now_ms = millis();
        if ((report_now_ms - last_report_ms) >= 1000u) {
            last_report_ms = report_now_ms;

            if (!g_report_paused && !tunnel_mute) {
                if (bits & EVT_REPORT_TAB)
                    print_tab_report  (&snap_g, &snap_f, &snap_c, &snap_u);
                else
                    print_human_report(&snap_g, &snap_f, &snap_c, &snap_u,
                                       stage, lock_state, phase_valid, phase_ns);
            }
        }

        /* ==============================================================
         * OLED update
         * ============================================================== */
#ifdef GPSDO_OLED
        if (s_oled_ok && xSemaphoreTake(xWireMutex, pdMS_TO_TICKS(30)) == pdTRUE) {
            char line[18];

            /* Keep the entire OLED on the boot splash until the timer expires.
             * We already hold xWireMutex here, so cleanup must not take it again. */
            if (!oled_splash_done &&
                (millis() - oled_splash_ms) >= 4500UL) {
                oled_splash_done = true;
                s_oled.setFont(u8x8_font_chroma48medium8_r);
                s_oled.clear();
                for (uint8_t r = 0; r < 8; r++) {
                    s_oled.setCursor(0, r);
                    s_oled.print("                ");
                }
                memset(oled_prev, 0, sizeof(oled_prev));
            }

            if (oled_splash_done) {
            /* ---- Page switch ---- */
            if (++oled_page_counter >= OLED_PAGE_SWITCH_SECS) {
                oled_page_counter = 0;
                oled_page         = oled_page ^ 1u;   /* toggle 0↔1 */
                /* Invalidate rows 2–6 so they redraw for the new page */
                oled_invalidate_rows(2, 6);
            }

            /* ---- Row 0: LMT clock + day ----
             * The 4.5 s boot splash is handled above and protects all 8 rows.
             * Normal: "LMT:hh:mm:ss DAY" — local time + 3-letter day name (16 chars).
             * Format: "LMT:" (4) + "hh:mm:ss" (8) + " " (1) + "DAY" (3) = 16. */
            {
                char row0[17];
                if (snap_g.valid) {
                    uint8_t lh, lm, ls, ld, lmo;
                    uint16_t lyr;
                    apply_time_offset(snap_g.hours, snap_g.mins, snap_g.secs,
                                      snap_g.day,   snap_g.month, snap_g.year,
                                      &lh, &lm, &ls, &ld, &lmo, &lyr);
                    const char *dow = day_of_week_str(ld, lmo, lyr);
                    snprintf(row0, sizeof(row0), "LMT:%02d:%02d:%02d %s",
                             lh, lm, ls, dow);
                } else {
                    snprintf(row0, sizeof(row0), "LMT:--:--:-- ---");
                }
                oled_set_line(0, row0);
            }

            /* ---- Row 1: frequency (identical on both pages) ----
             * Layout (16 chars): F + 13-char right-justified number + Hz
             *   Hz lands on positions 14-15 (last 2 chars of the 16-char row).
             *   e.g. "F 9999999.9999Hz"  (dtostrf width=13, 4 decimals)
             *        "F  9999999.999Hz"  (3 decimals)
             *        "F     10000000Hz"  (integer fallback) */
            if (g_svin_active)
                snprintf(line,sizeof(line),"F SVIN%3us %2um", (unsigned)g_svin_dur, (unsigned)g_svin_acc_m);
            else if (g_warmup_active)
                snprintf(line,sizeof(line),"F WARMUP %3us  ", (unsigned)g_warmup_remaining);
            else if (g_calib_active)
                snprintf(line,sizeof(line),"F  CAL %3us    ", (unsigned)g_calib_remaining);
            else if (snap_f.full10000)
                { static char ff[15]; dtostrf(snap_f.avg10000,13,4,ff); snprintf(line,sizeof(line),"F%sHz",ff); }
            else if (snap_f.full1000)
                { static char ff[15]; dtostrf(snap_f.avg1000, 13,3,ff); snprintf(line,sizeof(line),"F%sHz",ff); }
            else if (snap_f.full100)
                { static char ff[15]; dtostrf(snap_f.avg100,  13,2,ff); snprintf(line,sizeof(line),"F%sHz",ff); }
            else if (snap_f.full10)
                { static char ff[15]; dtostrf(snap_f.avg10,   13,1,ff); snprintf(line,sizeof(line),"F%sHz",ff); }
            else if (snap_f.calcfreqint > 0)
                { char ft[13]; ltoa(snap_f.calcfreqint,ft,10); snprintf(line,sizeof(line),"F%13sHz",ft); }
            else
                snprintf(line,sizeof(line),"F  no signal    ");
            oled_set_line(1, line);

            /* ---- Rows 2–6: page-dependent content ---- */
            if (oled_page == 0) {

                /* PAGE A: GPS position focus */
                if (snap_g.pos_valid) {
                    /* Row 2: latitude */
                    { static char ff[14]; dtostrf(snap_g.lat,10,5,ff); snprintf(line,sizeof(line),"La%s",ff); }
                    oled_set_line(2, line);
                    /* Row 3: longitude */
                    { static char ff[14]; dtostrf(snap_g.lon,10,5,ff); snprintf(line,sizeof(line),"Lo%s",ff); }
                    oled_set_line(3, line);
                    /* Row 4: altitude + satellites */
                    { static char fa[8]; dtostrf(snap_g.alt,5,0,fa); snprintf(line,sizeof(line),"Al%sm Sat:%2d",fa,snap_g.sats); }
                    oled_set_line(4, line);
                } else {
                    snprintf(line,sizeof(line),"GPS: acquiring  ");  oled_set_line(2,line);
                    snprintf(line,sizeof(line),"Sat: %2d         ",snap_g.sats); oled_set_line(3,line);
                    { static char ft[6],fp[7]; dtostrf(g_encl_temp,4,1,ft); dtostrf(g_encl_pres,5,0,fp); snprintf(line,sizeof(line),"EN:%sC%shPa",ft,fp); }
                    oled_set_line(4, line);
                }
                /* Row 5: uptime */
                snprintf(line,sizeof(line),"Up %s %s",snap_u.days_str,snap_u.time_str);
                oled_set_line(5, line);
                /* Row 6 (Page A): UTC date in dd/mm/yyyy format (10 chars).
                 * Date fits comfortably in 16 chars with no overflow risk.
                 * Time moved to Page B row 6; temperature shown on row 4 fallback. */
                if (snap_g.valid)
                    snprintf(line, sizeof(line), "%02d/%02d/%04u",
                             snap_g.day, snap_g.month, snap_g.year);
                else
                    snprintf(line, sizeof(line), "--/--/----");
                oled_set_line(6, line);

            } else {

                /* PAGE B: sensors + date focus */
                /* Row 2: enclosure temperature + pressure */
                /* EN: + temp(4,1) + C + pres(5,0) + hPa = 3+4+1+5+3 = 16 chars */
                { static char ft[6],fp[7]; dtostrf(g_encl_temp,4,1,ft); dtostrf(g_encl_pres,5,0,fp); snprintf(line,sizeof(line),"EN:%sC%shPa",ft,fp); }
                oled_set_line(2, line);
                /* Row 3: enclosure humidity */
                /* EN: + humi(5,1) + %rH = 3+5+3 = 11 chars */
                { static char fh[7]; dtostrf(g_encl_humi,5,1,fh); snprintf(line,sizeof(line),"EN:%s%%rH",fh); }
                oled_set_line(3, line);
                /* Row 4: OCXO */
                /* OX: + temp(4,1) + C + volt(4,2) + V + curr(3,0) = 3+4+1+4+1+3 = 16 chars */
                { static char ft[6],fv[6],fi[5];
                  dtostrf(g_ocxo_temp,4,1,ft);
                  dtostrf(g_ocxo_volt,4,2,fv);
                  dtostrf(g_ocxo_curr,3,0,fi);
                  snprintf(line,sizeof(line),"OX:%sC%sV%s",ft,fv,fi);
                }
                oled_set_line(4, line);
                /* Row 5: satellites + HDOP */
                { static char fh[6];
                  if (snap_g.time_mode) {
                      snprintf(line,sizeof(line),"Sat:%2d HDOP:TIME",snap_g.sats);
                  } else {
                      dtostrf((double)snap_g.hdop/100.0,4,2,fh);
                      snprintf(line,sizeof(line),"Sat:%2d HDOP:%s",snap_g.sats,fh);
                  } }
                oled_set_line(5, line);
                /* Row 6 (Page B): UTC time + day of week.
                 * Format: "UTC:hh:mm:ss DAY" — exactly 16 chars.
                 * "UTC:" (4) + "hh:mm:ss" (8) + " " (1) + "DAY" (3) = 16. */
                if (snap_g.valid) {
                    const char *dow = day_of_week_str(snap_g.day, snap_g.month, snap_g.year);
                    snprintf(line, sizeof(line), "UTC:%02d:%02d:%02d %s",
                             snap_g.hours, snap_g.mins, snap_g.secs, dow);
                } else {
                    snprintf(line, sizeof(line), "UTC:--:--:-- ---");
                }
                oled_set_line(6, line);
            }

            /* ---- Row 7: algorithm phase + control/lock state (both pages) ----
             * Columns 1..9  : signed phase from the active discipline algorithm
             * Column 10     : separator space
             * Columns 11..16: fixed-position control/lock state
             *
             * This is not the live LTIC detector reading (dph):
             *   Algo 11 -> filtered PI-loop phase
             *   Algo 12 -> exact mean of current accumulator history
             *   Algo 13 -> Kalman phase estimate
             *
             * Outside DISCIPLINE, or if unavailable, show Ph:---ns. */
            {
                char phase_line[17];
                memset(phase_line, ' ', 16);
                phase_line[16] = '\0';

                char phase_field[10] = "Ph:---ns";

#ifdef GPSDO_LTIC
                double ph_ns = 0.0;
                bool ph_ok = false;

                if (stage == GPSDO_CONTROL_DISCIPLINE) {
                    if (snap_c.active_algo == 11) {
                        ph_ns = (double)g_lars_phase_filt;
                        ph_ok = true;
                    } else if (snap_c.active_algo == 12) {
                        ph_ok = mlacc_phase_mean(&ph_ns);
                    } else if (snap_c.active_algo == 13) {
                        kf_stats_t k;
                        kf_get_stats(&k);
                        ph_ns = (double)k.phase_ns;
                        ph_ok = true;
                    }
                }

                if (ph_ok) {
                    const double a = fabs(ph_ns);
                    const char sign = (ph_ns < 0.0) ? '-' : '+';
                    char num[8];

                    /* Keep the complete phase field inside columns 0..8.
                     * Small offsets retain 0.1 ns resolution; larger ns values
                     * use integers. Above 1000 ns switch to ASCII "us". */
                    if (a < 9.95) {
                        dtostrf(a, -1, 1, num);
                        snprintf(phase_field, sizeof(phase_field),
                                 "Ph:%c%sns", sign, num);
                    } else if (a < 999.5) {
                        const unsigned long ns =
                            (unsigned long)(a + 0.5);
                        snprintf(phase_field, sizeof(phase_field),
                                 "Ph:%c%luns", sign, ns);
                    } else {
                        const double us = a / 1000.0;

                        if (us < 9.95) {
                            dtostrf(us, -1, 1, num);
                            snprintf(phase_field, sizeof(phase_field),
                                     "Ph:%c%sus", sign, num);
                        } else if (us < 999.5) {
                            const unsigned long whole_us =
                                (unsigned long)(us + 0.5);
                            snprintf(phase_field, sizeof(phase_field),
                                     "Ph:%c%luus", sign, whole_us);
                        } else {
                            /* Outside the useful display range; do not let a
                             * long number overwrite the state field. */
                            snprintf(phase_field, sizeof(phase_field),
                                     "Ph:%cOVFus", sign);
                        }
                    }
                }
#endif

                size_t plen = strlen(phase_field);
                if (plen > 9) plen = 9;
                memcpy(&phase_line[0], phase_field, plen);

                const char *state = control_status_short_text(&snap_c, stage, lock_state);
                size_t slen = strlen(state);
                if (slen > 6) slen = 6;
                memcpy(&phase_line[10], state, slen);

                oled_set_line(7, phase_line);
            }

            } /* oled_splash_done */

            xSemaphoreGive(xWireMutex);
        }
#endif /* GPSDO_OLED */

        /* ==============================================================
         * TFT 240x320 update (SPI1 — exclusive bus, no mutex)
         * ============================================================== */


    } /* for(;;) */
}
