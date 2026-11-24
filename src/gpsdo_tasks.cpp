/**
 * gpsdo_tasks.cpp — Sensor, Display and Uptime tasks
 *
 * Part of GPSDO FreeRTOS v1.07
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
#include "gpsdo_algorithms.h"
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

/* ltic_read_fast — read PA1 (the TIC ramp) ~50 µs after the PPS edge, from
 * vFreqRelayTask (which is woken directly by the GPS-PPS ISR). Oversamples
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
        const float a = g_ltic_cal.zero_offset - 0.55f * span_v;
        const float b = g_ltic_cal.zero_offset + 0.55f * span_v;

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

#ifdef GPSDO_LTIC_ACTIVE_RESET
    pinMode(PIN_LTIC_VPHASE, OUTPUT);
    digitalWrite(PIN_LTIC_VPHASE, LOW);
    delayMicroseconds(LTIC_RESET_US);
    pinMode(PIN_LTIC_VPHASE, INPUT_ANALOG);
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
    if (g_ltic_cal.ns_per_volt <= 1.0f)
        valid = false;

    if (ns_out)
        *ns_out = ns - (double)s_ltic_qerr_ns;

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

static void control_progress_text(char *out, size_t n, const CtrlData_t *c)
{
    switch (gpsdo_control_stage()) {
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
        switch (gpsdo_control_lock_state()) {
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

static const char *control_status_short_text(const CtrlData_t *c)
{
    switch (gpsdo_control_stage()) {
    case GPSDO_CONTROL_WAIT_GPS:
        return "WGPS";
    case GPSDO_CONTROL_WAIT_PPS:
        return "WPPS";
    case GPSDO_CONTROL_WAIT_FREQ:
        return "WFREQ";
    case GPSDO_CONTROL_HOLDOVER:
        return (c && c->holdover_auto) ? "AHOLD" : "MHOLD";
    case GPSDO_CONTROL_DISCIPLINE:
        switch (gpsdo_control_lock_state()) {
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
                                const CtrlData_t *c, const Uptime_t *u)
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
        control_progress_text(ctl, sizeof(ctl), c);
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
    if (gpsdo_control_algorithm_active()) {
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
                 * TFT_eSPI's font rendering. Twenty bytes was enough to take the
                 * display task over its stack and the symptom was a white screen:
                 * the task died before tft.init() ever ran. Only this task calls it,
                 * so static costs nothing and is safe. */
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
    if (gpsdo_control_stage() == GPSDO_CONTROL_WARMUP) {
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
    if (gpsdo_control_algorithm_active()) {
        p=sa(buf,p,"  Vphase:");
        p=sd(buf,p,(double)g_ltic_voltage,3);
        p=sa(buf,p,"V");

        p=sa(buf,p," qErr:");
        if (!g_qerr_enable) {
            p=sa(buf,p,"off");
        } else if (s_ltic_qerr_valid) {
            p=sd(buf,p,(double)s_ltic_qerr_ns,1);
            p=sa(buf,p,"ns");
        } else {
            p=sa(buf,p,"wait");
        }

        {
            double ph_ns = 0.0;
            bool ok = ltic_display_phase(&ph_ns);

            if (g_ltic_cal.ns_per_volt > 1.0f) {
                p=sa(buf,p," dph:");
                if (ok) {
                    p=sd(buf,p,ph_ns,1);
                    p=sa(buf,p,"ns");
                } else {
                    p=sa(buf,p,"ovf");
                }
            }
        }
        if (g_ltic_kept) p=sa(buf,p," LTIC:held");
    }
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
    buf[p++]='\r'; buf[p++]='\n';

    if (xSemaphoreTake(xSerialMutex, portMAX_DELAY) == pdTRUE) {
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

/* ======================================================================
 * TFT SPI  (TFT_eSPI library, ILI9341 / ST7789 320x240, ILI9488 480x320)
 *
 * Landscape, hardware SPI1 (PA5/PA7), exclusive bus — no mutex needed (only
 * vDisplayTask touches it). The layout below is authored for 320x240 and
 * scaled up to 480x320 (ILI9488) at compile time via TFT_SX/TFT_SY/TFT_F
 * (see gpsdo_config.h). The ILI9488 path is UNTESTED — no panel on hand yet.
 *
 * Layout (landscape 320 x 240, scaled x1.5 wide / x1.33 tall for 480x320):
 *
 *  y=  0..23  ── header bar (navy):  "GPSDO v0.xx"      "LMT 14:32:45 Thu"
 *  y= 30..62  ── FREQUENCY, font 4 doubled, centred, colour-coded:
 *                  green  = locked (trend "hit")
 *                  white  = adjusting
 *                  orange = holdover
 *                  red    = no signal
 *  y= 70..151 ── info grid, font 2, two columns (left x=8, right x=168):
 *                  UTC:12:32:45 Thu  │  Sat: 9 HDOP:0.90
 *                  11/06/2026        │  Lat: 52.123456
 *                  Up 000d 02:15:33  │  Lon: 23.123456
 *                  Algo:11 LOCK      │  Alt: 175m
 *                  PWM:44653 V:1.97  │  OX:12.05V 250mA
 *                (480 panel only: the Alt cell is split and its right half
 *                 carries qErr, so the fix data sits together; Vcc — the 5 V
 *                 rail — then sits beside Vdd in the phase row below, so the
 *                 supplies sit together too. At 320 the Alt cell stays whole
 *                 and qErr stays in the phase row: Alt and qErr want ~168 px
 *                 there and the cell is 148.)
 *  y=156..195 ── sensor row, font 2:
 *                  EN:23.4C 1013hPa │  EN:22.1C 45.3%rH
 *                (480 panel: two rows, grouped by column rather than by
 *                 sensor — enclosure fields take the left column, the phase field
 *                 and the supply rails the right:
 *                  EN: 23.40 C 1013.25 hPa │ Vph: 3.077 V dph: +1390ns
 *                  EN: 22.10 C    45.30 % rH │ Vcc: 4.98 V     Vdd: 3.29 V
 *                 Without LTIC the phase field is absent and its half stays
 *                 empty; the rails do not depend on it.)
 *  y=204..239 ── status bar, font 4, full width, colour-coded background:
 *                  green  "DISCIPLINED  FIX OK"
 *                  orange "HOLDOVER (manual)"
 *                  red    "HOLDOVER (fix lost)" / "WAITING FOR GPS FIX"
 *                A background survey-in appends itself to whichever line is
 *                showing — "DISCIPLINED  FIX OK SURVEY" ("SV" at 320) — and
 *                disappears when the receiver reaches Time Mode.
 *
 * Selective redraw: every value cell caches its previous string and is
 * redrawn only on change (setTextPadding clears the old glyphs).
 * ====================================================================== */
#ifdef GPSDO_TFT
  #include <TFT_eSPI.h>   /* pulls in Extensions/Sprite.h → TFT_eSprite */

  /* Forward declarations — implementations are further down this file */
  static const char *day_of_week_str(uint8_t day, uint8_t month, uint16_t year);
  static void apply_time_offset(uint8_t  utc_h,  uint8_t utc_m,  uint8_t utc_s,
                                uint8_t  utc_day, uint8_t utc_mon, uint16_t utc_yr,
                                uint8_t *lh, uint8_t *lm, uint8_t *ls,
                                uint8_t *ld, uint8_t *lmo, uint16_t *lyr);

  static TFT_eSPI s_tft;
  static bool     s_tft_ok = false;

  /* Colours (RGB565) */
  #define TFT_COL_BG      TFT_BLACK
  #define TFT_COL_HEADER  0x0A33u        /* dark navy           */
  #define TFT_COL_LABEL   0x0C1Fu        /* brighter navy — data labels */
  #define TFT_COL_VALUE   TFT_WHITE      /* white — data values          */

  /* Frame/separator colour — white on both panels. Besides matching the big
   * panel, this is what lets the 1-bit data sprite carry the frame itself:
   * that sprite has exactly two colours (white and background), so a navy
   * frame could not be drawn into it and had to be repainted on the panel
   * after every push. White means frame and text go out together in one
   * atomic transfer. */
  #define TFT_COL_FRAME   TFT_WHITE
  #define TFT_COL_LOCK    0x07E0u        /* green                        */
  #define TFT_COL_FREQ    TFT_WHITE      /* white — frequency (green on lock) */
  #define TFT_COL_HOLD    0xFC60u        /* orange              */
  #define TFT_COL_ALERT   0xF800u        /* red                 */
  /* Yellow. Reserved: it carried the SURVEY notice in the header until that
   * moved onto the status bar, where the text is black on a colour-coded band
   * and needs no accent of its own. Kept as a palette slot because the header
   * sprite is 4-bit and has fifteen spare entries anyway. */
#define TFT_COL_NOTICE  0xFFE0u        /* yellow              */
  #define TFT_COL_SINEL   0x3D7Fu        /* blue  (left wave)   */
  #define TFT_COL_SINER   0xFD80u        /* amber (right wave)  */

  /* ── Freq-band sprite (4-bit double buffer) ──────────────────────────────
   * The frequency readout and the busy message (SVIN/WARMUP/CAL) share the
   * band between the header separator (y=TFT_SY(22)) and the freq separator
   * (y=TFT_SY(58)). The old code drew directly to the panel: setTextPadding
   * erased ~16 k px (480×34) of background BEFORE each redraw, and that
   * erase-then-draw on the live panel flickered visibly once per second.
   *
   * The 4-bit sprite erases + draws the whole band in RAM (invisible) then
   * pushes it to the panel in ONE continuous transfer. The separator and the
   * side rails are never touched, so the frame stays intact. Memory cost:
   *   480×36 × 0.5 B = 8.6 KB   (ILI9488)
   *   320×36 × 0.5 B = 5.8 KB   (ILI9341/ST7789)
   * Both sit well inside the 128 KB RAM of the F411.
   *
   * Palette (16 entries; only the ones we use are meaningful, the rest are
   * black). Indices map 1:1 to the RGB565 colours the band can show. */
  #define FREQ_SPR_Y       TFT_SY(22)                          /* top = header sep   */
  #define FREQ_SPR_H       (TFT_SY(58) - TFT_SY(22))           /* band height (px)   */

/* Right-edge anchor for the frequency reading (MR_DATUM), both panels.
 *
 * The small panel used to centre the string instead. For the nominal reading
 * the two agree exactly — font 1 at size 3 is fixed-width 18 px, so
 * "10000000.0000 Hz" is 16 x 18 = 288 px and centring leaves 16 px margins,
 * which is where an anchor 16 px in from the right edge puts it too. They part
 * company only while the string is SHORTER, during acquisition: centred, the
 * decimal point walks sideways as digits appear; anchored, it stays put and
 * only the leading digits move. That is the reason the big panel anchors, and
 * it applies here identically. */
#if !defined(GPSDO_TFT_ILI9488)
  #define FREQ_ANCHOR_X    (TFT_W - 16)
#endif
#if defined(GPSDO_TFT_ILI9488)
  /* Right-edge anchor for the frequency reading (MR_DATUM) — 480×320 only.
   * The value places the nominal reading dead centre: "10000000.0000 Hz" is
   * 16 chars, FreeMonoBold24 is fixed-width at 28 px, so 448 px wide, and
   * (480 + 448) / 2 = 464 — i.e. 16 px in from the panel edge, mirroring the
   * 16 px of air the nominal string leaves on the left. Verified on-panel;
   * the small panel uses the padded-field approach instead (see the format
   * block in the display task). */
  #define FREQ_ANCHOR_X    464
#endif
  /* palette indices */
  #define PAL_BG       0    /* black   (band background)                  */
  #define PAL_WHITE    1    /* freq normal colour                         */
  #define PAL_LOCK     2    /* green   (LOCK)                             */
  #define PAL_HOLD     3    /* orange  (holdover / busy)                  */
  #define PAL_ALERT    4    /* red     (no signal / alert)                */
  /* Header sprite has its OWN palette (navy background, not black) — these
   * indices are not interchangeable with the PAL_* above. */
  #define HPAL_BG      0    /* navy    (header band background)           */
  #define HPAL_WHITE   1    /* white   (name, version, clock)             */
  #define HPAL_NOTICE  2    /* yellow  (spare; see TFT_COL_NOTICE)        */
  static TFT_eSprite s_freq_sprite(&s_tft);
  static bool        s_freq_sprite_ok = false;   /* false → direct-draw fallback */

  /* ── Header + data sprites (anti-flicker) ────────────────────────────────
   * The header band (navy + white text) and the data area (grid rows + sensor
   * rows, white on black) also flickered: setTextPadding erased the whole
   * field width on the live panel before each redraw. The header LMT clock
   * is redrawn unconditionally every wake, and UTC/Uptime/Algo change every
   * second — so the flicker was constant.
   *
   * Two more sprites mirror these regions in RAM:
   *   s_hdr_sprite  4-bit  (navy bg needs a 2nd palette colour)
   *   s_data_sprite 1-bit  (all data values are white-on-black → 1 bit is
   *                         enough; halves the RAM cost vs 4-bit)
   * 1-bit sprites treat colour 0 as transparent on pushSprite, so the data
   * sprite only rewrites the glyph pixels, leaving separators untouched.
   *
   * Memory (480×320):
   *   header   480×29 × 0.5 B  =  6.8 KB
   *   data     480×192 / 8     = 11.2 KB   (1-bit)
   *   freq     480×48 × 0.5 B  = 11.2 KB   (already counted)
   *   total all sprites        ≈ 29.3 KB
   * Remaining for heap/bss: ~87 KB — comfortable. */
  #define DATA_SPR_Y   (TFT_SY(64) + TFT_YOFF)     /* top = first grid row */
  #define DATA_SPR_H   (TFT_SY(210) - DATA_SPR_Y)  /* to status separator  */
  static TFT_eSprite s_hdr_sprite(&s_tft);    /* header band */
  static TFT_eSprite s_data_sprite(&s_tft);   /* grid + sensor rows */
  static bool        s_hdr_sprite_ok  = false;
  static bool        s_data_sprite_ok = false;

  /* Grid geometry — authored for 320x240, scaled so the same layout fills a
   * 480x320 ILI9488. X/width via TFT_S (3/2), Y/height via TFT_SY (4/3),
   * since the panel aspect differs. Identity on the small panels.
   *
   * TFT_YOFF shifts every TEXT baseline 3 px DOWN, leaving the separator
   * frame where it is. GFXFF glyphs have no descenders in the all-caps/numeric
   * strings used here, so they sit optically high inside their band — a 3 px
   * nudge rebalances them visually. Separators/side rails are drawn at their
   * authored Y (they are the fixed frame, not content).
   *
   * The Y coordinates below are the TEXT BASELINE for each grid row (GFXFF
   * draws from the baseline; with TL_DATUM drawString offsets to the baseline
   * for us, so these are the top-of-cell reference points passed to
   * drawString). Rows are spaced by TFT_ROW_H, sized for GF_DATA:
   *   320×240  FreeSans 9pt   → ~15 px glyph, row 18 px
   *   480×320  FreeSans 12pt  → ~17 px glyph, row 24 px (TFT_SY(18)=24) */
  /* Baseline nudge for the GFX fonts on the big panel — they sit optically
   * high in their rows without it. The 320×240 build uses the classic fonts
   * the layout was authored against, which need no nudge. */
#if defined(GPSDO_TFT_ILI9488)
  #define TFT_YOFF        3             /* text baseline nudge down (px, authored) */
#else
  #define TFT_YOFF        0
#endif
  /* The LMT field's padding erase. TFT_eSPI fills a rectangle THIS WIDE ending
   * at the right-anchored text, so the header band from
   * (TFT_W - TFT_S(6) - HDR_LMT_PAD) rightwards belongs to the clock and
   * anything drawn there is wiped. Named once because the CPU field has to
   * stay clear of it, and two copies of the same constant in two files' worth
   * of geometry is how a one-pixel margin becomes a bug report. */
  #define HDR_LMT_PAD     TFT_S(130)
  #define TFT_ROW_H       TFT_SY(20)     /* GF_DATA row pitch — wider spacing (authored 320x240) */
  #define TFT_GRID_Y      (TFT_SY(64) + TFT_YOFF)   /* first grid row top   */
  #define TFT_COL_L       TFT_S(8)       /* left column x         */
  #define TFT_COL_R       TFT_S(168)     /* right column label x  */
  #define TFT_SENS_Y      (TFT_SY(172) + TFT_YOFF)  /* sensor row 1 top      */
  #define TFT_STATUS_Y    (TFT_SY(212) + TFT_YOFF)  /* status bar top (half-height bar) */
  /* right-edge anchor for right-column values (pinned to screen edge) */
  #define TFT_COL_RVAL    (TFT_W - TFT_S(8))
  /* left-column value anchor: right edge of the left half */
  #define TFT_COL_LVAL    (TFT_S(158))

  /* Previous-value cache for selective redraw. One entry per drawn field, and
   * fields have been split into label+value repeatedly (enclosure humidity, qErr,
   * dph, the OCXO current) so this has grown past the 16 it started at. Slot 22
   * is the 320×240 panel's "d:" label. Highest slot used must stay below the
   * bound: an out-of-range slot writes past the array with no diagnostic. */
  static char tft_prev[23][28];

  /* Dirty flag: set when any tft_val/tft_val_r writes to the data sprite.
   * The update loop pushes the sprite once at the end of the cycle, so all
   * cell changes in one frame go out in a single transfer. */
  static bool s_data_dirty = false;

  /* Draw a value string only when it changed.
   * slot: cache index, x/y: position, pad: text padding px, col: colour.
   * x/y/pad are passed already-scaled by callers (via TFT_S/grid constants);
   * text is drawn in the GF_DATA free font. Left-datum (TL): x is the left
   * edge of the field, padding fills rightward to erase the previous glyphs.
   *
   * Sprite path: draws to s_data_sprite (Y translated to sprite-local) and
   * sets s_data_dirty. Fallback: direct draw to the panel (flickers, but
   * works if heap was too low to create the sprite). */
  static void tft_val(uint8_t slot, int32_t x, int32_t y,
                      uint16_t pad, uint16_t col, const char *s)
  {
      if (strncmp(tft_prev[slot], s, sizeof(tft_prev[0]) - 1) == 0)
          return;
      strncpy(tft_prev[slot], s, sizeof(tft_prev[0]) - 1);
      tft_prev[slot][sizeof(tft_prev[0]) - 1] = '\0';
      if (s_data_sprite_ok) {
          TFT_FONT_DATA(s_data_sprite);
          s_data_sprite.setTextColor(TFT_WHITE, TFT_BLACK);
          s_data_sprite.setTextPadding(pad);
          s_data_sprite.setTextDatum(TL_DATUM);
          s_data_sprite.drawString(s, x, y - DATA_SPR_Y);
          s_data_dirty = true;
      } else {
          TFT_FONT_DATA(s_tft);
          s_tft.setTextColor(col, TFT_COL_BG);
          s_tft.setTextPadding(pad);
          s_tft.setTextDatum(TL_DATUM);
          s_tft.drawString(s, x, y);
      }
  }

  /* Right-anchored value: the string's RIGHT edge sits at x_right (TR_DATUM),
   * so a field whose width changes (e.g. Vdd 1 vs 2 decimals, or a qErr of
   * varying width to its left) stays pinned to the screen edge instead of
   * floating. Padding fills the field width leftward from the anchor. */
  /* Width of a string in the font tft_val() draws with. Used to place the
   * columns' right-hand alignment lines: every value in those rows is
   * fixed-width (dtostrf with explicit widths), so each row's string has a
   * constant width and therefore a constant right edge — but that edge follows
   * from the font's glyph metrics, which are not worth guessing at. This asks
   * the library instead. */
  static int16_t tft_text_w(const char *s)
  {
      if (s_data_sprite_ok) {
          TFT_FONT_DATA(s_data_sprite);
          return (int16_t)s_data_sprite.textWidth(s);
      }
      TFT_FONT_DATA(s_tft);
      return (int16_t)s_tft.textWidth(s);
  }

  static void tft_val_r(uint8_t slot, int32_t x_right, int32_t y,
                        uint16_t pad, uint16_t col, const char *s)
  {
      if (strncmp(tft_prev[slot], s, sizeof(tft_prev[0]) - 1) == 0)
          return;
      strncpy(tft_prev[slot], s, sizeof(tft_prev[0]) - 1);
      tft_prev[slot][sizeof(tft_prev[0]) - 1] = '\0';
      if (s_data_sprite_ok) {
          TFT_FONT_DATA(s_data_sprite);
          s_data_sprite.setTextColor(TFT_WHITE, TFT_BLACK);
          s_data_sprite.setTextPadding(pad);
          s_data_sprite.setTextDatum(TR_DATUM);
          s_data_sprite.drawString(s, x_right, y - DATA_SPR_Y);
          s_data_dirty = true;
      } else {
          TFT_FONT_DATA(s_tft);
          s_tft.setTextColor(col, TFT_COL_BG);
          s_tft.setTextPadding(pad);
          s_tft.setTextDatum(TR_DATUM);
          s_tft.drawString(s, x_right, y);
      }
  }

  /* One-time hardware init only (no layout — splash draws first) */
  static void tft_init(void)
  {
      /* Diagnostic marker — if this is the last serial message, the hang
       * is inside TFT_eSPI init(): check User_Setup.h pin config first. */
      OUT_SERIAL.println("TFT: init start (SPI1 PA5/PA7, CS=PB13 DC=PB12 RST=PB15)");
      vTaskDelay(pdMS_TO_TICKS(50));   /* let serial flush + bus settle */

      s_tft.init();
      s_tft.setRotation(1);              /* landscape (USB right) */
      s_tft.fillScreen(TFT_COL_BG);
      s_tft_ok = true;

      /* Create the freq-band 4-bit sprite (double buffer). If heap is too low
       * createSprite returns nullptr and we silently fall back to the old
       * direct-draw path (s_freq_sprite_ok stays false). The palette mirrors
       * the RGB565 band colours so the sprite shows the same hues as direct. */
      s_freq_sprite.setColorDepth(4);
      if (s_freq_sprite.createSprite(TFT_W, FREQ_SPR_H) != nullptr) {
          /* 16-entry palette mirroring the RGB565 band colours. Index order
           * matches the PAL_* macros. Unused slots stay 0 (= black = bg). */
          static const uint16_t freq_pal[16] = {
              TFT_COL_BG,    /* 0 PAL_BG    black   */
              TFT_COL_FREQ,  /* 1 PAL_WHITE white   */
              TFT_COL_LOCK,  /* 2 PAL_LOCK  green   */
              TFT_COL_HOLD,  /* 3 PAL_HOLD  orange  */
              TFT_COL_ALERT, /* 4 PAL_ALERT red     */
              0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
          };
          s_freq_sprite.createPalette(freq_pal);   /* FLASH const overload */
          s_freq_sprite_ok = true;
      }
      if (s_freq_sprite_ok)
          OUT_SERIAL.println("TFT: freq-band sprite (4-bit) created");
      else
          OUT_SERIAL.println("TFT: freq-band sprite FAILED — direct-draw fallback");

      /* Header-band 4-bit sprite: navy background (PAL_HEADER_BG) + white
       * text. Two palette entries are enough; the rest are black. */
      s_hdr_sprite.setColorDepth(4);
      if (s_hdr_sprite.createSprite(TFT_W, TFT_SY(22)) != nullptr) {
          static const uint16_t hdr_pal[16] = {
              TFT_COL_HEADER,  /* 0  navy (band background) */
              TFT_WHITE,       /* 1  white (header text)    */
              TFT_COL_NOTICE,  /* 2  yellow (spare)         */
              0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0
          };
          s_hdr_sprite.createPalette(hdr_pal);
          s_hdr_sprite_ok = true;
      }
      if (s_hdr_sprite_ok)
          OUT_SERIAL.println("TFT: header sprite (4-bit) created");
      else
          OUT_SERIAL.println("TFT: header sprite FAILED — direct-draw fallback");

      /* Data-area 1-bit sprite: white-on-black only (all data values share
       * one colour). 1-bit pushSprite paints bit=1 as bitmap_fg and bit=0 as
       * bitmap_bg; set fg=white, bg=black so cleared pixels paint black-on-
       * black (invisible over the data area). Frame segments crossing the
       * sprite region are redrawn after each push. */
      s_tft.setBitmapColor(TFT_WHITE, TFT_COL_BG);
      s_data_sprite.setColorDepth(1);
      if (s_data_sprite.createSprite(TFT_W, DATA_SPR_H) != nullptr) {
          s_data_sprite_ok = true;
      }
      if (s_data_sprite_ok)
          OUT_SERIAL.println("TFT: data sprite (1-bit) created");
      else
          OUT_SERIAL.println("TFT: data sprite FAILED — direct-draw fallback");
  }

  /* Draw the static operating-screen layout (header + separators).
   * Called once after the splash, before the live update loop starts. */
  static void tft_draw_layout(void)
  {
      s_tft.fillScreen(TFT_COL_BG);
      memset(tft_prev, 0, sizeof(tft_prev));

      /* Header band — filled navy, product name/version left, LMT right. The
       * band height (0..22 authored) is sized for GF_HEAD (FreeSans 9/12pt). */
      s_tft.fillRect(0, 0, TFT_W, TFT_SY(22), TFT_COL_HEADER);
      TFT_FONT_HEAD(s_tft);
      s_tft.setTextColor(TFT_WHITE, TFT_COL_HEADER);
      s_tft.setTextPadding(0);
      s_tft.setTextDatum(TL_DATUM);
      {
          char hdr[24];
          snprintf(hdr, sizeof(hdr), "%s %s", PROGRAM_NAME, PROGRAM_VERSION);
          s_tft.drawString(hdr, TFT_S(6), TFT_SY(3) + TFT_YOFF);
      }

      /* Frame separators. Authored (320×240) band boundaries, TFT_SY-scaled to
       * 480×320. Verified so GF_DATA rows never cross a separator on either
       * panel:
       *   header  0    .. 22
       *   freq    22   .. 58      (big FreeMonoBold, centred)
       *   grid    58   .. 168     (5 data rows, GF_DATA, wider pitch)
       *   sensors 168  .. 210     (2 sensor rows)
       *   status  212  .. bottom  (GF_STATUS bar, half height) */
      s_tft.drawFastHLine(0, TFT_SY(22),  TFT_W, TFT_COL_FRAME);   /* under header */
      s_tft.drawFastHLine(0, TFT_SY(58),  TFT_W, TFT_COL_FRAME);   /* under freq   */
      s_tft.drawFastHLine(0, TFT_SY(168), TFT_W, TFT_COL_FRAME);   /* under grid   */
      s_tft.drawFastHLine(0, TFT_SY(210), TFT_W, TFT_COL_FRAME);   /* over status  */
      /* Side rails close the data frame from the header edge to the status
       * separator, so the top corners wrap around the frequency. 1px white. */
      s_tft.drawFastVLine(0,         TFT_SY(22), TFT_SY(210) - TFT_SY(22), TFT_COL_FRAME);
      s_tft.drawFastVLine(TFT_W - 1, TFT_SY(22), TFT_SY(210) - TFT_SY(22), TFT_COL_FRAME);
      /* Vertical divider between the two data columns (grid + sensors), from
       * the freq separator down to the status separator. Only on the 480×320
       * panel: at 320×240 the classic-font columns run right up to the middle
       * and the divider cut through the text, so the small panel goes without.
       * On the big panel it's also drawn on the data sprite before each push. */
#if defined(GPSDO_TFT_ILI9488)
      s_tft.drawFastVLine(TFT_W/2, TFT_SY(58), TFT_SY(210) - TFT_SY(58), TFT_COL_FRAME);
#endif
  }

  /* Animated boot splash: credits first, then two phase-shifted sine waves
   * (blue above, amber below) whose phase slowly converges until they
   * coincide and merge into a single thick green 10 MHz wave — a visual
   * metaphor for GPS and OCXO pulling into phase lock. A hardware
   * checklist follows. Purely cosmetic; runs once before the layout. */
  /* Blend an RGB565 colour toward the background by factor a (0=background,
   * 1=full colour) — used for the splash wave fade-in. Channels are unpacked,
   * scaled and repacked. */
  static uint16_t tft_fade565(uint16_t c, float a)
  {
      if (a <= 0.0f) return TFT_COL_BG;
      if (a >= 1.0f) return c;
      uint16_t bg = TFT_COL_BG;
      int r  = (c  >> 11) & 0x1F, g  = (c  >> 5) & 0x3F, b  = c  & 0x1F;
      int rb = (bg >> 11) & 0x1F, gb = (bg >> 5) & 0x3F, bb = bg & 0x1F;
      r = rb + (int)((r - rb) * a);
      g = gb + (int)((g - gb) * a);
      b = bb + (int)((b - bb) * a);
      return (uint16_t)((r << 11) | (g << 5) | b);
  }

  static void tft_splash(bool oled_ok,
                         bool aht_ok, bool bmp_ok, bool bme_ok,
                         bool ina_ok, bool ocxo_temp_ok)
  {
      s_tft.fillScreen(TFT_COL_BG);

      /* --- title/credits drawn FIRST; they persist through the animation.
       * Title sits at the frequency field's height so the splash and the live
       * screen share a visual anchor. --- */
      s_tft.setTextDatum(MC_DATUM);
      s_tft.setTextPadding(0);
      /* Subtitle only — the big green "GPSDO" title was dropped in v0.93; the
       * splash leads with "GPS Disciplined OCXO" raised to the top.
       *
       * Font 4, not GFXFF. The splash was the last GFX holdout, which meant a
       * user upgrading from v0.92 still had to add LOAD_GFXFF to User_Setup.h
       * or watch this line collapse to a lone "p" — an obscure failure for a
       * cosmetic gain. Font 4 carries the full alphabet, so the splash now
       * needs nothing beyond the fonts the operating screen already loads.
       * (Fonts 6/8 are the ones that hold only 0-9 . : - a p m; 1/2/4 are
       * complete.) */
      TFT_FONT_STATUS(s_tft);                   /* font 4 / GF_STATUS */
      s_tft.setTextColor(0x9CD3, TFT_COL_BG);   /* soft blue-grey */
      s_tft.drawString("GPS Disciplined OCXO", TFT_W/2, TFT_SY(28));
      /* Credits as fine print: classic font 1 (6×8) on both panels. The long
       * "inspired by…" line is ~270 px in font 1 — it fits 320 px, and on the
       * 480 panel it simply reads as fine print, which is what it is. */
      s_tft.setTextFont(1);
      s_tft.setTextSize(1);
      s_tft.setTextColor(0x8410, TFT_COL_BG);
      s_tft.drawString("jmnlabs + Claude, GLM-5.3, Qwen3.8 AI", TFT_W/2, TFT_SY(206));
      s_tft.drawString("inspired by STM32-GPSDO v0.06c by Andre Balsa",
                       TFT_W/2, TFT_SY(218));

      /* The animated boot sequence below — two oscillators fading in out of
       * phase, drifting into agreement, and merging into one green wave with a
       * halo of victory — is a small labour of love. Some souls, however, are
       * immune to art and just want to see "10 MHz" already. `SPL 0` is for
       * them: title and credits, a dignified two-second pause, done. Their
       * loss. (SPL 1 restores civilisation; saved by ES.) */
      if (!g_splash_enable) {
          vTaskDelay(pdMS_TO_TICKS(2000));
          return;
      }

      /* --- two phase-shifted waves converging to synchronism ---
       * Animation requires redrawing each frame, so each wave is erased
       * (drawn in background colour) before the next frame is drawn. The
       * wave band is raised (now that the header bar is gone) to sit below
       * the title, clear of the credits. All geometry scales with TFT_S().
       * The waves also FADE IN: their colour is blended from the background
       * toward full colour over the first ~3 s, a soft tonal reveal. */
      const int   yc      = TFT_SY(108); /* wave centre line              */
      const float SPL_AMP  = TFT_S(15); /* amplitude px                   */
      const float SPL_WCYC = 5.0f;      /* cycles across the screen       */
      const float SPL_PH0  = 2.5f;      /* initial phase offset [rad]     */
      const int   SPL_GAP  = TFT_S(12); /* upper wave initial offset up   */
      const int   SPL_GAPB = TFT_S(12) + TFT_S(30); /* lower wave offset down (extra 30px) */
      /* Convergence meets at the proportional midpoint of the two starts:
       * upper starts at yc-SPL_GAP, lower at yc+SPL_GAPB, so they merge at
       * yc + (SPL_GAPB - SPL_GAP)/2 rather than at yc. */
      const int   SPL_MEET = (SPL_GAPB - SPL_GAP) / 2;
      const int   STEP     = TFT_S(4);  /* x sampling step                */

      #define WAVE_Y(xx,yoff,ph) \
          (yc + (yoff) + (int)(SPL_AMP * sinf((float)(xx)/(float)TFT_W*6.2831853f*SPL_WCYC + (ph))))

      /* --- FADE-IN phase: the two waves hold at their initial (out-of-phase)
       * positions and brighten from the background to full colour over ~1.5 s.
       * This is a dedicated, motionless stage so the tonal reveal is actually
       * visible — during the moving convergence the eye tracks motion and a
       * slow brightness ramp is lost. No band erase between steps here: we
       * only ever draw brighter over the same pixels, so it truly "fades up".*/
      {
          const int FADE_STEPS = 24;                 /* ×45ms ≈ 1.1 s */
          int g0u = SPL_GAP, g0b = SPL_GAPB;
          for (int fs = 1; fs <= FADE_STEPS; fs++) {
              float a = (float)fs / (float)FADE_STEPS;   /* 0..1 brightness */
              uint16_t colL = tft_fade565(TFT_COL_SINEL, a);
              uint16_t colR = tft_fade565(TFT_COL_SINER, a);
              int ptx = 0, pty = WAVE_Y(0, -g0u, SPL_PH0);
              int pbx = 0, pby = WAVE_Y(0, +g0b, 0.0f);
              for (int x = STEP; x <= TFT_W; x += STEP) {
                  int ty = WAVE_Y(x, -g0u, SPL_PH0);
                  int by = WAVE_Y(x, +g0b, 0.0f);
                  for (int th = 0; th <= 1; th++) {   /* 2px */
                      s_tft.drawLine(ptx, pty+th, x, ty+th, colL);
                      s_tft.drawLine(pbx, pby+th, x, by+th, colR);
                  }
                  ptx = x; pty = ty; pbx = x; pby = by;
              }
              vTaskDelay(pdMS_TO_TICKS(45));
          }
      }

      const int FRAMES = 64;       /* convergence frames             */
      for (int fr = 0; fr <= FRAMES; fr++) {
          float k    = (float)fr / (float)FRAMES;     /* 0..1 */
          float ease = k * k * (3.0f - 2.0f * k);     /* smoothstep */
          float ph   = SPL_PH0 * (1.0f - ease);           /* phase → 0 */
          /* each wave interpolates from its own start toward the shared meet
           * point SPL_MEET: upper from -SPL_GAP, lower from +SPL_GAPB */
          int gu = (int)(-SPL_GAP  + (SPL_MEET - (-SPL_GAP)) * ease);
          int gb = (int)( SPL_GAPB + (SPL_MEET -  SPL_GAPB ) * ease);

          int ptx = 0, pty = WAVE_Y(0, gu, ph);
          int pbx = 0, pby = WAVE_Y(0, gb, 0.0f);

          /* erase previous frame band (covers the full initial spread) */
          s_tft.fillRect(0, yc - (int)SPL_AMP - SPL_GAP - 4, TFT_W,
                         (int)SPL_AMP*2 + SPL_GAP + SPL_GAPB + 8, TFT_COL_BG);

          /* full brightness — the fade-in already happened above */
          uint16_t colL = TFT_COL_SINEL;
          uint16_t colR = TFT_COL_SINER;

          for (int x = STEP; x <= TFT_W; x += STEP) {
              int ty = WAVE_Y(x, gu, ph);
              int by = WAVE_Y(x, gb, 0.0f);
              /* 2px thickness */
              for (int th = 0; th <= 1; th++) {
                  s_tft.drawLine(ptx, pty+th, x, ty+th, colL);
                  s_tft.drawLine(pbx, pby+th, x, by+th, colR);
              }
              ptx = x; pty = ty; pbx = x; pby = by;
          }
          vTaskDelay(pdMS_TO_TICKS(45));    /* ~2.9 s convergence */
      }

      /* --- merge: erase band, draw one 4px green wave --- */
      s_tft.fillRect(0, yc - (int)SPL_AMP - SPL_GAP - 4, TFT_W,
                     (int)SPL_AMP*2 + SPL_GAP + SPL_GAPB + 8, TFT_COL_BG);
      {
          int px0 = 0, py0 = WAVE_Y(0, SPL_MEET, 0.0f);
          for (int x = STEP; x <= TFT_W; x += STEP) {
              int y = WAVE_Y(x, SPL_MEET, 0.0f);
              for (int t = -1; t <= 2; t++)   /* 4px core */
                  s_tft.drawLine(px0, py0+t, x, y+t, TFT_COL_LOCK);
              px0 = x; py0 = y;
          }
      }

      /* --- HALO: a green glow that first SWELLS out of the locked wave, then
       * dissipates — a clear "settling into lock" flourish. Brightness is a
       * triangular envelope over the whole pulse (rise then fall) multiplied
       * by a radial falloff (dimmer further from the 4px core). 12px reach,
       * many steps and a long duration so the bloom is unmistakable. The
       * core is redrawn each step so it stays crisp on top of the glow. */
      {
          const int   HALO_STEPS = 60;                 /* ×55ms ≈ 3.3 s */
          const int   HALO_MAX   = TFT_S(12);          /* glow reach px */
          for (int hs = 0; hs < HALO_STEPS; hs++) {
              float u = (float)hs / (float)(HALO_STEPS - 1);   /* 0..1 */
              /* triangular envelope: 0 → 1 at the middle → 0 */
              float env = (u < 0.5f) ? (u * 2.0f) : (2.0f - u * 2.0f);
              env = env * env * (3.0f - 2.0f * env);           /* smoothstep */

              s_tft.fillRect(0, yc + SPL_MEET - (int)SPL_AMP - HALO_MAX - 1, TFT_W,
                             2*((int)SPL_AMP + HALO_MAX + 1), TFT_COL_BG);
              int px0 = 0, py0 = WAVE_Y(0, SPL_MEET, 0.0f);
              for (int x = STEP; x <= TFT_W; x += STEP) {
                  int y = WAVE_Y(x, SPL_MEET, 0.0f);
                  /* glow rings, dim → outer */
                  for (int off = HALO_MAX; off >= 3; off--) {
                      float radial = 1.0f - (float)(off - 2) / (float)(HALO_MAX - 1);
                      float a = env * radial * 0.85f;
                      if (a < 0.02f) continue;
                      uint16_t gc = tft_fade565(TFT_COL_LOCK, a);
                      s_tft.drawLine(px0, py0-off, x, y-off, gc);
                      s_tft.drawLine(px0, py0+off, x, y+off, gc);
                  }
                  for (int t = -1; t <= 2; t++)   /* crisp 4px core on top */
                      s_tft.drawLine(px0, py0+t, x, y+t, TFT_COL_LOCK);
                  px0 = x; py0 = y;
              }
              vTaskDelay(pdMS_TO_TICKS(55));
          }
      }
      #undef WAVE_Y

      /* hold the synchronised wave so the eye can rest */
      vTaskDelay(pdMS_TO_TICKS(1800));

      /* clear the wave band to make room for the checklist */
      s_tft.fillRect(0, yc - (int)SPL_AMP - SPL_GAP - 4, TFT_W,
                     (int)SPL_AMP*2 + SPL_GAP + SPL_GAPB + 8, TFT_COL_BG);

      /* --- hardware checklist (rows light up sequentially) ---
       * `show` reflects whether the device is compiled into this build, so an
       * unsupported device is omitted entirely. `ok` reflects presence recorded
       * by the boot-time hardware inventory. Devices whose physical presence
       * cannot be verified are handled separately.
       */
      struct { const char *label; bool ok; bool show; } rows[] = {
          { "OCXO  discipline loop", true,   true   },
#ifdef GPSDO_GPS_TIMING
          { "GPS   LEA timing (SVIN)", true,  true  },
#else
          { "GPS   NEO receiver",     true,  true   },
#endif
          /* TFT is write-only, but the splash is being drawn on it right
           * now, so successful rendering itself confirms operation. The label
           * shows the driver and resolution of the selected build. */
#if defined(GPSDO_TFT_ILI9488)
          { "TFT   ILI9488 480x320",  true,   true   },
#elif defined(GPSDO_TFT_ILI9341)
          { "TFT   ILI9341 320x240",  true,   true   },
#elif defined(GPSDO_TFT_ST7789)
          { "TFT   ST7789  320x240",  true,   true   },
#endif
          { "OLED  128x64",          oled_ok,
#ifdef GPSDO_OLED
                                              true
#else
                                              false
#endif
          },
          { "Sensors EN/OCXO",       (aht_ok||bmp_ok||bme_ok||ina_ok||ocxo_temp_ok),
#if defined(GPSDO_AHT10) || defined(GPSDO_BMP280_I2C) || defined(GPSDO_BME280_I2C) || defined(GPSDO_INA219) || defined(GPSDO_OCXO_TEMP)
                                              true
#else
                                              false
#endif
          },
          /* LTIC is read-only (we sample its ADC, can't probe physical
           * presence), so show [x] when support is compiled in. */
#ifdef GPSDO_LTIC
          { "LTIC  phase (PA1)",      true,   true   },
#endif
      };

      s_tft.setTextDatum(TL_DATUM);
      /* brief pause so the eye moves from the wave to the checklist before
       * the first item appears (otherwise the first rows are missed) */
      vTaskDelay(pdMS_TO_TICKS(600));

      /* Scrolling window (DAPU-style): rows reveal sequentially inside a
       * FIXED-HEIGHT window that ends above the credits, so the credits never
       * move and the list can be any length. Once the window is full, the
       * content scrolls up one line — the oldest row drops off the top and the
       * new row appears at the bottom, like a terminal. */
      const int LIST_TOP = TFT_SY(80);
      const int ROW_H    = TFT_SY(18);            /* GF_DATA row pitch (taller than the old font2) */
      const int WIN_ROWS = 6;                     /* visible rows; window ends ~192, credits at 214 */
      const int WIN_H    = WIN_ROWS * ROW_H;

      TFT_FONT_DATA(s_tft);                 /* checklist uses the data font */
      s_tft.setTextDatum(TL_DATUM);
      s_tft.setTextPadding(0);

      /* collect the rows that are actually shown */
      int shown_idx[16]; int n_shown = 0;
      for (unsigned i = 0; i < sizeof(rows)/sizeof(rows[0]) && n_shown < 16; i++)
          if (rows[i].show) shown_idx[n_shown++] = (int)i;

      int first_visible = 0;                       /* index into shown_idx of top window row */
      for (int r = 0; r < n_shown; r++) {
          /* if this row would fall below the window, scroll up by one */
          if (r - first_visible >= WIN_ROWS) {
              first_visible = r - WIN_ROWS + 1;
              s_tft.fillRect(0, LIST_TOP, TFT_W, WIN_H, TFT_COL_BG);   /* clear window */
              /* redraw the rows now inside the window */
              for (int k = first_visible; k <= r; k++) {
                  int idx = shown_idx[k];
                  int yy  = LIST_TOP + (k - first_visible) * ROW_H;
                  uint16_t col = rows[idx].ok ? TFT_COL_LOCK : TFT_COL_HOLD;
                  s_tft.setTextColor(col, TFT_COL_BG);
                  s_tft.drawString(rows[idx].ok ? "[x]" : "[ ]", TFT_S(36), yy);
                  s_tft.setTextColor(TFT_COL_VALUE, TFT_COL_BG);
                  s_tft.drawString(rows[idx].label, TFT_S(72), yy);
              }
          } else {
              /* still filling the window: just draw the new row at its slot */
              int idx = shown_idx[r];
              int yy  = LIST_TOP + (r - first_visible) * ROW_H;
              uint16_t col = rows[idx].ok ? TFT_COL_LOCK : TFT_COL_HOLD;
              s_tft.setTextColor(col, TFT_COL_BG);
              s_tft.drawString(rows[idx].ok ? "[x]" : "[ ]", TFT_S(36), yy);
              s_tft.setTextColor(TFT_COL_VALUE, TFT_COL_BG);
              s_tft.drawString(rows[idx].label, TFT_S(72), yy);
          }
          vTaskDelay(pdMS_TO_TICKS(650));   /* sequential reveal / scroll cadence */
      }

      vTaskDelay(pdMS_TO_TICKS(1800));       /* final hold before operating screen */
  }

  /* Where the CPU reading goes in the header, and whether it fits at all.
   *
   * IT BELONGS ON THE CENTRE LINE OF THE BAR. That is where the eye looks for
   * it with a name on the left and a clock on the right, and two earlier
   * versions of this got it wrong in opposite directions.
   *
   * The first drew it at TFT_W/2 with no arithmetic and lost the '%' on the 480
   * panel: the LMT field is right-anchored with a padding of HDR_LMT_PAD, and
   * TFT_eSPI's padding erase is a rectangle of that width ending at the anchor,
   * 276..471 there. "CPU 66%" in FreeSans9pt is about 79 px, so centred at 240
   * its right edge lands near 279 — three pixels inside that band — and the
   * clock, drawn afterwards, wiped the last glyph.
   *
   * The second measured the gap and centred in it. Nothing clipped, and the
   * whole string sat visibly left of centre, because HDR_LMT_PAD reserves far
   * more room than the clock's glyphs actually use.
   *
   * THE PADDING IS NOT THE OBSTACLE. THE CLOCK'S TEXT IS. Both draw paths put
   * CPU down last, so nothing can erase it afterwards; the only thing it must
   * not touch is the clock's glyphs, and their left edge is the anchor less the
   * measured width of the string being shown. Between the name and that edge
   * there is room for the centre line on both panels, so that is where it goes,
   * with the gap centre kept only as the fallback for a header that really is
   * too crowded — a long clock format, a wider face, a narrower panel.
   *
   * The erase band is sized to the FIELD, not to the gap: "CPU 100%" is the
   * widest this ever gets, and a shorter reading centred on the same x sits
   * wholly inside it. Sizing it to the gap, as the second version did, is what
   * forced the text off-centre to keep the erase away from its neighbours.
   *
   * Every width is asked of the font rather than assumed — the two panels do
   * not even use the same face (classic font 2 against GFXFF). If the slot
   * cannot hold the string, draw nothing: a clipped number is worse than none.
   *
   * TFT_eSprite derives from TFT_eSPI, so one helper serves the sprite path and
   * the direct-draw fallback, and both measure with the font they have set. */
  static bool hdr_cpu_slot(TFT_eSPI &o, const char *cs, const char *clk,
                           int *cx, int *pad)
  {
      char hdr[24];
      snprintf(hdr, sizeof(hdr), "%s %s", PROGRAM_NAME, PROGRAM_VERSION);
      int left  = TFT_S(6) + o.textWidth(hdr);      /* right edge of the name   */
      int right = TFT_W - TFT_S(6) - o.textWidth(clk);  /* left edge of the CLOCK'S GLYPHS */
      /* The widest reading this field can ever show, so the erase covers the
       * previous value whatever it was and never has to grow to the gap. */
      int w = o.textWidth("CPU 100%");
      { int wn = o.textWidth(cs); if (wn > w) w = wn; }
      int p  = w + TFT_S(6);
      int c  = TFT_W / 2;
      if (c - p / 2 < left + TFT_S(4) || c + p / 2 > right - TFT_S(4)) {
          /* The centre line will not hold it on this panel with this clock.
           * Fall back to the middle of what is actually free. */
          if (right - left < p + TFT_S(8)) return false;
          c = (left + right) / 2;
      }
      *cx  = c;
      *pad = p;
      return true;
  }

  /* Per-second update — called from vDisplayTask main loop */
  /* IS THE LOOP ACTUALLY LOCKED?
   *
   * One verdict, two consumers: the colour of the frequency digits and the
   * status bar below them. It used to live inline in the digits and the bar
   * did not consult it at all, which is how a board thirty seconds into
   * acquisition came to display "DISCIPLINED FIX OK" on lock green. Extracted
   * so the two cannot disagree — green here means green there, by
   * construction rather than by both being written the same way twice.
   *
   * Green must mean a TRUSTWORTHY, CURRENT lock — not the echo of a long
   * averaging window (a 1000 s average keeps showing ~10 MHz for minutes after
   * discipline is lost, e.g. when LTIC drops to ACQ). */
  static bool tft_loop_locked(const FreqSnap_t *f, const CtrlData_t *c)
  {
      bool locked = false;
      if (c->active_algo == 11 || c->active_algo == 12 ||
          c->active_algo == 13) {
          /* All three surviving LTIC-based loops publish an authoritative live state and use the
           * same trend vocabulary, so green comes ONLY from the trend — no
           * long-average fallback.
           *
           * ALGORITHM 12 WAS MISSING FROM THIS LIST and fell through to the
           * frequency-average branch below, which is exactly what the comment
           * above says green must not be. Measured over the 20.08 16:04 run,
           * 2.99 h: the loop and the colour disagreed for 15.0% of the
           * samples, and every one of those was the loop LOCKED with the
           * digits WHITE. Two causes, both structural rather than marginal:
           *
           *   For the first 17 minutes neither the 10 000 s nor the 1000 s
           *   average exists, so `locked` below is false by construction. The
           *   loop reached LOCK at 219 s and the digits stayed white until
           *   1041 s — thirteen and a half minutes of a disciplined oscillator
           *   looking undisciplined. 48% of the disagreement.
           *
           *   The rest is the stale-echo guard, fixed separately below.
           *
           * CORR and ZC count as locked. They are one-second states that mean
           * the loop is DOING ITS JOB — this algorithm corrects on a schedule
           * as a form of self-test, which is the same reasoning that keeps them
           * from resetting s_mla_quiet in the loop itself. Without this the
           * digits would blink white once per correction: 16 times in the three
           * hours measured. */
          locked = (strncmp(c->trendstr,"LOCK",4) == 0);
          if (!locked && c->active_algo == 12)
              locked = (strncmp(c->trendstr,"CORR",4) == 0) ||
                       (strncmp(c->trendstr,"ZC",2)   == 0);
#ifdef GPSDO_LTIC
      } else if (c->active_algo == 13) {
          /* ALGORITHM 13 WAS MISSING FROM THE LIST ABOVE — the same omission
           * as algorithm 12's, one algorithm later, and worse here because the
           * trend test could never have matched even if 13 had been listed:
           * the Kalman loop does not emit "LOCK". Its whole vocabulary is
           * KAL / REJ / NOPH / ARM / WAIT / NoCT / NoPL.
           *
           * So 13 fell through to the frequency-average branch below, which is
           * written for loops that have no lock state and is precisely what the
           * comment above says green must not come from. Consequences, both
           * structural rather than marginal: for the first seventeen minutes
           * neither long average exists, so `locked` is false by construction
           * and a filter that reached the band in three minutes showed
           * ACQUIRING and white digits for fourteen more; and after that the
           * verdict was a statement about the COUNTER while the loop's own
           * estimate of phase and of its own uncertainty — the two things only
           * this algorithm has — went unread.
           *
           * The verdict now comes from the filter, computed where the filter
           * knows it. See the derivation at the "IS THE LOOP LOCKED?" block in
           * gpsdo_algorithms.cpp: detector fed this second, estimated phase
           * inside the LC-measured band, and a covariance small enough for that
           * estimate to mean anything. */
          locked = kf_locked();
#endif
      } else {
          /* Algo 0 has no live lock flag, so the
           * long-window criterion stays, but it must be BACKED by the fast
           * 10 s average still sitting near 10 MHz — losing discipline now
           * kills the green in ~10 s, not minutes. */
          if      (f->full10000) { double e = f->avg10000 - 10000000.0;
                                   locked = (e > -0.001 && e < 0.001); }
          else if (f->full1000)  { double e = f->avg1000  - 10000000.0;
                                   locked = (e > -0.010 && e < 0.010); }
          if (locked && f->full10) {
              /* ONE FULL COUNT, not half of one.
               *
               * The 10 s average is a cycle count over ten seconds, so its
               * granularity is 0.1 Hz and it can only ever read a multiple of
               * that. Measured over the 20.08 16:04 run it took exactly three
               * values — -100, 0 and +100 mHz — and nothing between. A
               * threshold of 50 mHz is therefore HALF A COUNT: it does not mean
               * "within 50 mHz", it means "the counter must read exactly
               * 10 000 000", and a single count either way killed the green.
               * That happened on 8.3% of settled samples and accounted for 46%
               * of the colour disagreeing with the loop.
               *
               * 0.15 Hz is one count plus half a count of margin: a one-count
               * wobble passes, and a genuine loss of discipline — which is many
               * counts, and is what this guard exists to catch — still fails
               * it. The alternative, testing avg100 against 50 mHz, is
               * meaningful on ITS grid (10 mHz, and it never left +/-50 mHz in
               * three hours) but responds in 100 s where the point of this
               * guard was to kill the green in about ten. */
              double e10 = f->avg10 - 10000000.0;
              if (e10 < -0.150 || e10 > 0.150) locked = false;  /* stale echo */
          }
          if (strncmp(control_status_short_text(c),"hit",3) == 0) locked = true;
      }
      return locked;
  }

  static void tft_update(const GpsData_t *g, const FreqSnap_t *f,
                         const CtrlData_t *c, const Uptime_t *u,
                         bool aht_ok, bool bmp_ok, bool bme_ok,
                         bool ina_ok, bool ocxo_temp_ok)
  {
      char s[28];

      const bool encl_humi_ok = aht_ok || bme_ok;
      const bool encl_pres_ok = bmp_ok || bme_ok;

      const bool ocxo_power_ok = ina_ok;

      /* ---- header right: LMT clock + day ---- */
      if (g->valid) {
          uint8_t lh, lm, ls, ld, lmo; uint16_t lyr;
          apply_time_offset(g->hours, g->mins, g->secs,
                            g->day, g->month, g->year,
                            &lh, &lm, &ls, &ld, &lmo, &lyr);
          snprintf(s, sizeof(s), "LMT %02d:%02d:%02d %s",
                   lh, lm, ls, day_of_week_str(ld, lmo, lyr));
      } else {
          snprintf(s, sizeof(s), "LMT --:--:-- ---");
      }
      if (s_hdr_sprite_ok) {
          /* ── sprite path: erase band in RAM, redraw both fields, one push ──
           * The whole header band is rebuilt each wake (product name is static
           * but cheap to redraw) so the LMT erase happens invisibly in RAM. */
          s_hdr_sprite.fillSprite(HPAL_BG);
          TFT_FONT_HEAD(s_hdr_sprite);
          s_hdr_sprite.setTextColor(HPAL_WHITE, HPAL_BG);
          /* product name left */
          {
              char hdr[24];
              snprintf(hdr, sizeof(hdr), "%s %s", PROGRAM_NAME, PROGRAM_VERSION);
              s_hdr_sprite.setTextDatum(TL_DATUM);
              s_hdr_sprite.setTextPadding(0);
              s_hdr_sprite.drawString(hdr, TFT_S(6), TFT_SY(3) + TFT_YOFF);
          }
          /* LMT right-anchored. Drawn BEFORE the CPU field on purpose: with a
           * padding of TFT_S(130) TFT_eSPI erases a band running from
           * (anchor - padding) rightwards to the anchor — 276..471 on the 480
           * panel — which reaches well past the clock's own glyphs and into the
           * space the CPU reading sits in. Whether it reaches far enough to eat
           * a glyph depends on font metrics nobody should have to predict, so
           * the order answers it instead: CPU goes down last and carries no
           * padding of its own here (the whole band is rebuilt in RAM each
           * second), so neither field can erase the other. */
          s_hdr_sprite.setTextDatum(TR_DATUM);
          s_hdr_sprite.setTextPadding(HDR_LMT_PAD);
          s_hdr_sprite.drawString(s, TFT_W - TFT_S(6), TFT_SY(3) + TFT_YOFF);

          /* CPU last, on the centre line of the bar — see hdr_cpu_slot(). The
           * whole band is rebuilt in RAM each second, so this needs no padding
           * of its own; drawing it after the clock also means the clock's erase
           * can never reach it, whatever the two widths turn out to be.
           * 255 = not measured yet (the first second after boot): draw nothing
           * rather than a lie. */
          {
              uint8_t ld = cpu_load_pct();
              if (ld <= 100u) {
                  char cs[12];
                  int cx, pad;
                  snprintf(cs, sizeof(cs), "CPU %u%%", (unsigned)ld);
                  if (hdr_cpu_slot(s_hdr_sprite, cs, s, &cx, &pad)) {
                      s_hdr_sprite.setTextDatum(TC_DATUM);
                      s_hdr_sprite.setTextPadding(0);
                      s_hdr_sprite.drawString(cs, cx, TFT_SY(3) + TFT_YOFF);
                  }
              }
          }

          s_hdr_sprite.pushSprite(0, 0);
      } else {
          /* ── direct-draw fallback ── */
          TFT_FONT_HEAD(s_tft);
          s_tft.setTextColor(TFT_WHITE, TFT_COL_HEADER);
          s_tft.setTextDatum(TR_DATUM);
          s_tft.setTextPadding(HDR_LMT_PAD);
          s_tft.drawString(s, TFT_W - TFT_S(6), TFT_SY(3) + TFT_YOFF);
          /* CPU on the centre line, with a padding sized to the widest reading
           * the field can show so it erases its own previous value — 100% is
           * wider than 66% — and stops well short of the name and the clock. */
          {
              uint8_t ld = cpu_load_pct();
              if (ld <= 100u) {
                  char cs[12];
                  int cx, pad;
                  snprintf(cs, sizeof(cs), "CPU %u%%", (unsigned)ld);
                  if (hdr_cpu_slot(s_tft, cs, s, &cx, &pad)) {
                      s_tft.setTextDatum(TC_DATUM);
                      s_tft.setTextPadding(pad);
                      s_tft.drawString(cs, cx, TFT_SY(3) + TFT_YOFF);
                  }
              }
          }
      }
      s_tft.setTextDatum(TL_DATUM);

      /* ---- frequency, font 4 size 2, centred, colour-coded ----
       * For algorithm 0, lock indication is based on the actual deviation
       * of the best available frequency average from 10 MHz. Thresholds:
       *   10000-s window: |e| ≤ 1.0 mHz  (1e-10)
       *    1000-s window: |e| ≤ 10  mHz  (1e-9)                          */
      {
          uint16_t fcol = TFT_COL_FREQ;   /* white by default; green on lock */
          bool locked = false;
          bool busy = (g_svin_active || g_warmup_active || g_calib_active);
          /* busy↔normal mode change: invalidate the cache so the next draw
           * fires. With the sprite the old band-wipe + separator touch-up are
           * gone — fillSprite(PAL_BG) erases the whole band in RAM and the
           * separators/side rails are never inside the sprite, so they stay. */
          static bool tft_prev_busy = false;
          if (tft_prev_busy != busy) {
              tft_prev_busy = busy;
              tft_prev[0][0] = '\0';
          }
          if (busy) {
              /* One phrasing for every long-running procedure: a spelled-out
               * name, then its progress figure. Short codes like "SVIN"/"CAL"
               * told the user little, and "CAL" was ambiguous — C, CT and LC
               * take very different times, so the countdown alone was
               * confusing.
               *
               * Note the two figures differ in kind: warmup and the
               * calibrations count DOWN (seconds left), while survey-in counts
               * UP — the receiver reports elapsed time, and completion also
               * depends on accuracy, so a "remaining" figure would be a guess.
               * The "+/-" marks the accuracy so the pair reads unambiguously.
               * The label is "Survey" rather than "Survey-in" so the worst
               * case (a poor-signal fix: four-digit seconds AND three-digit
               * metres) still fits the 320-px panel in font 4. */
              if (g_svin_active)
                  snprintf(s, sizeof(s), "Survey %us +/-%um",
                           (unsigned)g_svin_dur, (unsigned)g_svin_acc_m);
              else if (g_warmup_active)
                  snprintf(s, sizeof(s), "OCXO warmup %us",
                           (unsigned)g_warmup_remaining);
              else {
                  const char *what = (g_calib_kind == CALIB_CT) ? "CT"
                                   : (g_calib_kind == CALIB_LC) ? "LTIC cal"
                                                                : "Calibrate";
                  snprintf(s, sizeof(s), "%s %us", what,
                           (unsigned)g_calib_remaining);
              }
              fcol = TFT_COL_HOLD;
          } else {
          /* The verdict lives in tft_loop_locked() now, because the status bar
           * needs exactly the same one and the two used to disagree. This else
           * branch continues to the `#undef FW` below — it carries the whole
           * not-busy path, not just this line. */
          locked = tft_loop_locked(f, c);

          if      (c->holdover_mode) fcol = TFT_COL_HOLD;
          else if (locked)           fcol = TFT_COL_LOCK;

          /* Two panels, two ways of holding the reading still.
           *
           * 320×240 pads the value to a 14-char field, as the display has done
           * since v0.89: with a fixed-width font that makes the WHOLE string a
           * constant width regardless of how many decimals the averaging
           * window shows, so the centred text has nothing to shift. (Monospace
           * alone is not enough — it holds the digits steady relative to each
           * other, but a string that loses a character still gets re-centred,
           * moving every glyph half a character sideways.)
           *
           * 480×320 leaves the value unpadded and anchors the string by its
           * right edge instead (FREQ_ANCHOR_X) — same result, "Hz" nailed
           * down, and it is what's verified on that panel. */
#if defined(GPSDO_TFT_ILI9488)
          #define FW 1
#else
          #define FW 14
#endif
          if      (f->full10000) { static char ff[16]; dtostrf(f->avg10000,FW,4,ff); snprintf(s,sizeof(s),"%s Hz",ff); }
          else if (f->full1000)  { static char ff[16]; dtostrf(f->avg1000, FW,3,ff); snprintf(s,sizeof(s),"%s Hz",ff); }
          else if (f->full100)   { static char ff[16]; dtostrf(f->avg100,  FW,2,ff); snprintf(s,sizeof(s),"%s Hz",ff); }
          else if (f->full10)    { static char ff[16]; dtostrf(f->avg10,   FW,1,ff); snprintf(s,sizeof(s),"%s Hz",ff); }
          else if (f->calcfreqint > 0) { snprintf(s,sizeof(s),"%*ld Hz",FW,(long)f->calcfreqint); }
          else { snprintf(s,sizeof(s),"no signal"); fcol = TFT_COL_ALERT; }
          #undef FW
          }

          /* colour participates in cache key */
          static uint16_t prev_fcol = 0;
          if (prev_fcol != fcol) { tft_prev[0][0] = '\0'; prev_fcol = fcol; }

          /* draw only when the displayed string or colour actually changed */
          if (strncmp(tft_prev[0], s, sizeof(tft_prev[0])-1) != 0) {
              strncpy(tft_prev[0], s, sizeof(tft_prev[0])-1);

              if (s_freq_sprite_ok) {
                  /* ── sprite path: erase+draw in RAM, one push to panel ── */
                  s_freq_sprite.fillSprite(PAL_BG);
                  /* Font per panel, exactly as the direct path: the sprites are
                   * created on BOTH panels, so hard-coding GF_* here would have
                   * kept the 320×240 build on the GFX faces regardless of the
                   * TFT_FONT_* macros. */
                  if (busy) TFT_FONT_STATUS(s_freq_sprite);
                  else      TFT_FONT_FREQ_ON(s_freq_sprite);
                  /* map RGB565 colour → palette index */
                  uint8_t pidx = (fcol == TFT_COL_LOCK)  ? PAL_LOCK
                               : (fcol == TFT_COL_HOLD)  ? PAL_HOLD
                               : (fcol == TFT_COL_ALERT) ? PAL_ALERT
                               : PAL_WHITE;
                  s_freq_sprite.setTextColor(pidx, PAL_BG);
                  /* text Y in sprite-local coords (screen Y − sprite top).
                   * On the 480×320 panel the big GF_FREQ glyph sits a touch
                   * low in the band; nudge it up 4 px for optical centring. */
#if defined(GPSDO_TFT_ILI9488)
                  int sy_local = (TFT_SY(40) + TFT_YOFF - 4) - FREQ_SPR_Y;
#else
                  int sy_local = (TFT_SY(40) + TFT_YOFF) - FREQ_SPR_Y;
#endif
                  /* Right-anchored (see FREQ_ANCHOR_X), both panels. Busy
                   * messages keep MC_DATUM: they are prose, not a column of
                   * digits, and there is nothing in them to line up. */
                  if (busy) {
                      s_freq_sprite.setTextDatum(MC_DATUM);
                      s_freq_sprite.drawString(s, TFT_W/2, sy_local);
                  } else {
                      s_freq_sprite.setTextDatum(MR_DATUM);
                      s_freq_sprite.drawString(s, FREQ_ANCHOR_X, sy_local);
                  }
                  if (!busy) TFT_FONT_FREQ_OFF(s_freq_sprite);
                  /* FREQ_SPR_Y is TFT_SY(22) — the sprite's first row lands
                   * exactly on the header separator, so the push would wipe it.
                   * Draw it into the sprite instead (PAL_WHITE is in the
                   * palette): line and text then go out in the same transfer,
                   * with nothing to repaint afterwards. The side rails need the
                   * same treatment — fillSprite clears the whole band, so
                   * without them the frame simply vanished either side of the
                   * frequency and the rails appeared not to meet the header
                   * line. */
                  s_freq_sprite.drawFastHLine(0, 0, TFT_W, PAL_WHITE);
                  s_freq_sprite.drawFastVLine(0,         0, FREQ_SPR_H, PAL_WHITE);
                  s_freq_sprite.drawFastVLine(TFT_W - 1, 0, FREQ_SPR_H, PAL_WHITE);
                  s_freq_sprite.pushSprite(0, FREQ_SPR_Y);
              } else {
                  /* ── direct-draw fallback (no sprite / low heap) ── */
                  if (busy) TFT_FONT_STATUS(s_tft);
                  else      TFT_FONT_FREQ_ON(s_tft);
                  s_tft.setTextColor(fcol, TFT_COL_BG);
                  s_tft.setTextPadding(TFT_S(316));
                  if (busy) {
                      s_tft.setTextDatum(MC_DATUM);
                      s_tft.drawString(s, TFT_W/2, TFT_SY(40) + TFT_YOFF);
                  } else {
                      s_tft.setTextDatum(MR_DATUM);
                      s_tft.drawString(s, FREQ_ANCHOR_X, TFT_SY(40) + TFT_YOFF);
                  }
                  if (!busy) TFT_FONT_FREQ_OFF(s_tft);
                  /* the wide padding fill spills past the freq separator and
                   * the side rails — redraw them after each update */
                  s_tft.drawFastHLine(0, TFT_SY(58), TFT_W, TFT_COL_FRAME);
                  s_tft.drawFastVLine(0,         TFT_SY(23), TFT_SY(58) - TFT_SY(23), TFT_COL_FRAME);
                  s_tft.drawFastVLine(TFT_W - 1, TFT_SY(23), TFT_SY(58) - TFT_SY(23), TFT_COL_FRAME);
              }
          }
          s_tft.setTextDatum(TL_DATUM);
      }

      /* ---- info grid, left column ---- */
      if (g->valid)
          snprintf(s,sizeof(s),"UTC: %02d:%02d:%02d %s", g->hours,g->mins,g->secs,
                   day_of_week_str(g->day,g->month,g->year));
      else snprintf(s,sizeof(s),"UTC: --:--:--");
      tft_val(1, TFT_COL_L, TFT_GRID_Y+0*TFT_ROW_H, TFT_S(156), TFT_COL_VALUE, s);

      if (g->valid) snprintf(s,sizeof(s),"DATE: %02d/%02d/%04d", g->day,g->month,g->year);
      else          snprintf(s,sizeof(s),"DATE: --/--/----");
      tft_val(2, TFT_COL_L, TFT_GRID_Y+1*TFT_ROW_H, TFT_S(156), TFT_COL_VALUE, s);

      snprintf(s,sizeof(s),"Uptime: %s %s", u->days_str, u->time_str);
      tft_val(3, TFT_COL_L, TFT_GRID_Y+2*TFT_ROW_H, TFT_S(156), TFT_COL_VALUE, s);

      if (gpsdo_control_algorithm_active())
          snprintf(s,sizeof(s),"Algo: %u %s", c->active_algo, control_status_short_text(c));
      else
          control_progress_text(s, sizeof(s), c);
      tft_val(4, TFT_COL_L, TFT_GRID_Y+3*TFT_ROW_H, TFT_S(156), TFT_COL_VALUE, s);

#if defined(GPSDO_TFT_ILI9488)
      /* One right-hand alignment line per column, measured once.
       *
       * The left column reads down to "hPa" on the enclosure row and the right column
       * to "ns" on the phase row: those are the widest strings in their columns,
       * so the eye already takes their right edges as the columns' edges. The
       * remaining fields are pulled onto those lines instead of being left to
       * stop wherever their own text happens to run out.
       *
       * Measured, not estimated. Every value in these rows is fixed-width
       * (dtostrf with explicit widths), so each string has a constant width and
       * a constant right edge — but that edge follows from the font's glyph
       * metrics, which are not the sort of thing to guess at. The sample strings
       * use '0' for every digit: FreeSans digits are tabular, so a zero measures
       * exactly as wide as any other, so this is the real edge.
       * Computed on first use: these strings change their digits, never their
       * shape. */
      static int16_t align_L = 0, align_R = 0;
      if (align_L == 0) {
          align_L = TFT_COL_L + tft_text_w("EN: 00.00 C 0000.00 hPa");
          align_R = TFT_COL_R + tft_text_w("Vph: 0.000 V dph: +0000ns");
      }
#endif

      { static char fv[8];
        double vdd = (c->avg_vdd_adc > 0)
                ? (1.21 * 4096.0) / (double)c->avg_vdd_adc
                : 3.3;

        double vctl = ((double)c->avg_vctl_adc / 4096.0) * vdd;
        dtostrf(vctl, 5, 3, fv);
#if defined(GPSDO_TFT_ILI9488)
        /* Split, so "Vct: 1.970 V" can sit on the alignment line while "PWM:"
         * stays with the other labels at the column's left edge. As one string
         * only one of those two could be true.
         *
         * Both carry padding. An earlier version passed zero here, reasoning
         * that "%5u" and dtostrf(5,3) are fixed-width so nothing could shrink
         * and leave a tail, and that the font paints its own glyph backgrounds
         * anyway. On the panel the last PWM digit kept fragments of the digit
         * before it. Fixed character count is not fixed pixel width — and more
         * to the point, padding is how every other cell in this file clears
         * itself, which is a convention that has been working for far longer
         * than that reasoning had been thought about.
         *
         * Sized by measurement rather than assumption, like the rows below: the
         * value's pad is its own widest form, the label's is the rest of the
         * space up to it, so the two tile the row exactly and cannot overlap. */
        static int16_t vct_w = 0;
        if (vct_w == 0) vct_w = tft_text_w("Vct: 0.000 V");
        snprintf(s,sizeof(s),"PWM: %5u", c->pwm_output);
        tft_val(5, TFT_COL_L, TFT_GRID_Y+4*TFT_ROW_H,
                (uint16_t)(align_L - vct_w - TFT_COL_L), TFT_COL_VALUE, s);
        snprintf(s,sizeof(s),"Vct: %s V", fv);
        tft_val_r(19, align_L, TFT_GRID_Y+4*TFT_ROW_H,
                  (uint16_t)vct_w, TFT_COL_VALUE, s);
#else
        snprintf(s,sizeof(s),"PWM:%5u Vct:%sV", c->pwm_output, fv);
        tft_val(5, TFT_COL_L, TFT_GRID_Y+4*TFT_ROW_H, TFT_S(156), TFT_COL_VALUE, s);
#endif
      }

      /* ---- info grid, right column ---- */
      if (g->pos_valid) {
          if (g->time_mode) {
              snprintf(s,sizeof(s),"Sat: %2d HDOP: TIME", g->sats);
          } else {
              static char fhd[8]; dtostrf((double)g->hdop/100.0,4,2,fhd);
              snprintf(s,sizeof(s),"Sat: %2d HDOP: %s", g->sats, fhd);
          }
      } else snprintf(s,sizeof(s),"Sat: %2d no fix", g->sats);
      tft_val(6, TFT_COL_R, TFT_GRID_Y+0*TFT_ROW_H, TFT_S(148), TFT_COL_VALUE, s);

      if (g->pos_valid) { static char fl[12]; dtostrf(g->lat,10,6,fl);
          snprintf(s,sizeof(s),"Lat: %s",fl); }
      else snprintf(s,sizeof(s),"Lat: ---");
      tft_val(7, TFT_COL_R, TFT_GRID_Y+1*TFT_ROW_H, TFT_S(148), TFT_COL_VALUE, s);

      if (g->pos_valid) { static char fn[12]; dtostrf(g->lon,10,6,fn);
          snprintf(s,sizeof(s),"Lon: %s",fn); }
      else snprintf(s,sizeof(s),"Lon: ---");
      tft_val(8, TFT_COL_R, TFT_GRID_Y+2*TFT_ROW_H, TFT_S(148), TFT_COL_VALUE, s);

      if (g->pos_valid) snprintf(s,sizeof(s),"Alt:  %dm",(int)(g->alt + g_altitude_offset));
      else              snprintf(s,sizeof(s),"Alt: ---");
#if defined(GPSDO_TFT_ILI9488)
      snprintf(s,sizeof(s), g->pos_valid ? "Alt:  %d m" : "Alt: ---",
               (int)(g->alt + g_altitude_offset));
      /* Alt gives up the right half of its field to qErr. Grouping is the whole
       * point: qErr is the receiver's own report on its 1PPS, so it belongs
       * with the fix data, which then leaves the row below free to hold Vcc
       * beside Vdd — supplies together, GPS together. This row is where the
       * space was: ~134 px of slack after the altitude, so the split costs
       * nothing the grid was using.
       *
       * Label and value are two fields, not one string. Right-anchoring the
       * whole thing nailed "ns" down but then dragged "qErr:" along with the
       * digits — the label belongs to the slot, not to the value. So the label
       * sits at its slot's left edge and never moves, the value keeps a right
       * anchor so the unit stays put, and only the gap between them changes.
       * This is how the Vph/dph row has always behaved: fixed label,
       * fixed-width value.
       *
       * All three paddings tile the original Alt field exactly and must not
       * overlap. TFT_eSPI fills background rightward from a TL_DATUM anchor and
       * leftward from a TR_DATUM one, so if two fills met, every repaint would
       * erase the neighbour's tail:
       *     Alt     TFT_S(70) = 105 px   252..357   ("Alt:  175 m" ~88 px)
       *     qErr:   TFT_S(30) =  45 px   357..402   ("qErr:"       ~41 px)
       *     value   TFT_S(48) =  72 px   402..474   ("+12.3ns"     ~63 px)
       * 105 + 45 + 72 = 222 = TFT_S(148), the width the field had as one cell.
       * The label carries padding only so that it erases itself when SAW goes
       * off and its string becomes empty.
       *
       * The 320 panel keeps the field undivided and leaves qErr in the sensor
       * row below: at 8 px per character the two strings want ~168 px there and
       * the cell is 148. */
      tft_val(9, TFT_COL_R, TFT_GRID_Y+3*TFT_ROW_H, TFT_S(70), TFT_COL_VALUE, s);
  #ifdef GPSDO_LTIC
      /* LTIC timing telemetry is only meaningful when the detector hardware
       * is present. qErr is the paired TIM-TP correction used by the surviving
       * LTIC-based algorithms 11, 12 and 13. */
      {
          bool saw = g_qerr_enable;   /* what dph has had removed, whatever the algo */
          if (saw && g_qerr_valid) {
              /* Always a sign and a fixed-width magnitude, so the digits don't
               * shuffle sideways when qErr crosses zero — otherwise the '-'
               * appears and disappears and shifts everything after it. */
              double q = (double)g_qerr_ns;
              char sign = (q < 0.0) ? '-' : '+';
              static char fq[8]; dtostrf(fabs(q), 4, 1, fq);  /* width 4: " 9.9" */
              snprintf(s, sizeof(s), "%c%sns", sign, fq);
          } else if (saw) {
              snprintf(s, sizeof(s), "---");
          } else {
              s[0] = '\0';
          }
          tft_val  (17, TFT_COL_R + TFT_S(70),  TFT_GRID_Y+3*TFT_ROW_H,
                    TFT_S(30), TFT_COL_VALUE, saw ? "qErr:" : "");
          tft_val_r(14, TFT_COL_R + TFT_S(148), TFT_GRID_Y+3*TFT_ROW_H,
                    TFT_S(48), TFT_COL_VALUE, s);
      }
  #endif
#else
      /* qErr shares the Alt row with the fix data it belongs to: the receiver's
       * report for its 1PPS sits beside the position from the same solution, leaving
       * the row below free for the two supply rails. This also keeps the small-panel
       * layout consistent with the 480 display.
       *
       * At 8 px per character:
       *     "Alt:175m"     8 ch = 64 px   168..232
       *     "qE:+12.3ns"  10 ch = 80 px   232..316
       *
       * The field is 148 px wide, so the two background fills tile it exactly without
       * erasing each other's tail.
       *
       * The compact labels are required by the available width:
       *   - Alt omits the space after ':';
       *   - qErr is shortened to "qE:".
       *
       * The value keeps its sign and decimal precision, which carry the useful
       * information. */
      snprintf(s,sizeof(s), g->pos_valid ? "Alt:%dm" : "Alt:---",
               (int)(g->alt + g_altitude_offset));
      tft_val(9, TFT_COL_R, TFT_GRID_Y+3*TFT_ROW_H, TFT_S(64), TFT_COL_VALUE, s);
  #ifdef GPSDO_LTIC
      {   /* Guarded like the row it came from: qErr is shown only under the
           * conditions where the corresponding timing data is valid. */
          bool saw = g_qerr_enable;   /* what dph has had removed, whatever the algo */
          if (saw && g_qerr_valid) {
              /* Fixed-width magnitude and an always-present sign, so the digits
               * do not shuffle sideways when qErr crosses zero. */
              double q = (double)g_qerr_ns;
              char sign = (q < 0.0) ? '-' : '+';
              static char fq[8]; dtostrf(fabs(q), 4, 1, fq);  /* width 4: " 9.9" */
              snprintf(s, sizeof(s), "%c%sns", sign, fq);
          } else if (saw) {
              snprintf(s, sizeof(s), "---");
          } else {
              s[0] = '\0';
          }
          /* LABEL AND VALUE ARE TWO FIELDS. They were one right-anchored
           * string, and the label jumped: anchoring the whole thing keeps "ns"
           * still but drags "qE:" left and right as the digits change width.
           * The label belongs to the slot, not to the value — exactly what the
           * 480 branch above says, and this is the same fix.
           *
           * The label carries padding of its own so that it erases itself when
           * SAW goes off and its string becomes empty. Paddings are MEASURED
           * widths of each field's widest form, not 8 px per character — font 2
           * is proportional and the two disagree by a fifth:
           *     Alt     TFT_S(64) = 64 px   168..232   ("Alt:1750m"  60)
           *     "qEr:"  TFT_S(26) = 26 px   232..258   ("qEr:"       25)
           *     value   TFT_S(56) = 56 px   258..314   ("+123.4ns"   56)
           * 64 + 26 + 56 = 146 = TFT_COL_R..314, so the three fills tile the
           * row exactly and none erases its neighbour's edge.
           *
           * The anchor is 314, not the cell's own 316: it is the alignment
           * line this panel already uses for Vdd (TFT_W - TFT_S(6)), and dph
           * and the OCXO current are pinned to it too, so the four right edges
           * form one column instead of four near-misses.
           *
           * The label got its 'r' back. It was cut to "qE:" when the field was
           * one 148 px cell counted at 8 px per character; measured, the row
           * has the 6 px, and "qEr:" is the abbreviation that reads as qErr. */
          tft_val  (17, TFT_COL_R + TFT_S(64), TFT_GRID_Y+3*TFT_ROW_H,
                    TFT_S(26), TFT_COL_VALUE, saw ? "qEr:" : "");
          tft_val_r(14, TFT_COL_R + TFT_S(146), TFT_GRID_Y+3*TFT_ROW_H,
                    TFT_S(56), TFT_COL_VALUE, s);
      }
  #endif
#endif

#if defined(GPSDO_TFT_ILI9488)
      /* Split so the current lands on the right column's alignment line, level
       * with the "ns" above it. Both fields need padding: each collapses to a
       * shorter form when the sensor is missing, and a shrinking string leaves
       * its old tail behind otherwise.
       *
       * Both dtostrf widths are sized for the LONGEST form, not the usual one,
       * because dtostrf's width is a minimum rather than a field size — ask for
       * five and "12.050" still prints six. Get that wrong and the text after
       * the number jumps a digit's width the moment the value crosses a power of
       * ten, which is exactly what the pressure field did below 1000 hPa.
       *   voltage 6: "12.050" / " 4.920".  Reads ~4.9 V today, but the changelog
       *     has this field as "OX:12.05V" in v0.92, so the crossing is a real
       *     configuration rather than a hypothetical.
       *   current 7: "1250.00" / " 178.00".  Draws ~180 mA today with an OCXO,
       *     but a DOCXO's oven pulls well over an amp on warm-up, and the point
       *     of this field is to watch exactly that.
       *
       * The split is measured, not apportioned. align_R was measured from the
       * phase row's whole string, so the current's widest form is the only other
       * number needed and the two then tile the row exactly. That matters more
       * here than elsewhere: at 1250 mA the two fields want ~211 px of the 219
       * available, so there is no room for a constant that guesses wrong. */
      { static char fv[10],fi[10];
        static int16_t ina_ma_w = 0;
        if (ina_ma_w == 0) ina_ma_w = tft_text_w("0000.00 mA");
        if (ocxo_power_ok) {
            dtostrf(g_ocxo_volt,6,3,fv); dtostrf(g_ocxo_curr,7,2,fi);
            snprintf(s,sizeof(s),"OX: %s V",fv);
        } else {
            snprintf(s,sizeof(s),"OX: ---");
        }
        tft_val(10, TFT_COL_R, TFT_GRID_Y+4*TFT_ROW_H,
                (uint16_t)(align_R - ina_ma_w - TFT_COL_R), TFT_COL_VALUE, s);
        if (ocxo_power_ok) snprintf(s,sizeof(s),"%s mA",fi);
        else        s[0] = '\0';
        tft_val_r(20, align_R, TFT_GRID_Y+4*TFT_ROW_H,
                  (uint16_t)ina_ma_w, TFT_COL_VALUE, s);
      }
#else
      /* TWO FIELDS, so the current lands on this panel's right-hand alignment
       * line — the same 314 that Vdd, qErr and dph are anchored to. As one
       * string its right edge was wherever the text happened to end (309 with
       * today's readings) and it moved whenever a digit was gained or lost.
       *
       * The paddings are the MEASURED widths of each field's widest form, not
       * 8 px per character — font 2 is proportional, and the difference is not
       * small: "OX:4.920V" measures 68 px where counting characters says 80.
       *     voltage  TFT_S(76) = 76 px   168..244   ("OX:12.050V" 76)
       *     current  TFT_S(70) = 70 px   244..314   ("1250.00mA"   69)
       * 76 + 70 = 146 = TFT_COL_R..314, so the two fills tile the row exactly
       * and neither erases the other's edge.
       *
       * Both widest forms, not today's: dtostrf's width is a MINIMUM, so a
       * 12 V supply prints six characters where 4.9 V prints five, and a
       * DOCXO's oven pulls past 1000 mA on warm-up and prints seven. Sizing
       * for the usual reading is what makes a field eat its neighbour the one
       * time it matters.
       *
       * The space after the colon is gone — that is the 6 px that decides
       * whether the 12 V form fits, and it also puts this row in step with
       * "Alt:", "Vph:", "Vcc:" and "Vdd:", none of which carries one. */
      { static char fv[10],fi[10];
        if (ocxo_power_ok) { dtostrf(g_ocxo_volt,5,3,fv);
                      snprintf(s,sizeof(s),"OX:%sV",fv); }
        else          snprintf(s,sizeof(s),"OX:---");
        tft_val(10, TFT_COL_R, TFT_GRID_Y+4*TFT_ROW_H,
                TFT_S(76), TFT_COL_VALUE, s);
        if (ocxo_power_ok) { dtostrf(g_ocxo_curr,6,2,fi);
                      snprintf(s,sizeof(s),"%smA",fi); }
        else          s[0] = '\0';
        tft_val_r(20, TFT_COL_R + TFT_S(146), TFT_GRID_Y+4*TFT_ROW_H,
                  TFT_S(70), TFT_COL_VALUE, s);
      }
#endif

      /* ---- sensor row ---- */
      /* ft/fp declared at function scope so the split-field path below (which
       * lives outside the encl_pres_ok block) can still see them. */
      static char ft[8], fp[10];
      if (encl_pres_ok) {
          /* Pressure width is 7 (480) / 6 (320), not 6 / 5. dtostrf's width is a
           * MINIMUM, not a field size: "1013.25" overruns a 6 and prints seven
           * characters, while "999.87" fits and prints six. So every time the
           * weather dropped below 1000 hPa the string lost a character and the
           * whole tail — "hPa" included — slid one digit left. Asking for the
           * width the four-digit form actually needs pads the three-digit form
           * with a leading space instead, and the unit stops moving.
           *
           * This is also what the left column's alignment line is measured
           * against ("EN: 00.00 C 0000.00 hPa"), so below 1000 hPa the field
           * was not even reaching its own line. */
#if defined(GPSDO_TFT_ILI9488)
          dtostrf(g_encl_temp,5,2,ft); dtostrf(g_encl_pres,7,2,fp);
#else
          dtostrf(g_encl_temp,4,1,ft); dtostrf(g_encl_pres,6,1,fp);
#endif
      }
#if defined(GPSDO_TFT_ILI9488)
      /* On 480×320 the enclosure row is split like Vct: label+temp left-anchored, pressure
       * right-anchored to align_L so "hPa" sits exactly on the column's
       * alignment line (same edge as "% rH" below and "V" in Vct above). The
       * old single-string form let the right edge drift, because dtostrf pads
       * short numbers with a SPACE (narrower than a '0' in FreeSans), so below
       * 10 °C or 1000 hPa the whole tail shifted left of align_L. Right-
       * anchoring the pressure+unit makes that drift invisible: the string's
       * right edge is pinned no matter what its left pad is.
       *
       * Padding: temp slot is the gap from TFT_COL_L to the pressure slot's
       * left start. Pressure slot pad TFT_S(70) covers "0000.00 hPa" (~95 px).
       * align_L − TFT_COL_L ≈ 234, so temp gets ~139 and pressure ~95. */
      {
          const int16_t pres_pad = TFT_S(70);
          const int16_t pres_x   = align_L;
          const int16_t temp_pad = (uint16_t)(pres_x - pres_pad - TFT_COL_L);
          if (encl_pres_ok) {
              snprintf(s,sizeof(s),"EN: %s C",ft);
          } else {
              snprintf(s,sizeof(s),"EN: ---");
          }
          tft_val(11, TFT_COL_L, TFT_SENS_Y, temp_pad, TFT_COL_VALUE, s);
          if (encl_pres_ok) {
              snprintf(s,sizeof(s),"%s hPa",fp);
          } else {
              snprintf(s,sizeof(s),"");
          }
          tft_val_r(19, pres_x, TFT_SENS_Y, pres_pad, TFT_COL_VALUE, s);
      }
#else
      if (encl_pres_ok) {
          /* ft/fp from the function-scope declaration above */
          snprintf(s,sizeof(s),"EN: %sC %shPa",ft,fp);
      }
      else snprintf(s,sizeof(s),"EN: ---");
      tft_val(11, TFT_COL_L, TFT_SENS_Y, TFT_S(156), TFT_COL_VALUE, s);
#endif

#if defined(GPSDO_TFT_ILI9488)
      /* Second sensor row: enclosure humidity on the left, OCXO temperature
       * on the right. The two padded fields tile the enclosure column so
       * neither can erase the other during selective redraw. */
      {
          const int16_t ox_pad = TFT_S(65);
          const int16_t ox_x   = align_L;
          const int16_t rh_pad = (uint16_t)(ox_x - ox_pad - TFT_COL_L);

          if (encl_humi_ok) {
              static char fh[8];
              dtostrf(g_encl_humi,4,2,fh);
              snprintf(s,sizeof(s),"EN:%s %% rH",fh);
          } else {
              snprintf(s,sizeof(s),"EN:---");
          }
          tft_val(12, TFT_COL_L, TFT_SENS_Y + TFT_ROW_H,
                  rh_pad, TFT_COL_VALUE, s);

          if (ocxo_temp_ok) {
              static char fot[8];
              dtostrf(g_ocxo_temp,4,1,fot);
              snprintf(s,sizeof(s),"OX:%s C",fot);
          } else {
              snprintf(s,sizeof(s),"OX:---");
          }
          tft_val_r(16, ox_x, TFT_SENS_Y + TFT_ROW_H,
                    (uint16_t)ox_pad, TFT_COL_VALUE, s);
      }
#else
      /* Second sensor row: enclosure humidity + OCXO temperature.
       * Compact form keeps both measurements inside the 156 px left cell. */
      if (encl_humi_ok || ocxo_temp_ok) {
          static char fh[8], fot[8];
          if (encl_humi_ok) dtostrf(g_encl_humi,4,1,fh);
          if (ocxo_temp_ok)      dtostrf(g_ocxo_temp,4,1,fot);

          if (encl_humi_ok && ocxo_temp_ok)
              snprintf(s,sizeof(s),"EN:%s%% OX:%sC",fh,fot);
          else if (encl_humi_ok)
              snprintf(s,sizeof(s),"EN:%s%%",fh);
          else
              snprintf(s,sizeof(s),"OX:%sC",fot);
      } else {
          snprintf(s,sizeof(s),"EN:--- OX:---");
      }

      tft_val(12, TFT_COL_L, TFT_SENS_Y + TFT_ROW_H,
              TFT_S(156), TFT_COL_VALUE, s);
#endif

#ifdef GPSDO_LTIC
      /* ---- LTIC phase row (only when the TIC hardware is built in) ----
       * Shows the latched TIC voltage, and — once LC has calibrated the
       * detector — the derived phase in ns. Phase is measured RELATIVE to the
       * calibrated zero_offset (the mid-point of the swept band), not from
       * 0 V, and uses the MEASURED ns_per_volt from LC, matching the common
       * LTIC voltage-to-phase conversion. The old code multiplied raw voltage by
       * the compile-time LTIC_NS_PER_VOLT constant (default 0), so it showed
       * nothing once calibrated and would have been wrong (no zero_offset) if
       * the constant were set. */
      {
          static char fv[8]; dtostrf((double)g_ltic_voltage, 5, 3, fv);
          const bool cal = (g_ltic_cal.ns_per_volt > 1.0f);

          double ns = 0.0;
          const bool in_band = ltic_display_phase(&ns);

          /* The formatted phase, for BOTH panels.
           *
           * It used to be declared inside the 480 branch and used in the 320
           * one, so the small-panel build did not compile at all — 'phs' was
           * not declared in that scope. Nothing caught it because until the
           * TFT_eSPI stub went into tools/hostcheck NOTHING compiled a line of
           * the display code: every panel switch was off there for want of the
           * vendor library. A build nobody can build is not a configuration,
           * it is a rumour.
           *
           * The decimal appears only below 100 ns: the 320 cuts a 55 px pad for
           * this field and its own comment warns that a five-digit reading
           * would overrun the label, and "+1234.5ns" is two characters past
           * that. Below 100 the widest form "-99.9ns" is exactly the seven
           * characters the field was measured for, and in the locked regime —
           * the only place a tenth of a nanosecond is worth reading — the
           * decimal is always there.
           *
           * dtostrf, not "%.1f": this file uses no float conversions in
           * snprintf anywhere, deliberately, because they need Float printf
           * enabled in the IDE and print "?" when it is not. dtostrf is
           * Arduino-native and always safe. It emits no leading "+", so the
           * sign is prepended to keep the field's width constant either way. */
          char phs[14], phb[12];
          if (cal) {
              if (ns > -100.0 && ns < 100.0) {
                  dtostrf(ns, -1, 1, phb);
                  snprintf(phs, sizeof(phs), "%s%sns", (ns >= 0.0) ? "+" : "", phb);
              } else {
                  snprintf(phs, sizeof(phs), "%+ldns",
                           (long)(ns < 0.0 ? ns - 0.5 : ns + 0.5));
              }
          } else {
              phs[0] = '\0';
          }

#if defined(GPSDO_TFT_ILI9488)
          /* FIRST sensor row, RIGHT column — swapped with enclosure humidity so the
           * environmental sensors share the left column and the electrical
           * fields the right, with the supply rails directly beneath.
           *
           * Split into label and value, like qErr and Vdd: the label holds the
           * column's left edge, "ns" is pinned to the column's right-hand
           * alignment line, and only the gap between them moves. Drawn as one
           * string the tail wandered — "%+4ld" is four characters wide for a
           * three-digit reading and five for a four-digit one, so "ns" hopped
           * sideways every time the phase crossed 1000, which is precisely when
           * one is watching it.
           *
           * "dph", not "dPh", to match "Vph" beside it: same shape, same case.
           *
           * The split is measured, not apportioned by eye. align_R was itself
           * measured from the whole string, so the label's own width is the only
           * other number needed and the two then tile the field exactly — no
           * constant has to assume how wide FreeSans renders "Vph: 0.000 V dph:".
           * Guessing here is what makes fields overlap and eat each other's
           * edges on repaint, and the guesses in this file have not had a good
           * record.
           *
           * Both fields need their padding: each collapses to a shorter form —
           * the value to nothing at all — when LC has not calibrated the ramp,
           * and a shrinking string leaves its tail behind otherwise. The label's
           * pad equals its own widest form, which is exactly what erases "dph:"
           * when the reading falls back to bare volts. */
          /* ONE DECIMAL WHILE IT FITS, WHOLE NANOSECONDS ABOVE THAT.
           *
           * The serial report has always printed dph to one decimal and the
           * panel printed it whole, which was invisible while the readings were
           * hundreds of nanoseconds and glaring once the loop settled to single
           * digits: the log said -5.2 and the panel said -5.
           *
           * The decimal cannot simply be added, because both phase fields are
           * sized to the string "+0000ns" — the 480 measures align_R from it,
           * the 320 cuts a 55 px pad for it and its own comment warns that a
           * five-digit reading would overrun the label. "+1234.5ns" is two
           * characters past that. So the decimal appears only below 100 ns,
           * where the widest form "-99.9ns" is exactly the seven characters the
           * field was measured for, and above it the format falls back to the
           * whole numbers the pad was cut for. In the locked regime — which is
           * where a tenth of a nanosecond is worth reading at all — the decimal
           * is always there.
           *
           * dtostrf, not "%.1f": this file uses no float conversions in
           * snprintf anywhere, deliberately, because they need Float printf
           * enabled in the IDE and print "?" when it is not. dtostrf is
           * Arduino-native and always safe. It emits no leading "+", so the
           * sign is prepended to keep the field's width constant either way. */
          static int16_t ph_lab_w = 0;
          if (ph_lab_w == 0) ph_lab_w = tft_text_w("Vph: 0.000 V dph:");
          const int16_t ns_pad = (int16_t)(align_R - TFT_COL_R - ph_lab_w);
          snprintf(s, sizeof(s), cal ? "Vph: %s V dph:" : "Vph: %s V", fv);
          tft_val(13, TFT_COL_R, TFT_SENS_Y,
                  (uint16_t)ph_lab_w, TFT_COL_VALUE, s);
          /* "ovf" rather than a dimmed colour: tft_val only repaints when the
           * STRING changes, and out of band the value is pinned — so a colour
           * would never get applied in exactly the case it was meant for. The
           * raw Vph sits beside it and says which end it ran out of. */
          if (cal && in_band) snprintf(s, sizeof(s), "%s", phs);
          else if (cal)       snprintf(s, sizeof(s), "ovf");
          else                s[0] = '\0';
          tft_val_r(21, align_R, TFT_SENS_Y,
                    (uint16_t)ns_pad, TFT_COL_VALUE, s);
#else
          /* Right column, top sensor row — the place the 480 puts it.
           *
           * TWO FIELDS, NOT ONE STRING, for the reason the 480 states: a single
           * right-anchored string nails the unit down but drags the label along
           * with the digits. Vph keeps its slot's left edge and never moves;
           * the phase keeps a right anchor so "ns" stays put; only the gap
           * between them changes.
           *
           * It also would not fit as one string. At 8 px per character
           * "Vph:1.951V dph:+110ns" is 21 ch = 168 px and this cell is 148 —
           * which is why it used to sit in the wider left column, and even
           * there it overflowed by 12 px whenever the detector was calibrated.
           * Splitting it is what makes the move possible AND fixes that.
           *
           * THREE fields now, not two — the label came back. It was dropped
           * because at 8 px per character the row wanted 168 px of a 148 px
           * cell; measured, "Vph:1.951V" is 70 px rather than 80 and a bare
           * "d:" is 10 rather than 16, so the row has 20 px it was never
           * credited with. Font 2 is proportional; counting characters
           * overstates it by about a fifth, and that error is what cost this
           * label in the first place.
           *
           * The paddings tile the row exactly, so no fill erases a neighbour:
           *     Vph    TFT_S(73) = 73 px   168..241   ("Vph:1.951V"  70)
           *     "dp:"  TFT_S(18) = 18 px   241..259   ("dp:"         17)
           *     phase  TFT_S(55) = 55 px   259..314   ("+1030ns"     51)
           * 73 + 18 + 55 = 146 = TFT_COL_R..314, the alignment line Vdd, qErr
           * and the OCXO current all sit on.
           *
           * The value's pad is sized for a FOUR-digit phase, which is what the
           * detector's unambiguous range allows and what this field was sized
           * for when it was one cell. A five-digit reading would be 59 px and
           * would overrun the label — if LC ever calibrates a range that wide,
           * this pad and the label's have to be re-cut, not left to find out.
           *
           * Vph's pad is its own width plus 3, which is what puts "d:" three
           * pixels off the "V" — Vph is fixed-width (dtostrf 5,3 spans
           * 0.000..9.999), so that gap is a constant, not today's coincidence.
           *
           * The label follows CAL, like the value: with the detector
           * uncalibrated there is no phase to label, and its own padding is
           * what erases it. */
          snprintf(s, sizeof(s), "Vph:%sV", fv);
          tft_val(13, TFT_COL_R, TFT_SENS_Y, TFT_S(73), TFT_COL_VALUE, s);
          tft_val(22, TFT_COL_R + TFT_S(73), TFT_SENS_Y,
                  TFT_S(18), TFT_COL_VALUE, cal ? "dp:" : "");
          /* No width specifier any more: the field is right-anchored, so the
           * digits end in the same place whether or not the string is padded,
           * and a fixed width would fight the variable-length decimal form. */
          snprintf(s, sizeof(s), "%s", phs);
          tft_val_r(21, TFT_COL_R + TFT_S(146), TFT_SENS_Y,
                    TFT_S(55), TFT_COL_VALUE, s);
#endif
      }
#endif /* GPSDO_LTIC — the phase row ends here */

      /* Supply rails: Vcc (the 5 V input, halved by a divider on PA0) and Vdd
       * (the MCU's own 3.3 V, from VREFINT: 1.21 V * 4096 / adc).
       *
       * Deliberately OUTSIDE the LTIC guard above. Neither rail has anything to
       * do with the TIC hardware; Vdd was only ever gated that way because it
       * happened to be written next to the phase field, and a board without a
       * TIC still has a 3.3 V rail worth watching. The two share this row's
       * right half — the left half is the phase field, which simply stays empty
       * without LTIC.
       *
       * Drawn as separate fields rather than one string, so neither shifts as
       * the other's width changes: Vcc is left-aligned in the R column, Vdd is
       * anchored to the right screen edge (TR_DATUM), same as the LMT clock. */
      {
          static char fv[8];
          float vdd = (c->avg_vdd_adc > 0)
                    ? (float)((1.21 * 4096.0) / (double)c->avg_vdd_adc) : 0.0f;
#if defined(GPSDO_TFT_ILI9488)
  #ifdef GPSDO_VCC
          /* Same conversion as the telemetry line: the divider halves the rail
           * and the ADC reference is the nominal 3.3 V. Vdd beside it is derived
           * from VREFINT and is the honest figure for that reference — if this
           * ever has to be a measurement rather than an indication, scale by the
           * measured Vdd instead of the nominal and the two will stop disagreeing
           * by ~0.5%. */
          if (c->avg_vcc_adc > 0) {
              /* Three decimals, like Vctl and the OCXO voltage — the divider
               * halves the rail, so the ADC's own LSB is worth ~1.6 mV at the
               * input and the third digit is carrying real information rather
               * than dressing up noise. */
              static char fc[10];
              dtostrf((double)c->avg_vcc_adc / 4096.0 * 3.3 * 2.0, 5, 3, fc);
              snprintf(s, sizeof(s), "Vcc: %s V", fc);
          } else {
              snprintf(s, sizeof(s), "Vcc: ---");
          }
          tft_val(18, TFT_COL_R, TFT_SENS_Y + TFT_ROW_H,
                  TFT_S(75), TFT_COL_VALUE, s);
  #endif
          /* Vdd at full precision. It used to drop to 1 decimal whenever qErr
           * shared the row — that was the only reason — and qErr has moved up to
           * the Alt row. Vcc's field ends at 364 and this padding starts at 369,
           * so the two background fills never meet. */
          dtostrf(vdd, 4, 2, fv);
          snprintf(s, sizeof(s), "Vdd: %s V", fv);
          tft_val_r(15, TFT_W - TFT_S(6), TFT_SENS_Y + TFT_ROW_H,
                    TFT_S(66), TFT_COL_VALUE, s);
#else
          /* The two supply rails share this row, which is the arrangement the
           * 480 uses. qErr has moved up to the Alt row, and that is what made
           * the space: with it gone, Vdd no longer has to shrink to one decimal
           * to stay clear, so both rails read at full precision.
           *
           * The arithmetic, on MEASURED glyph widths rather than 8 px per
           * character — font 2 is proportional and counting characters
           * overstates it by about a fifth:
           *     "Vcc:4.920V"  70 px   168..240   (pad 72)
           *     "Vdd:3.29V"   62 px   240..314   (pad 74, right-anchored)
           * 72 + 74 = 146 = TFT_COL_R..314, so the two fills tile the row
           * exactly. Neither carries a space after its colon — that space is
           * what the third decimal below is paid for with.
           *
           * Vcc cannot outgrow its field: the divider halves the rail and the
           * ADC reference is 3.3 V, so the reading saturates at 6.6 V and the
           * integer part is always one digit. */
  #ifdef GPSDO_VCC
          if (c->avg_vcc_adc > 0) {
              /* Three decimals, the same as the 480 and as Vctl. This used to
               * be two because the third digit was reckoned to cost 8 px the
               * row did not have; measured, it costs 8 px and the row has 10.
               * The digit is worth having: the divider halves the rail, so one
               * ADC LSB is ~1.6 mV at the input and the third decimal is
               * carrying real information rather than dressing up noise. */
              static char fc[10];
              dtostrf((double)c->avg_vcc_adc / 4096.0 * 3.3 * 2.0, 5, 3, fc);
              snprintf(s, sizeof(s), "Vcc:%sV", fc);
          } else {
              snprintf(s, sizeof(s), "Vcc:---");
          }
          tft_val(18, TFT_COL_R, TFT_SENS_Y + TFT_ROW_H, TFT_S(72), TFT_COL_VALUE, s);
  #endif
          dtostrf(vdd, 4, 2, fv);
          snprintf(s, sizeof(s), "Vdd:%sV", fv);
          tft_val_r(15, TFT_W - TFT_S(6), TFT_SENS_Y + TFT_ROW_H,
                    TFT_S(74), TFT_COL_VALUE, s);
#endif
      }

      /* ---- push the data sprite if any cell changed this cycle ----
       * 1-bit pushSprite paints every pixel (bit=1 → bitmap_fg=white, bit=0 →
       * bitmap_bg=black), so the whole sprite region is rewritten on the panel.
       * To avoid erase-then-draw flicker on the frame, the frame lines that
       * pass through the data region are drawn ON the sprite (in white) before
       * the push, so frame + text go out together in one atomic transfer.
       * Separators above/below the sprite (freq sep y=58, status sep y=210)
       * are just outside the sprite top/bottom edges and are never touched. */
      if (s_data_sprite_ok && s_data_dirty) {
          /* Draw frame segments on the sprite (sprite-local Y = screen Y − top).
           * Lines are drawn in white (non-zero → bit 1) so they show as a white
           * frame on the panel — flicker-free, because frame + text go out in
           * one atomic push. Side rails run the full sprite height; the sensor
           * separator crosses horizontally. The freq/status separators are just
           * outside the sprite top/bottom and are never touched. */
          s_data_sprite.drawFastVLine(0,         0, DATA_SPR_H, TFT_WHITE); /* left rail  */
          s_data_sprite.drawFastVLine(TFT_W - 1, 0, DATA_SPR_H, TFT_WHITE); /* right rail */
#if defined(GPSDO_TFT_ILI9488)
          /* Centre divider: 480 only — at 320 the columns reach the middle and
           * the line would cut through the text. */
          s_data_sprite.drawFastVLine(TFT_W/2,   0, DATA_SPR_H, TFT_WHITE);
#endif
          int grid_sep_local = TFT_SY(168) - DATA_SPR_Y;  /* sensor separator */
          s_data_sprite.drawFastHLine(0, grid_sep_local, TFT_W, TFT_WHITE);
          s_data_sprite.pushSprite(0, DATA_SPR_Y);
          s_data_dirty = false;
      }

      /* ---- status bar (full redraw only on state change) ---- */
      {
          /* WHAT THIS BAR IS ALLOWED TO CLAIM.
           *
           * It used to read: a position fix present and not in holdover
           * therefore "DISCIPLINED  FIX OK", in lock green. That is a
           * statement about the GPS receiver wearing the colours of a
           * statement about the loop. A board warming up, a board running CT
           * with its output being deliberately swept, and a board thirty
           * seconds into acquisition with microseconds of phase error all
           * showed the same green bar as one that had been inside a
           * nanosecond for an hour. The single most prominent thing on the
           * screen was the one thing that could not be wrong, and was.
           *
           * It now asks tft_loop_locked() — the same verdict that colours the
           * frequency digits directly above it, with thresholds that were
           * measured rather than guessed. The band and the digits therefore
           * cannot disagree: green here means green there, by construction.
           *
           * BAD NEWS TRAVELS FASTER THAN GOOD, BUT NEITHER TRAVELS INSTANTLY.
           * That verdict is a one-second thing and it can flicker: the
           * stale-echo guard sits on a 0.1 Hz grid, so a single count of
           * wobble drops it for one sample. The digits live with that because
           * a character changing colour is cheap; repainting the whole
           * coloured band is not, and a band alternating between green and
           * amber is worse than either colour alone.
           *
           * So both directions wait, asymmetrically. Believing a LOSS takes
           * two consecutive samples, which is enough to ignore the one-sample
           * grid wobble the 0.15 Hz threshold was widened for and still shows
           * a real loss of discipline within two seconds. Believing a GAIN
           * takes five, because a bar that has just gone green and might go
           * amber again is worth nothing to anybody. Instant on the bad news
           * was tried first and is wrong for the same reason the digits needed
           * the wider threshold: one count of jitter is not a fault. */
          #define STATUS_LOCK_DWELL   5u
          #define STATUS_UNLOCK_DWELL 2u
          static uint8_t s_lock_run   = 0;
          static uint8_t s_unlock_run = 0;
          static bool    s_bar_locked = false;
          if (tft_loop_locked(f, c)) {
              s_unlock_run = 0;
              if (s_lock_run < STATUS_LOCK_DWELL) s_lock_run++;
              if (s_lock_run >= STATUS_LOCK_DWELL) s_bar_locked = true;
          } else {
              s_lock_run = 0;
              if (s_unlock_run < STATUS_UNLOCK_DWELL) s_unlock_run++;
              if (s_unlock_run >= STATUS_UNLOCK_DWELL) s_bar_locked = false;
          }

          /* States, in the order they outrank each other:
           *   3 auto holdover    the fix was lost; nothing else matters
           *   2 manual holdover  the operator froze it; likewise
           *   0 no fix           there is nothing to discipline against
           *   4 warm-up          the oscillator is not ready to be judged
           *   5 calibrating      C, CT or LC is deliberately moving the output
           *   6 acquiring        fix good, loop not converged
           *   1 disciplined      fix good, loop converged                     */
          uint8_t st;
          if      (c->holdover_mode && c->holdover_auto) st = 3;
          else if (c->holdover_mode)                     st = 2;
          else if (!g->pos_valid)                        st = 0;
          else if (g_warmup_active)                      st = 4;
          else if (g_calib_active)                       st = 5;
          else if (s_bar_locked)                         st = 1;
          else                                           st = 6;

          /* A survey-in that outlived our monitor window is still running inside
           * the receiver, and nothing else on screen would say so. It rides on
           * the status text rather than owning a slot of its own: this bar
           * repaints its entire background before drawing, so an extra word
           * costs nothing and cannot be clipped by a neighbour's padding — which
           * is precisely what defeated it as a separate header field.
           *
           * g_svin_background already means the right thing: set at the survey
           * timeout, and only if the receiver was actually replying, then
           * cleared the moment Time Mode arrives. */
          const bool svin = g_svin_background;

          /* The survey state must be part of the redraw key. Keyed on `st`
           * alone, the bar would hold its old text until the fix state happened
           * to change — which, once disciplined, could be hours. */
          static uint8_t prev_key = 0xFF;
          const uint8_t key = (uint8_t)(st | (svin ? 0x10u : 0u));
          if (key != prev_key) {
              prev_key = key;
              uint16_t bg; const char *base;
              switch (st) {
                  case 1:  bg = TFT_COL_LOCK;  base = "DISCIPLINED  FIX OK";   break;
                  case 2:  bg = TFT_COL_HOLD;  base = "HOLDOVER (manual)";     break;
                  case 3:  bg = TFT_COL_ALERT; base = "HOLDOVER (fix lost)";   break;
                  case 4:  bg = TFT_COL_HOLD;  base = "OCXO WARMUP";           break;
                  case 5:  bg = TFT_COL_HOLD;  base = "CALIBRATING";           break;
                  /* Amber, not green: the fix is good and the loop is working,
                   * but it has not arrived. The countdown or the phase figure
                   * above says how far along it is; this says which half of
                   * the story you are in. */
                  case 6:  bg = TFT_COL_HOLD;  base = "ACQUIRING  FIX OK";     break;
                  default: bg = TFT_COL_ALERT; base = "WAITING FOR GPS FIX";   break;
              }
              /* Full word on the 480, abbreviated on the 320. The longest line
               * plus " SURVEY" measures ~365 px of the 470 available in
               * FreeSansBold12pt, but ~338 px of only 312 in font 4. */
#if defined(GPSDO_TFT_ILI9488)
              static const char SVIN_SUFFIX[] = " SURVEY";
#else
              static const char SVIN_SUFFIX[] = " SV";
#endif
              char txt[40];
              snprintf(txt, sizeof(txt), "%s%s", base, svin ? SVIN_SUFFIX : "");
              /* Fill the whole band from the separator to the screen bottom so
               * no dead colour strip is left below the text (the old fixed
               * TFT_SY(36) height left a gap on the taller 480×320 panel). */
              s_tft.fillRect(0, TFT_STATUS_Y, TFT_W, TFT_H - TFT_STATUS_Y, bg);
              TFT_FONT_STATUS(s_tft);
              s_tft.setTextDatum(MC_DATUM);
              s_tft.setTextColor(TFT_BLACK, bg);
              s_tft.setTextPadding(0);
              /* Vertical placement in the band. MC_DATUM centres the font's
               * glyph BOX, but these labels are all-caps — so the ~4 px of
               * descender space at the bottom of the box is entirely empty
               * while the caps butt up near the top, and the visible ink ends
               * up sitting high in the bar. Nudging down 2 px centres what the
               * eye actually sees. There is room: with no descenders the ink
               * stops ~3 px short of the screen edge even after the nudge.
               * 480×320 is left as-is — verified good on-panel. */
#if defined(GPSDO_TFT_ILI9488)
              #define STATUS_TEXT_NUDGE 0
#else
              #define STATUS_TEXT_NUDGE 2
#endif
              s_tft.drawString(txt, TFT_W/2,
                               (TFT_STATUS_Y + TFT_H) / 2 + STATUS_TEXT_NUDGE);
              s_tft.setTextDatum(TL_DATUM);
          }
      }
  }
#endif /* GPSDO_TFT */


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
            s_oled.drawString(1, 7, "jmnlabs+AI");   /* 10 ch, fits 16 col */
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

#ifdef GPSDO_TFT
    /* TFT on exclusive SPI1 — no mutex needed, init directly */
    tft_init();
#endif


#ifdef GPSDO_TFT
    /* All detection done — play the boot splash with the real hardware
     * checklist, then draw the operating-screen layout. */
    if (s_tft_ok) {
        bool oled_ok = false;
        bool aht_ok = false, bmp_ok = false, bme_ok = false,
             ina_ok = false, ocxo_temp_ok = false;
#ifdef GPSDO_OLED
        oled_ok = s_oled_ok;
#endif
#ifdef GPSDO_AHT10
        aht_ok = gpsdo_hw_is_present(GPSDO_HW_AHT);
#endif
#ifdef GPSDO_BMP280_I2C
        bmp_ok = gpsdo_hw_is_present(GPSDO_HW_BMP280);
#endif
#ifdef GPSDO_INA219
        ina_ok = gpsdo_hw_is_present(GPSDO_HW_INA219);
#endif
#ifdef GPSDO_BME280_I2C
        bme_ok = gpsdo_hw_is_present(GPSDO_HW_BME280);
#endif
#ifdef GPSDO_OCXO_TEMP
        ocxo_temp_ok = gpsdo_hw_is_present(GPSDO_HW_OCXO_TEMP);
#endif
        tft_splash(oled_ok,
                   aht_ok, bmp_ok, bme_ok, ina_ok, ocxo_temp_ok);
        tft_draw_layout();
    }
#endif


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
                    print_human_report(&snap_g, &snap_f, &snap_c, &snap_u);
            }
        }

        /* ==============================================================
         * OLED update
         * ============================================================== */
#ifdef GPSDO_OLED
        if (s_oled_ok && xSemaphoreTake(xWireMutex, pdMS_TO_TICKS(30)) == pdTRUE) {
            char line[18];

            /* ---- Page switch ---- */
            if (++oled_page_counter >= OLED_PAGE_SWITCH_SECS) {
                oled_page_counter = 0;
                oled_page         = oled_page ^ 1u;   /* toggle 0↔1 */
                /* Invalidate rows 2–6 so they redraw for the new page */
                oled_invalidate_rows(2, 6);
            }

            /* ---- Row 0: version splash (2 s) then LMT clock + day ----
             * Splash: firmware version shown for 4500 ms after init.
             * Normal: "LMT:hh:mm:ss DAY" — local time + 3-letter day name (16 chars).
             * Format: "LMT:" (4) + "hh:mm:ss" (8) + " " (1) + "DAY" (3) = 16. */
            if (!oled_splash_done) {
                if ((millis() - oled_splash_ms) >= 4500UL) {
                    oled_splash_done = true;
                    /* The splash used draw2x2String (a 2x tile-doubled font)
                     * for the big GPSDO across rows 0-1, plus rows 3/5/7.
                     * clear() alone sometimes leaves tile remnants, so:
                     *   1. restore the normal 8x8 font (undo 2x2 state),
                     *   2. clear the whole panel,
                     *   3. blank every one of the 8 text rows explicitly,
                     *   4. invalidate the full row cache so the operating
                     *      screen redraws each row from scratch. */
                    if (xSemaphoreTake(xWireMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                        s_oled.setFont(u8x8_font_chroma48medium8_r);
                        s_oled.clear();
                        for (uint8_t r = 0; r < 8; r++) {
                            s_oled.setCursor(0, r);
                            s_oled.print("                ");  /* 16 spaces */
                        }
                        xSemaphoreGive(xWireMutex);
                    }
                    memset(oled_prev, 0, sizeof(oled_prev));
                }
                /* Still showing splash — don't touch row 0 */
            } else {
                /* LMT clock — computed every second */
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

                if (gpsdo_control_stage() == GPSDO_CONTROL_DISCIPLINE) {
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

                const char *state = control_status_short_text(&snap_c);
                size_t slen = strlen(state);
                if (slen > 6) slen = 6;
                memcpy(&phase_line[10], state, slen);

                oled_set_line(7, phase_line);
            }

            xSemaphoreGive(xWireMutex);
        }
#endif /* GPSDO_OLED */

        /* ==============================================================
         * TFT 240x320 update (SPI1 — exclusive bus, no mutex)
         * ============================================================== */
#ifdef GPSDO_TFT
        if (s_tft_ok)
            tft_update(&snap_g, &snap_f, &snap_c, &snap_u,
                        gpsdo_sensor_aht_available(),
                        gpsdo_sensor_bmp280_available(),
                        gpsdo_sensor_bme280_available(),
                        gpsdo_sensor_ina219_available(),
                        gpsdo_sensor_ocxo_temp_available());
#endif


    } /* for(;;) */
}
