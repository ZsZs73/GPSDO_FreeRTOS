/**
 * gpsdo_freq.cpp — vFreqRelayTask — frequency measurement processing
 *
 * Part of GPSDO FreeRTOS
 * Author:   J. M. Niewiński
 * GitHub:   https://github.com/jmnlabs/GPSDO_FreeRTOS
 * Based on: GPSDO v0.06c by André Balsa
 * AI:       Claude Opus 5 (Anthropic), GLM-5.3 Max (Z.ai), Qwen3.8-Max
 *
 *
 * Highest-priority task.  Woken by the TIM2 CH3 capture ISR via xPpsQueue.
 * Processes PPS events: updates a 20000-sample ring buffer, maintains
 * cumulative sums for 10/100/1000/10000 s averages, and publishes the
 * compact FreqSnap_t display snapshot under xFreqMutex.
 */

#include "gpsdo_config.h"
#include "gpsdo_state.h"
#include "gpsdo_gps.h"
#include <string.h>

/* -----------------------------------------------------------------------
 * flush_ring_buffers — reset all frequency counting state
 * Must be called with xFreqMutex held.
 * ----------------------------------------------------------------------- */
static void flush_ring_buffers_locked(FreqData_t *f)
{
    f->prevfcount64       = 0;
    f->previousfcount     = 0;
    f->buf_newest         = 0;
    f->cumul10            = 0;
    f->cumul100           = 0;
    f->cumul1000          = 0;
    f->cumul10000         = 0;
    f->cumul20000         = 0;
    f->full10             = false;
    f->full100            = false;
    f->full1000           = false;
    f->full10000          = false;
    f->full20000          = false;
    f->avg10              = 0.0;
    f->avg100             = 0.0;
    f->avg1000            = 0.0;
    f->avg10000           = 0.0;
    f->avg20000           = 0.0;
    f->ppscount           = 0;
    f->flush_requested    = false;
    f->must_adjust        = false;
    memset(f->circbuf, 0, sizeof(f->circbuf));
}

/* -----------------------------------------------------------------------
 * log_freq_offset — update ring buffer and cumulative sums
 * Must be called with xFreqMutex held.
 * ----------------------------------------------------------------------- */
static void log_freq_offset(FreqData_t *f)
{
    const int8_t  new_offset = f->instant_offset;
    const uint32_t idx       = f->buf_newest;

    int8_t old_20k = f->full20000 ? f->circbuf[idx] : 0;

    f->circbuf[idx] = new_offset;

    f->cumul10    += new_offset;
    f->cumul100   += new_offset;
    f->cumul1000  += new_offset;
    f->cumul10000 += new_offset;
    f->cumul20000 += new_offset;

    if (f->full10) {
        uint32_t i = (idx >= 10) ? (idx - 10) : (idx - 10 + CIRCBUF_SIZE);
        f->cumul10 -= f->circbuf[i];
    }
    if (f->full100) {
        uint32_t i = (idx >= 100) ? (idx - 100) : (idx - 100 + CIRCBUF_SIZE);
        f->cumul100 -= f->circbuf[i];
    }
    if (f->full1000) {
        uint32_t i = (idx >= 1000) ? (idx - 1000) : (idx - 1000 + CIRCBUF_SIZE);
        f->cumul1000 -= f->circbuf[i];
    }
    if (f->full10000) {
        uint32_t i = (idx >= 10000) ? (idx - 10000) : (idx - 10000 + CIRCBUF_SIZE);
        f->cumul10000 -= f->circbuf[i];
    }
    if (f->full20000) {
        f->cumul20000 -= old_20k;
    }

    f->buf_newest++;

    if (f->buf_newest == 10)    f->full10    = true;
    if (f->buf_newest == 100)   f->full100   = true;
    if (f->buf_newest == 1000)  f->full1000  = true;
    if (f->buf_newest == 10000) f->full10000 = true;
    if (f->buf_newest >= CIRCBUF_SIZE) {
        f->full20000  = true;
        f->buf_newest = 0;
    }
}

/* -----------------------------------------------------------------------
 * update_snap — copy display-relevant fields to FreqSnap_t
 * Must be called with xFreqMutex held.
 * This is ~80 bytes, safe to copy from any task stack.
 * ----------------------------------------------------------------------- */
static void update_snap(const FreqData_t *f)
{
    gFreqSnap.fcount64    = f->fcount64;
    gFreqSnap.calcfreq64  = f->calcfreq64;
    gFreqSnap.calcfreqint = f->calcfreqint;
    gFreqSnap.avg10       = f->avg10;
    gFreqSnap.avg100      = f->avg100;
    gFreqSnap.avg1000     = f->avg1000;
    gFreqSnap.avg10000    = f->avg10000;
    gFreqSnap.avg20000    = f->avg20000;
    gFreqSnap.full10      = f->full10;
    gFreqSnap.full100     = f->full100;
    gFreqSnap.full1000    = f->full1000;
    gFreqSnap.full10000   = f->full10000;
    gFreqSnap.full20000   = f->full20000;
    gFreqSnap.ppscount    = f->ppscount;
}

/* -----------------------------------------------------------------------
 * gpsdo_calc_averages — exposed to ControlTask
 * Must be called with xFreqMutex held.
 * ----------------------------------------------------------------------- */
void gpsdo_calc_averages(FreqData_t *f)
{
    if (f->full10)    f->avg10    = (double)BASE_FREQ + (double)f->cumul10    / 10.0;
    if (f->full100)   f->avg100   = (double)BASE_FREQ + (double)f->cumul100   / 100.0;
    if (f->full1000)  f->avg1000  = (double)BASE_FREQ + (double)f->cumul1000  / 1000.0;
    if (f->full10000) f->avg10000 = (double)BASE_FREQ + (double)f->cumul10000 / 10000.0;
    if (f->full20000) f->avg20000 = (double)BASE_FREQ + (double)f->cumul20000 / 20000.0;
}

/* -----------------------------------------------------------------------
 * vFreqRelayTask
 * ----------------------------------------------------------------------- */
#ifdef GPSDO_LTIC
extern bool ltic_edge_sync(void);
extern void ltic_read_fast(bool synced);
#endif

void vFreqRelayTask(void *pvParameters)
{
    (void)pvParameters;
    PpsEvent_t evt;
    bool transition_flushed = false;

    for (;;)
    {
#ifdef GPSDO_LTIC
        const bool ltic_synced = ltic_edge_sync();
#endif

        ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2000));

#ifdef GPSDO_LTIC
        /* Convert this pulse's detector acquisition into the published value.
         * The Kaashoek ramp on C13 charges during the FF pulse (width = phase,
         * ≤ ~2 µs) and its peak then holds under ~1 ms before the ~25 ms
         * leakage decay pulls it down (confirmed on Marek's scope). The old
         * path read it from vSensorTask, whose loop ends in vTaskDelay(2000) —
         * so the sample landed up to 2 s late, always on the fully-discharged
         * cap (~0.065 V regardless of phase). This task wakes straight from
         * the PPS ISR, so a short settle here lands squarely on the peak.
         * The end of the pulse is at most ~2 µs after the edge and the peak
         * holds ~1 ms, so a ~300 µs settle catches the top for any phase. */
        {
            ltic_read_fast(ltic_synced);
        }
#endif

        /* Drain all events posted while we were computing */
        while (xQueueReceive(xPpsQueue, &evt, 0) == pdTRUE)
        {
            if (xSemaphoreTake(xFreqMutex, pdMS_TO_TICKS(5)) != pdTRUE)
                continue;

            FreqData_t *f = &gFreq;

            const bool transition = g_pps_timing_transition;
            if (transition && (!transition_flushed || f->flush_requested)) {
                // Clear averages, but retain the raw TIM2 count and wrap
                // history so discarded intervals do not break edge tracking.
                const uint64_t previous64 = f->prevfcount64;
                const uint32_t previous32 = f->previousfcount;
                flush_ring_buffers_locked(f);
                f->prevfcount64 = previous64;
                f->previousfcount = previous32;
                f->calcfreq64 = 0;
                f->calcfreqint = 0;
                transition_flushed = true;
                update_snap(f);
            } else if (!transition) {
                transition_flushed = false;
            }

            if (f->flush_requested) {
                flush_ring_buffers_locked(f);
                update_snap(f);
                xSemaphoreGive(xFreqMutex);
                continue;
            }

            f->lsfcount = evt.ccr_value;

            /* Track TIM2 32-bit overflow */
            if (f->lsfcount < f->previousfcount) {
                f->tim2_overflow_cnt++;
                /* If overflow ISR did not fire, this is an error — tolerate */
            }

            f->fcount64 = ((uint64_t)f->tim2_overflow_cnt << 32) | f->lsfcount;

            if (f->fcount64 > f->prevfcount64) {
                uint64_t diff = f->fcount64 - f->prevfcount64;
                if (diff > FREQ_LOWER && diff < FREQ_UPPER && transition) {
                    // The edge is still useful for uptime and the settling
                    // guard, but its count must never enter an average.
                    uptime_tick_pps();
                    update_snap(f);
                } else if (diff > FREQ_LOWER && diff < FREQ_UPPER) {
                    f->calcfreq64     = diff;
                    f->calcfreqint    = (uint32_t)diff;
                    f->instant_offset = (int16_t)((int64_t)diff - (int64_t)BASE_FREQ);
                    log_freq_offset(f);
                    f->ppscount++;
                    f->must_adjust = true;

                    /* The clock advances HERE, on the same validated pulse
                     * that will trigger the report — not on a free-running
                     * timer that the report then samples asynchronously. See
                     * Uptime_t in gpsdo_state.h. Cheap enough to run inside
                     * the frequency mutex: two stores and, once every 1024 s,
                     * a subtract and a divide. */
                    uptime_tick_pps();

                    /* Recompute averages every PPS — fast integer math only */
                    gpsdo_calc_averages(f);

                    /* Update display snapshot while still holding mutex */
                    update_snap(f);
                }
                f->prevfcount64 = f->fcount64;
            }
            f->previousfcount = f->lsfcount;

            xSemaphoreGive(xFreqMutex);

            /* Notify DisplayTask — data is ready, no need to wait for 1100ms timeout */
            if (xDisplayTask != NULL)
                xTaskNotifyGive(xDisplayTask);
        }
    }
}
