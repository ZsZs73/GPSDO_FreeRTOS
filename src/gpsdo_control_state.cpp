#include "gpsdo_control_state.h"

#include "gpsdo_state.h"
#include "gpsdo_algorithms.h"
#include "gpsdo_hw_cal.h"
#include "gpsdo_gps.h"
#include <Arduino.h>
#include <math.h>

gpsdo_control_stage_t gpsdo_control_stage(void)
{
    if (g_warmup_active)
        return GPSDO_CONTROL_WARMUP;

    if (g_calib_active)
        return GPSDO_CONTROL_CALIBRATION;

    if (xSysEvents != NULL) {
        const EventBits_t ev = xEventGroupGetBits(xSysEvents);

        EventBits_t calib_bits = EVT_NEED_LTIC_CAL;
#if defined(EVT_NEED_CT)
        calib_bits |= EVT_NEED_CT;
#elif defined(EVT_NEED_TUNE)
        calib_bits |= EVT_NEED_TUNE;
#else
#error "No CT/tune calibration event bit is defined"
#endif

        if (ev & calib_bits)
            return GPSDO_CONTROL_CALIBRATION;
    }

    if (gCtrl.holdover_mode)
        return GPSDO_CONTROL_HOLDOVER;

    if (!gGps.pos_valid)
        return GPSDO_CONTROL_WAIT_GPS;

    {
        const uint32_t last_pps_ms = gUpPpsMs;
        const bool pps_recent =
            (last_pps_ms != 0u) &&
            ((uint32_t)(millis() - last_pps_ms) < PPS_LOST_TIMEOUT_MS);

        if (!pps_recent)
            return GPSDO_CONTROL_WAIT_PPS;
    }

    /* Calibration is a prerequisite for discipline, but GPS/PPS are checked
     * first because automatic CT/LC cannot run without that reference. */
    if (g_pps_timing_transition)
        return GPSDO_CONTROL_WAIT_FREQ;

    if (!hw_cal_k_valid())
        return GPSDO_CONTROL_CALIBRATION;

#ifdef GPSDO_LTIC
    if (gCtrl.active_algo >= 11u && gCtrl.active_algo <= 13u &&
        !hw_cal_ltic_valid())
        return GPSDO_CONTROL_CALIBRATION;
#endif

    if (!gFreqSnap.full100)
        return GPSDO_CONTROL_WAIT_FREQ;

    return GPSDO_CONTROL_DISCIPLINE;
}


/* Generic lock quality.
 *
 * FLCK: the shared 100 s frequency estimate is within +/-0.02 Hz of nominal.
 * PLCK: FLCK plus valid, corrected LTIC phase within +/-100 ns,
 *       for Algorithms 11-13 only.
 *
 * No algorithm-private ARM/PLL/LOCK flag participates here. */
gpsdo_lock_state_t gpsdo_control_lock_update(gpsdo_control_stage_t stage,
                                             uint8_t active_algo,
                                             bool full100, double avg100,
                                             bool phase_valid, double phase_ns)
{
    /* Generic, persistent lock-quality state machine.
     *
     * Promotion is deliberately slower than demotion:
     *
     *   ACQ  -> FLCK : |100 s freq error| <= 0.02 Hz continuously for 30 s
     *   FLCK -> PLCK : |phase| <= 100 ns continuously for 30 s
     *
     *   FLCK -> ACQ  : |100 s freq error| > 0.03 Hz continuously for 5 s
     *   PLCK -> FLCK : |phase| > 150 ns (or phase unavailable) for 5 s
     *   PLCK -> ACQ  : frequency-loss rule above has priority
     *
     * Qualification starts only after DISCIPLINE is entered. WAIT_FREQ merely
     * proves that enough history exists to start control; it does not count
     * toward FLCK qualification.
     *
     * No algorithm-private ARM/PLL/LOCK state participates here. */
    static gpsdo_lock_state_t state = GPSDO_LOCK_ACQ;

    static uint32_t freq_good_since_ms  = 0u;
    static uint32_t freq_bad_since_ms   = 0u;
    static uint32_t phase_good_since_ms = 0u;
    static uint32_t phase_bad_since_ms  = 0u;

    const uint32_t now = millis();

    /* Leaving active discipline invalidates every qualification timer and
     * guarantees that the next entry begins visibly in ACQ. */
    if (stage != GPSDO_CONTROL_DISCIPLINE) {
        state = GPSDO_LOCK_ACQ;
        freq_good_since_ms = 0u;
        freq_bad_since_ms = 0u;
        phase_good_since_ms = 0u;
        phase_bad_since_ms = 0u;
        return state;
    }

    /* DISCIPLINE is not expected before full100, but keep the classifier
     * defensive so a future control-state change cannot create a false FLCK. */
    bool freq_good_enter = false;
    bool freq_bad_leave  = true;

    if (full100 && isfinite(avg100)) {
        const double ferr = fabs(avg100 - (double)BASE_FREQ);
        freq_good_enter = (ferr <= 0.02);
        freq_bad_leave  = (ferr > 0.03);
    }

    bool phase_capable = false;
#ifdef GPSDO_LTIC
    phase_capable = active_algo >= 11u && active_algo <= 13u;
#else
    (void)active_algo;
#endif

    /* Frequency-only operation cannot inherit PLCK from a phase algorithm.
     * Keep frequency qualification and its loss timer intact. */
    if (!phase_capable) {
        if (state == GPSDO_LOCK_PLCK)
            state = GPSDO_LOCK_FLCK;
        phase_good_since_ms = 0u;
        phase_bad_since_ms = 0u;
    }

    const bool phase_ok = phase_capable && phase_valid && isfinite(phase_ns);
    const double aphase = fabs(phase_ns);
    const bool phase_good_enter = phase_ok && aphase <= 100.0;
    const bool phase_bad_leave = !phase_ok || aphase > 150.0;

    switch (state) {
    case GPSDO_LOCK_ACQ:
        freq_bad_since_ms = 0u;
        phase_good_since_ms = 0u;
        phase_bad_since_ms = 0u;

        if (freq_good_enter) {
            if (freq_good_since_ms == 0u)
                freq_good_since_ms = now;

            if ((uint32_t)(now - freq_good_since_ms) >= 30000u) {
                state = GPSDO_LOCK_FLCK;
                freq_good_since_ms = 0u;
            }
        } else {
            freq_good_since_ms = 0u;
        }
        break;

    case GPSDO_LOCK_FLCK:
        freq_good_since_ms = 0u;

        /* FLCK -> ACQ: sustained frequency loss. */
        if (freq_bad_leave) {
            if (freq_bad_since_ms == 0u)
                freq_bad_since_ms = now;

            if ((uint32_t)(now - freq_bad_since_ms) >= 5000u) {
                state = GPSDO_LOCK_ACQ;
                freq_bad_since_ms = 0u;
                phase_good_since_ms = 0u;
                phase_bad_since_ms = 0u;
                break;
            }
        } else {
            freq_bad_since_ms = 0u;
        }

        /* FLCK -> PLCK: sustained phase qualification. */
        if (phase_good_enter) {
            if (phase_good_since_ms == 0u)
                phase_good_since_ms = now;

            if ((uint32_t)(now - phase_good_since_ms) >= 30000u) {
                state = GPSDO_LOCK_PLCK;
                phase_good_since_ms = 0u;
                phase_bad_since_ms = 0u;
            }
        } else {
            phase_good_since_ms = 0u;
        }
        break;

    case GPSDO_LOCK_PLCK:
    default:
        freq_good_since_ms = 0u;
        phase_good_since_ms = 0u;

        /* PLCK -> ACQ: frequency loss has priority. */
        if (freq_bad_leave) {
            if (freq_bad_since_ms == 0u)
                freq_bad_since_ms = now;

            if ((uint32_t)(now - freq_bad_since_ms) >= 5000u) {
                state = GPSDO_LOCK_ACQ;
                freq_bad_since_ms = 0u;
                phase_bad_since_ms = 0u;
                break;
            }
        } else {
            freq_bad_since_ms = 0u;
        }

        /* PLCK -> FLCK: phase outside the wider leave window, or no longer
         * trustworthy/available, for 5 continuous seconds. */
        if (phase_bad_leave) {
            if (phase_bad_since_ms == 0u)
                phase_bad_since_ms = now;

            if ((uint32_t)(now - phase_bad_since_ms) >= 5000u) {
                state = GPSDO_LOCK_FLCK;
                phase_bad_since_ms = 0u;
            }
        } else {
            phase_bad_since_ms = 0u;
        }
        break;
    }

    return state;
}

bool gpsdo_control_algorithm_active(void)
{
    return gpsdo_control_stage() == GPSDO_CONTROL_DISCIPLINE;
}
