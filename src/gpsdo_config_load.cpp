/*
 * gpsdo_config_load.cpp
 *
 * Common boot configuration + concise, human-readable diagnostics.
 * Algorithm-private configuration is deliberately loaded on demand.
 */

#include "gpsdo_config_load.h"

#include "gpsdo_config.h"
#include "gpsdo_state.h"
#include "gpsdo_flash_ring.h"
#include "gpsdo_live_store.h"
#include "gpsdo_settings_store.h"
#include "gpsdo_hw_cal.h"
#include "gpsdo_algorithms.h"
#include "gpsdo_ubx_timtp.h"
#include "gpsdo_dac.h"
#include "gpsdo_log.h"

#include <stdint.h>
#include <Arduino.h>
#include <stdio.h>

/* Defined in gpsdo_cli.cpp. */
extern int16_t g_time_offset_min;

extern float    g_pressure_offset;
extern float    g_altitude_offset;
extern bool     g_show_local_time;
extern uint8_t  g_tz_mode;
extern int16_t  g_tz_manual_min;
extern char     g_tz_str[48];


static bool    s_saved_algo_valid = false;
static uint8_t s_saved_algo       = 0u;
static void log_settings_status(settings_load_status_t st, uint8_t version)
{
    switch (st) {
    case SETTINGS_LOAD_OK:
        /* Successful restore is shown by the detailed CONFIG values below. */
        break;

    case SETTINGS_LOAD_RECOVERED:
        gpsdo_log_event(GPSDO_LOG_WARN, "CONFIG",
            "Latest saved settings in flash are corrupt; recovered previous valid settings.");
        break;

    case SETTINGS_LOAD_MISSING:
        gpsdo_log_event(
            GPSDO_LOG_INFO, "CONFIG",
            "No saved settings found; using built-in defaults.");
        break;

    case SETTINGS_LOAD_CHECKSUM:
        gpsdo_log_event(
            GPSDO_LOG_WARN, "CONFIG",
            "Saved settings in flash are corrupt; using built-in defaults.");
        break;

    case SETTINGS_LOAD_VERSION:
        gpsdo_logf(
            GPSDO_LOG_WARN, "CONFIG",
            "Saved settings version %u is incompatible with this firmware; "
            "using built-in defaults.",
            (unsigned)version);
        break;

    case SETTINGS_LOAD_SIZE:
        gpsdo_log_event(
            GPSDO_LOG_WARN, "CONFIG",
            "Saved settings record has an invalid size; using built-in defaults.");
        break;

    case SETTINGS_LOAD_STORAGE:
    default:
        gpsdo_log_event(
            GPSDO_LOG_WARN, "CONFIG",
            "Settings could not be loaded because flash storage is not ready; "
            "using built-in defaults.");
        break;
    }
}

static void log_live_status(live_load_status_t st)
{
    switch (st) {
    case LIVE_LOAD_OK:
        gpsdo_logf(
            GPSDO_LOG_INFO, "CONFIG",
            "Live state: PWM %u.",
            (unsigned)gCtrl.pwm_output);
        break;

    case LIVE_LOAD_RECOVERED:
        gpsdo_logf(
            GPSDO_LOG_WARN, "CONFIG",
            "Latest saved live state in flash is corrupt; recovered previous valid live state. PWM: %u.",
            (unsigned)gCtrl.pwm_output);
        break;

    case LIVE_LOAD_MISSING:
        /* Normal on a new board. Nothing useful to say. */
        break;

    case LIVE_LOAD_CHECKSUM:
        gpsdo_log_event(
            GPSDO_LOG_WARN, "CONFIG",
            "Saved live state in flash is corrupt; starting with default live state.");
        break;

    case LIVE_LOAD_SIZE:
        gpsdo_log_event(
            GPSDO_LOG_WARN, "CONFIG",
            "Saved live-state record has an invalid size; "
            "starting with default live state.");
        break;

    case LIVE_LOAD_STORAGE:
    default:
        gpsdo_log_event(
            GPSDO_LOG_WARN, "CONFIG",
            "Live state could not be loaded because flash storage is not ready; "
            "starting with default live state.");
        break;
    }
}

void gpsdo_algo_config_load(uint8_t algo)
{
#ifdef GPSDO_LTIC
    if (algo == 11u) {
        if (!algo11_store_load())
            gpsdo_log_event(GPSDO_LOG_INFO, "ALGO",
                            "ALG11 has no valid saved configuration; using current defaults.");
        return;
    }

    if (algo == 12u) {
        if (!algo12_store_load())
            gpsdo_log_event(GPSDO_LOG_INFO, "ALGO",
                            "ALG12 has no valid saved configuration; using current defaults.");
        return;
    }
#endif

#ifdef GPSDO_LTIC
    if (algo != 13u) return;

    uint8_t version = 0u;
    kf_config_status_t st = kf_store_load_status(&version);

    switch (st) {
    case KF_CONFIG_OK:
        /* Successful restore is shown by the detailed ALG13 values below. */
        break;
    case KF_CONFIG_RECOVERED:
        gpsdo_log_event(
            GPSDO_LOG_WARN, "CONFIG",
            "Latest saved ALG13 configuration in flash is corrupt; recovered previous valid configuration.");
        break;

    case KF_CONFIG_MISSING:
        gpsdo_log_event(
            GPSDO_LOG_INFO, "CONFIG",
            "No saved ALG13 configuration found; using built-in defaults.");
        break;

    case KF_CONFIG_CHECKSUM:
        gpsdo_log_event(
            GPSDO_LOG_WARN, "CONFIG",
            "Saved ALG13 configuration in flash is corrupt; "
            "using built-in defaults.");
        break;

    case KF_CONFIG_VERSION:
        gpsdo_logf(
            GPSDO_LOG_WARN, "CONFIG",
            "Saved ALG13 configuration version %u is incompatible; "
            "using built-in defaults.",
            (unsigned)version);
        break;

    case KF_CONFIG_SIZE:
        gpsdo_log_event(
            GPSDO_LOG_WARN, "CONFIG",
            "Saved ALG13 configuration in flash is corrupt; "
            "using built-in defaults.");
        break;

    case KF_CONFIG_INVALID_KR:
        gpsdo_log_event(
            GPSDO_LOG_WARN, "CONFIG",
            "ALG13 measurement-noise setting (KR) is invalid; "
            "using built-in defaults.");
        break;

    case KF_CONFIG_INVALID_KQ:
        gpsdo_log_event(
            GPSDO_LOG_WARN, "CONFIG",
            "ALG13 process-noise setting (KQ) is invalid; "
            "using built-in defaults.");
        break;

    case KF_CONFIG_INVALID_KT:
        gpsdo_log_event(
            GPSDO_LOG_WARN, "CONFIG",
            "ALG13 estimator horizon (KT) is invalid; "
            "using built-in defaults.");
        break;

    case KF_CONFIG_INVALID_KC:
        gpsdo_log_event(
            GPSDO_LOG_WARN, "CONFIG",
            "ALG13 controller horizon (KC) is invalid; "
            "using built-in defaults.");
        break;

    case KF_CONFIG_STORAGE:
    default:
        gpsdo_log_event(
            GPSDO_LOG_WARN, "CONFIG",
            "ALG13 configuration could not be read from flash; "
            "using built-in defaults.");
        break;
    }
#else
    (void)algo;
#endif
}


bool gpsdo_algo_config_save(uint8_t algo)
{
    /*
     * Private algorithm persistence is dispatched here, symmetrically with
     * gpsdo_algo_config_load(). Algorithms whose tuning already lives in the
     * common settings record, or which own no private configuration, need no
     * action here.
     *
     * Add future private-record algorithms as new switch cases.
     */
    switch (algo) {
#ifdef GPSDO_LTIC
    case 11u:
        return algo11_store_save();
    case 12u:
        return algo12_store_save();
#endif

#ifdef GPSDO_LTIC
    case 13u:
        return kf_store_save();
#endif
    default:
        return true;
    }
}

bool gpsdo_algo_save_selection(uint8_t algo)
{
    if (!settings_save_partial(SET_ALGO))
        return false;

    s_saved_algo = algo;
    s_saved_algo_valid = true;
    return true;
}

bool gpsdo_algo_save_active(uint8_t algo)
{
    if (!gpsdo_algo_save_selection(algo))
        return false;

    return gpsdo_algo_config_save(algo);
}

bool gpsdo_algo_selection_is_saved(uint8_t algo)
{
    return s_saved_algo_valid && s_saved_algo == algo;
}

static void load_hardware_calibration(void)
{
    uint8_t version = 0u;
    hw_cal_status_t st = hw_cal_load_status(&version);

    switch (st) {
    case HW_CAL_OK:
        /* Successful restore is shown by the detailed CONFIG values below. */
        break;

    case HW_CAL_RECOVERED:
        gpsdo_log_event(
            GPSDO_LOG_WARN, "CONFIG",
            "Latest saved hardware calibration is corrupt; "
            "recovered the previous valid calibration.");
        break;

    case HW_CAL_MISSING:
        gpsdo_log_event(
            GPSDO_LOG_INFO, "CONFIG",
            "No saved hardware calibration found; run CT and LC.");
        break;

    case HW_CAL_VERSION:
        gpsdo_log_event(
            GPSDO_LOG_WARN, "CONFIG",
            "Saved hardware calibration is incompatible; run CT and LC.");
        break;

    case HW_CAL_CHECKSUM:
    case HW_CAL_SIZE:
    case HW_CAL_INVALID:
        gpsdo_log_event(
            GPSDO_LOG_WARN, "CONFIG",
            "Saved hardware calibration is invalid; run CT and LC.");
        break;

    case HW_CAL_STORAGE:
    default:
        gpsdo_log_event(
            GPSDO_LOG_WARN, "CONFIG",
            "Hardware calibration could not be loaded from flash; run CT and LC.");
        break;
    }
}

void gpsdo_config_load(void)
{
    /* Common compile-time defaults. Valid saved state overwrites these. */
    gCtrl.pwm_output  = DEFAULT_PWM_OUTPUT;
#ifdef GPSDO_LTIC
    /* Preferred appliance default. A missing/failed LC calibration is handled
     * at startup by automatic calibration and the safe Algo 0 fallback. */
    gCtrl.active_algo = 11;
#else
    gCtrl.active_algo = 0;
#endif
    g_time_offset_min = 0;

    (void)flash_ring_begin();

    uint8_t settings_version = 0u;
    settings_load_status_t settings =
        settings_recall_status(&settings_version);

    g_persist_valid =
        (settings == SETTINGS_LOAD_OK ||
         settings == SETTINGS_LOAD_RECOVERED);
    s_saved_algo_valid = (settings == SETTINGS_LOAD_OK ||
         settings == SETTINGS_LOAD_RECOVERED);
    if (s_saved_algo_valid)
        s_saved_algo = gCtrl.active_algo;
    log_settings_status(settings, settings_version);

    live_load_status_t live = live_store_begin_status();
    log_live_status(live);

    /* Board calibration is independent of common settings and live PWM. */
    load_hardware_calibration();

    /* The settings record has now established the selected algorithm. */
}

static const char *cfg_onoff(bool v)
{
    return v ? "on" : "off";
}

static const char *cfg_saw_mode(void)
{
    return (g_qerr_mode == QERR_MODE_ON) ? "on" : "off";
}


static void cfg_fmt_float(char *out, size_t n, double v, unsigned decimals)
{
    char tmp[32];
    if (decimals > 9u) decimals = 9u;
    dtostrf(v, 0, (int)decimals, tmp);
    snprintf(out, n, "%s", tmp);
}

static void log_common_settings_values(void)
{
    gpsdo_logf(
        GPSDO_LOG_INFO, "CONFIG",
        "Settings: algorithm %u, DAC %s, SAW %s, warmup %s, survey-in %s.",
        (unsigned)gCtrl.active_algo,
        gpsdo_dac_path_name(g_dac_path),
        cfg_saw_mode(),
        cfg_onoff(g_warmup_enable),
        cfg_onoff(g_svin_enabled));
    gpsdo_logf(GPSDO_LOG_INFO, "CONFIG",
               "PPS timing settings: automatic compensation requested %s, manual offset %+ld ns.",
               cfg_onoff(g_ppt_auto), (long)g_ppt_manual_ns);
}

static void log_misc_settings_values(void)
{
    char po[20], ao[20], tz[72];
    cfg_fmt_float(po, sizeof(po), (double)g_pressure_offset, 1u);
    cfg_fmt_float(ao, sizeof(ao), (double)g_altitude_offset, 1u);

    if (g_tz_mode == 2u && g_tz_str[0] != '\0') {
        snprintf(tz, sizeof(tz), "clock %s, timezone %s",
                 g_show_local_time ? "local time" : "UTC",
                 g_tz_str);
    } else if (g_tz_mode == 1u) {
        snprintf(tz, sizeof(tz),
                 "clock %s, timezone from GPS position (EU DST)",
                 g_show_local_time ? "local time" : "UTC");
    } else {
        snprintf(tz, sizeof(tz), "clock %s, manual UTC offset %d min",
                 g_show_local_time ? "local time" : "UTC",
                 (int)g_tz_manual_min);
    }

    gpsdo_logf(
        GPSDO_LOG_INFO, "CONFIG",
        "Other: splash %s, pressure offset %s Pa, altitude offset %s m, %s.",
        cfg_onoff(g_splash_enable), po, ao, tz);
}



static void log_hardware_calibration_values(void)
{
    char k[24], nsv[20], reference[16], range[20];
    if (hw_cal_k_valid()) {
        cfg_fmt_float(k, sizeof(k), hw_cal_k_hz_per_lsb(), 9u);
        gpsdo_logf(
            GPSDO_LOG_INFO, "CONFIG",
            "Hardware calibration: K %s Hz/LSB.", k);
    } else {
        gpsdo_logf(
            GPSDO_LOG_INFO, "CONFIG",
            "Hardware calibration: K not set.");
    }

    if (g_ltic_cal.ns_per_volt > 0.0f && g_ltic_cal.range_ns > 0.0f) {
        cfg_fmt_float(nsv, sizeof(nsv), (double)g_ltic_cal.ns_per_volt, 3u);
        cfg_fmt_float(reference, sizeof(reference), (double)g_ltic_cal.reference_voltage_v, 3u);
        cfg_fmt_float(range, sizeof(range), (double)g_ltic_cal.range_ns, 1u);
        gpsdo_logf(
            GPSDO_LOG_INFO, "CONFIG",
            "LTIC calibration: %s ns/V, reference %s V, range %s ns, polarity %d.",
            nsv, reference, range, (int)g_ltic_cal.polarity);
        if (hw_cal_ltic_timing_valid()) {
            char vsat[20], tau[20], offset[20];
            cfg_fmt_float(vsat, sizeof(vsat), g_ltic_cal.vsat, 4u);
            cfg_fmt_float(tau, sizeof(tau), g_ltic_cal.tau_ns, 1u);
            cfg_fmt_float(offset, sizeof(offset), g_ltic_cal.timing_offset_ns, 1u);
            gpsdo_logf(GPSDO_LOG_INFO, "CONFIG",
                       "LTIC timing model: Vsat %s V, RC time constant %s ns, operating-point delay %s ns.",
                       vsat, tau, offset);
        } else if (hw_cal_ltic_valid()) {
            gpsdo_log_event(GPSDO_LOG_INFO, "CONFIG",
                            "LTIC timing model not available; run LC to measure it if needed.");
        }
    } else {
        gpsdo_log_event(
            GPSDO_LOG_INFO, "CONFIG",
            "LTIC calibration: not set.");
    }
    const PpsTimingCal_t pps_cal = hw_cal_pps_timing();
    if (pps_cal.picpps_valid || pps_cal.utcpps_valid) {
        char lrv[16], picpps[20], utcpps[20];
        cfg_fmt_float(lrv, sizeof(lrv), pps_cal.reference_voltage_v, 4u);
        if (pps_cal.picpps_valid) cfg_fmt_float(picpps, sizeof(picpps), pps_cal.picpps_delay_ns, 1u);
        else snprintf(picpps, sizeof(picpps), "unavailable");
        if (pps_cal.utcpps_valid) cfg_fmt_float(utcpps, sizeof(utcpps), pps_cal.utcpps_delay_ns, 1u);
        else snprintf(utcpps, sizeof(utcpps), "unavailable");
        gpsdo_logf(GPSDO_LOG_INFO, "CONFIG",
                   "Digital PPS calibration at LRV %s V: PICPPS %s%s, UTCPPS %s%s relative to GPSPPS.",
                   lrv, picpps, pps_cal.picpps_valid ? " ns" : "",
                   utcpps, pps_cal.utcpps_valid ? " ns" : "");
    }
#if defined(GPSDO_PPS_CAPTURE) && defined(GPSDO_LTIC)
    else if (hw_cal_ltic_valid()) {
        gpsdo_log_event(GPSDO_LOG_INFO, "CONFIG",
                        "Digital PPS calibration not available; run LC to measure it if needed.");
    }
#endif
}

static void log_active_algorithm_values(void)
{
    char a[24], b[24];

    switch (gCtrl.active_algo) {
    case 11u:
        cfg_fmt_float(a, sizeof(a), (double)g_lars.gain, 3u);
        cfg_fmt_float(b, sizeof(b), (double)g_lars.damping, 3u);
        gpsdo_logf(
            GPSDO_LOG_INFO, "ALGO",
            "ALG11: gain %s%s, damping %s%s, TC %u s%s, filter /%u%s.",
            a, g_lars.gain <= 0.0f ? " (auto, default)" : "",
            b, g_lars.damping == 3.0f ? " (default)" : "",
            (unsigned)g_lars.time_const_s,
            g_lars.time_const_s == 60u ? " (default)" : "",
            (unsigned)g_lars.filter_div,
            g_lars.filter_div == 2u ? " (default)" : "");
        gpsdo_logf(
            GPSDO_LOG_INFO, "ALGO",
            "ALG11: TIC offset %u%s, lock %u ns%s, lock factor %u%s, temp coeff %d%s.",
            (unsigned)g_lars.tic_offset,
            g_lars.tic_offset == 2620u ? " (default)" : "",
            (unsigned)g_lars.lock_ns_lim,
            g_lars.lock_ns_lim == 100u ? " (default)" : "",
            (unsigned)g_lars.lock_factor,
            g_lars.lock_factor == 5u ? " (default)" : "",
            (int)g_lars.temp_coeff,
            g_lars.temp_coeff == 0 ? " (default)" : "");
        gpsdo_logf(
            GPSDO_LOG_INFO, "ALGO",
            "ALG11: temp ref %u%s, flags 0x%02X%s.",
            (unsigned)g_lars.temp_ref,
            g_lars.temp_ref == 0u ? " (default)" : "",
            (unsigned)g_lars.flags,
            g_lars.flags == 0u ? " (default)" : "");
        break;

    case 12u: {
        const bool lim0_default =
            g_mlacc_lim[0] == 1850 && g_mlacc_lim[1] == 3200 &&
            g_mlacc_lim[2] == 5300 && g_mlacc_lim[3] == 8450 &&
            g_mlacc_lim[4] == 12200 && g_mlacc_lim[5] == 21050;
        const bool lim1_default =
            g_mlacc_lim[6] == 32350 && g_mlacc_lim[7] == 59700 &&
            g_mlacc_lim[8] == 110300 && g_mlacc_lim[9] == 210200 &&
            g_mlacc_lim[10] == 259200;

        cfg_fmt_float(a, sizeof(a), (double)g_mlacc_gain, 3u);
        gpsdo_logf(
            GPSDO_LOG_INFO, "ALGO",
            "ALG12: gain %s%s, run level %u%s, limit source %u%s, target %u s%s.",
            a, g_mlacc_gain <= 0.0f ? " (auto, default)" : "",
            (unsigned)g_mlacc_run_level,
            g_mlacc_run_level == 7u ? " (default)" : "",
            (unsigned)g_mlacc_thr_src,
            g_mlacc_thr_src == MLACC_THR_FOLLOW ? " (default)" : "",
            (unsigned)g_mlacc_thr_tgt_s,
            g_mlacc_thr_tgt_s == 0u ? " (default)" : "");
        gpsdo_logf(
            GPSDO_LOG_INFO, "ALGO",
            "ALG12: limits 0..5: %ld %ld %ld %ld %ld %ld%s.",
            (long)g_mlacc_lim[0], (long)g_mlacc_lim[1],
            (long)g_mlacc_lim[2], (long)g_mlacc_lim[3],
            (long)g_mlacc_lim[4], (long)g_mlacc_lim[5],
            lim0_default ? " (default)" : "");
        gpsdo_logf(
            GPSDO_LOG_INFO, "ALGO",
            "ALG12: limits 6..10: %ld %ld %ld %ld %ld%s.",
            (long)g_mlacc_lim[6], (long)g_mlacc_lim[7],
            (long)g_mlacc_lim[8], (long)g_mlacc_lim[9],
            (long)g_mlacc_lim[10],
            lim1_default ? " (default)" : "");
        break;
    }

    case 13u:
        cfg_fmt_float(a, sizeof(a), (double)g_kf_r_ns, 3u);
        cfg_fmt_float(b, sizeof(b), (double)g_kf_q, 9u);
        gpsdo_logf(
            GPSDO_LOG_INFO, "ALGO",
            "ALG13: KR %s ns%s, KQ %s%s, KT %u s%s, KC %u s%s, KF %u s%s.",
            a, g_kf_r_ns <= 0.0f ? " (measured, default)" : "",
            b, g_kf_q <= 0.0f ? " (adapted, default)" : "",
            (unsigned)g_kf_horizon_s,
            g_kf_horizon_s == 100u ? " (default)" : "",
            (unsigned)g_kf_ctl_s,
            g_kf_ctl_s == 0u ? " (auto, default)" : "",
            (unsigned)g_kf_fast_s,
            g_kf_fast_s == 16u ? " (default)" : "");
        break;

    default:
        break;
    }
}

static void log_boot_configuration_values(void)
{
    log_common_settings_values();
    log_hardware_calibration_values();
    log_misc_settings_values();

    gpsdo_algo_config_load(gCtrl.active_algo);
    log_active_algorithm_values();
}

void gpsdo_config_log_active(void)
{
    /*
     * Detailed operator-facing boot inventory. The preceding load-status
     * messages say whether each record came from flash, recovery, or defaults;
     * these lines show the effective values that boot actually installed.
     */
    log_boot_configuration_values();
}
