/* ======================================================================
 * gpsdo_settings_store.cpp  —  persistent user settings via the flash ring
 *
 * Part of GPSDO FreeRTOS
 *
 * See gpsdo_settings_store.h for the design. This module snapshots the runtime
 * settings globals into a flat SettingsBlock_t and stores it as a REC_SETTINGS
 * slot in the flash ring. On boot, settings_recall() reads the newest such
 * slot, validates its version and per-field ranges, and applies the values.
 *
 * Atomicity, wear-levelling and power-loss safety all come from the ring
 * (per-slot CRC16, sequence-numbered newest-wins, read-back verify) — this
 * module is pure serialisation.
 * ====================================================================== */

#include "gpsdo_settings_store.h"
#include "gpsdo_pps_offset.h"
#include "gpsdo_dac.h"
#include "gpsdo_flash_ring.h"
#include "gpsdo_state.h"
#include "gpsdo_algorithms.h"
#include "gpsdo_tz.h"
#include "gpsdo_config.h"
#include "gpsdo_ubx_timtp.h"      /* persisted SAW mode + effective qErr gate */
#include <math.h>
#include <string.h>

/* Sensor offsets live in gpsdo_control.cpp and have no header of their own —
 * every translation unit that touches them declares them locally, which is the
 * pattern the rest of this project uses (see gpsdo_cli.cpp / gpsdo_tasks.cpp).
 * Without these two lines this file does not compile: the settings block stores
 * both offsets, so it has to see them. */
extern float g_pressure_offset;
extern float g_altitude_offset;
/* LT flag, defined in gpsdo_control.cpp; same local-extern pattern. */
extern bool  g_show_local_time;

bool g_ppt_auto = true;
int32_t g_ppt_manual_ns = 0;


/* ---- field groups shared by more than one save ----
 *
 * Each is written from ONE place so that a group saved by two different
 * partials cannot drift apart across full and partial saves. */

/* ---- snapshot: runtime -> SettingsBlock_t ---- */

static void snapshot_full(SettingsBlock_t *s)
{
    memset(s, 0, sizeof(*s));
    s->ver = SETTINGS_VER;
    s->ppt_auto = g_ppt_auto ? 1u : 0u;
    s->ppt_manual_ns = g_ppt_manual_ns;
    s->algo = gCtrl.active_algo;
    s->dac_path = (uint8_t)(g_dac_path + 1u);   /* +1 reserves 0 as unset */
    s->reserved0   = 0u;   /* reserved legacy TFT byte */
    s->press_off   = g_pressure_offset;
    s->alt_off     = g_altitude_offset; 
    s->svin_en     = g_svin_enabled ? 1u : 0u;
    s->lt_local      = g_show_local_time ? 1u : 0u;
    s->warmup_en = g_warmup_enable ? 1u : 0u;
    s->splash_en = g_splash_enable ? 1u : 0u;
    s->saw_en    = (g_qerr_mode == QERR_MODE_ON) ? 1u : 0u;
    s->tz_mode      = g_tz_mode;
    s->tz_manual_min = g_tz_manual_min;
    memcpy(s->tz_str, g_tz_str, sizeof(s->tz_str));
    s->tz_str[sizeof(s->tz_str) - 1] = '\0';
}

/* ---- apply: SettingsBlock_t -> runtime (with range guards) ---- */

static bool is_finite_pos(float v, float lo, float hi)
{
    return isfinite(v) && v >= lo && v <= hi;
}

static void apply_full(const SettingsBlock_t *s)
{
    g_ppt_auto = s->ppt_auto != 0u;
    g_ppt_manual_ns = ppt_manual_valid(s->ppt_manual_ns) ? s->ppt_manual_ns : 0;
    /* PWM & algo (PWM applied later by the boot sequence after live_store) */
    /* Accept only algorithms implemented by this firmware. */
    if (s->algo == 0u || (s->algo >= 11u && s->algo <= 13u))
        gCtrl.active_algo = s->algo;
    else
        gCtrl.active_algo = 0u;
    /* 0 = unset/default; 1 = PWM, 2 = DITH. */
    if (s->dac_path >= 1u && s->dac_path <= 2u)
        g_dac_path = gpsdo_dac_path_resolve((uint8_t)(s->dac_path - 1u));
    if (is_finite_pos(s->press_off, -5000.0f, 5000.0f)) g_pressure_offset = s->press_off;
    if (is_finite_pos(s->alt_off, -3000.0f, 3000.0f))   g_altitude_offset = s->alt_off;

    g_svin_enabled = (s->svin_en != 0u);
    g_show_local_time = (s->lt_local != 0u);

/* enable flags */
    g_warmup_enable = (s->warmup_en != 0u);
    g_splash_enable = (s->splash_en != 0u);
    g_qerr_mode = (s->saw_en == 1u) ? QERR_MODE_ON : QERR_MODE_OFF;
    g_qerr_enable = (g_qerr_mode == QERR_MODE_ON);
    /* timezone */
    if (s->tz_mode <= TZ_MODE_POSIX) {
        g_tz_mode = s->tz_mode;
        if (s->tz_manual_min >= -720 && s->tz_manual_min <= 840)
            g_tz_manual_min = s->tz_manual_min;
        /* tz_str: copy + NUL-terminate, then re-parse if POSIX */
        memcpy(g_tz_str, s->tz_str, TZ_STR_MAX - 1);
        g_tz_str[TZ_STR_MAX - 1] = '\0';
        if ((uint8_t)g_tz_str[0] == 0xFFu) g_tz_str[0] = '\0';
        if (g_tz_mode == TZ_MODE_POSIX) {
            if (!g_tz_str[0] || tz_parse(g_tz_str, &g_tz_spec) == 0) {
                g_tz_mode = TZ_MODE_AUTO_EU;
                g_tz_str[0] = '\0';
            }
        }
    }
}

/* ---- public API ---- */

settings_load_status_t settings_recall_status(uint8_t *stored_version)
{
    if (stored_version) *stored_version = 0u;

    SettingsBlock_t s;
    memset(&s, 0, sizeof(s));

    uint16_t n = 0u;
    flash_ring_read_status_t rs =
        flash_ring_read_newest_ex(REC_SETTINGS, (uint8_t *)&s, sizeof(s), &n);

    if (rs == FLASH_RING_READ_MISSING)   return SETTINGS_LOAD_MISSING;
    if (rs == FLASH_RING_READ_CHECKSUM)  return SETTINGS_LOAD_CHECKSUM;
    if (rs == FLASH_RING_READ_NOT_READY) return SETTINGS_LOAD_STORAGE;
    if (rs == FLASH_RING_READ_LENGTH)    return SETTINGS_LOAD_SIZE;

    const bool recovered = (rs == FLASH_RING_READ_RECOVERED);
    if (rs != FLASH_RING_READ_OK && !recovered)
        return SETTINGS_LOAD_STORAGE;

    if (n == 0u) return SETTINGS_LOAD_SIZE;
    if (stored_version) *stored_version = s.ver;

    if (s.ver != SETTINGS_VER && s.ver != SETTINGS_VER_PRE_PPT)
        return SETTINGS_LOAD_VERSION;
    if (!settings_upgrade_record(s, n))
        return SETTINGS_LOAD_SIZE;
    apply_full(&s);
    return recovered ? SETTINGS_LOAD_RECOVERED : SETTINGS_LOAD_OK;
}

bool settings_recall(void)
{
    settings_load_status_t st = settings_recall_status(NULL);
    return st == SETTINGS_LOAD_OK || st == SETTINGS_LOAD_RECOVERED;
}

bool settings_save(void)
{
    SettingsBlock_t s;
    snapshot_full(&s);
    return flash_ring_write(REC_SETTINGS, (const uint8_t *)&s, sizeof(s));
}

bool settings_save_partial(settings_partial_t which)
{
    SettingsBlock_t s;
    memset(&s, 0, sizeof(s));
    uint16_t n = 0;
    const flash_ring_read_status_t rs = flash_ring_read_newest_ex(
        REC_SETTINGS, (uint8_t *)&s, sizeof(s), &n);
    const bool have_stored = (rs == FLASH_RING_READ_OK || rs == FLASH_RING_READ_RECOVERED) &&
                             settings_upgrade_record(s, n);

    if (!have_stored)
        snapshot_full(&s);

    s.ver = SETTINGS_VER;

    /* Update only the requested group from runtime. */
    switch (which) {
    case SET_ALL:
        snapshot_full(&s);
        break;
    case SET_TZ:
        s.tz_mode       = g_tz_mode;
        s.tz_manual_min = g_tz_manual_min;
        s.lt_local      = g_show_local_time ? 1u : 0u;
        memcpy(s.tz_str, g_tz_str, sizeof(s.tz_str));
        s.tz_str[sizeof(s.tz_str) - 1] = '\0';
        break;
    case SET_FLAGS:
        s.warmup_en = g_warmup_enable ? 1u : 0u;
        s.splash_en = g_splash_enable ? 1u : 0u;
        s.saw_en    = (g_qerr_mode == QERR_MODE_ON) ? 1u : 0u;
        s.svin_en   = g_svin_enabled ? 1u : 0u;
        s.reserved0 = 0u;   /* reserved legacy TFT byte */
        break;
    case SET_ALGO:
        s.algo     = gCtrl.active_algo;
        s.dac_path = (uint8_t)(g_dac_path + 1u);
        break;
    case SET_PPT:
        s.ppt_auto = g_ppt_auto ? 1u : 0u;
        s.ppt_manual_ns = g_ppt_manual_ns;
        break;
    case SET_PO:
        s.press_off = g_pressure_offset;
        s.alt_off   = g_altitude_offset;
        break;
    }

    return flash_ring_write(REC_SETTINGS, (const uint8_t *)&s, sizeof(s));
}
