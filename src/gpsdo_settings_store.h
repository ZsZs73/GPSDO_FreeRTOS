/* ======================================================================
 * gpsdo_settings_store.h  —  persistent user settings via the flash ring
 *
 * Part of GPSDO FreeRTOS
 *
 * Replaces the old STM32duino emulated EEPROM (gpsdo_state.cpp eeprom_*).
 * Settings are stored as a REC_SETTINGS slot in the flash ring (sector 7),
 * alongside the live data (REC_LIVE). This gives them the same atomicity
 * guarantees the ring already provides for live data: per-slot CRC16,
 * sequence-numbered newest-wins, read-back verify, power-loss safety.
 *
 * Layout version (SETTINGS_VER) is the first byte of the payload. An unknown version
 * on recall rejects the stored block, leaving the runtime defaults in force.
 * The next save writes a block using the current layout.
 *
 * Selective save (ES <object>): rather than overwrite the entire settings
 * block when the user changes one field, settings_save_partial() reads the
 * last saved block from the ring, updates only the requested group of fields
 * from the live runtime state, and writes a fresh slot. Untouched fields
 * keep their stored values — a deliberate `ES TZ` cannot clobber unrelated
 * loop settings the way the old full-state EEPROM write could.
 * ====================================================================== */
#ifndef GPSDO_SETTINGS_STORE_H
#define GPSDO_SETTINGS_STORE_H

#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

/* v107 appends PPT preferences; v106 is migrated without losing settings. */
#define SETTINGS_VER  107u
#define SETTINGS_VER_PRE_PPT 106u
#define SETTINGS_SIZE_PRE_PPT 72u
/* The flat on-flash block. Total size must stay <= FR_PAYLOAD (504 B).
 * Stored using the native STM32 struct layout; SETTINGS_VER and payload size
 * must both match exactly on recall. Individual values are range-checked. */
typedef struct {
    uint8_t  ver;            /* SETTINGS_VER — must match or recall rejects */
    uint8_t  algo;           /* gCtrl.active_algo                          */
    float    press_off;      /* g_pressure_offset                          */
    float    alt_off;        /* g_altitude_offset                          */
    uint8_t  svin_en;        /* g_svin_enabled                             */
    uint8_t  lt_local;       /* g_show_local_time (LT): 1 = local, 0 = UTC */
    /* enable flags */
    uint8_t  warmup_en;      /* g_warmup_enable                            */
    uint8_t  splash_en;      /* g_splash_enable                            */
    uint8_t  saw_en;         /* SAW: 0=off, 1=on/default */
    /* timezone */
    uint8_t  tz_mode;        /* g_tz_mode (0=manual 1=auto-EU 2=posix)     */
    int16_t  tz_manual_min;  /* g_tz_manual_min                            */
    char     tz_str[48];     /* g_tz_str (POSIX rule, NUL-terminated)      */
    /* Control-voltage output path selected by the DAC command.
     * Zero means unset so recall can apply the default path. */
    uint8_t  dac_path;       /* 0=unset 1=PWM 2=DITH (g_dac_path+1) */
    /* Legacy TFT backlight byte. Kept only to preserve the settings layout. */
    uint8_t reserved0;       /* reserved; written as 0                       */
    int32_t ppt_manual_ns;   /* signed physical GPSPPS offset, ns */
    uint8_t ppt_auto;        /* 0=disabled, 1=enabled (default) */
} SettingsBlock_t;

#ifdef __cplusplus
static_assert(offsetof(SettingsBlock_t, ppt_manual_ns) == SETTINGS_SIZE_PRE_PPT,
              "v106 prefix must remain unchanged");
static_assert(sizeof(SettingsBlock_t) == 80u, "v107 settings layout");
/* Old record prefix is preserved exactly; only seed newly appended fields. */
inline bool settings_upgrade_record(SettingsBlock_t &s, uint16_t len) {
    if (s.ver == SETTINGS_VER_PRE_PPT && len == SETTINGS_SIZE_PRE_PPT) {
        s.ppt_auto = 1u;
        s.ppt_manual_ns = 0;
        s.ver = SETTINGS_VER;
        return true;
    }
    return s.ver == SETTINGS_VER && len == sizeof(SettingsBlock_t);
}
#endif

extern bool g_ppt_auto;
extern int32_t g_ppt_manual_ns;

/* Which group of fields a partial save should update. Used by `ES <object>`. */
typedef enum {
    SET_ALL    = 0,   /* full save from runtime (plain ES)                */
    SET_TZ     = 1,   /* tz_mode, tz_manual_min, tz_str                   */
    SET_FLAGS  = 3,   /* warmup_en, splash_en, saw_en, svin_en          */
    SET_ALGO   = 4,   /* algo, dac_path                                   */
    SET_PPT    = 6,   /* automatic and manual PPS timing offsets */
    SET_PO     = 5,   /* press_off, alt_off                               */
} settings_partial_t;

typedef enum {
    SETTINGS_LOAD_OK = 0,
    SETTINGS_LOAD_RECOVERED,
    SETTINGS_LOAD_MISSING,
    SETTINGS_LOAD_CHECKSUM,
    SETTINGS_LOAD_VERSION,
    SETTINGS_LOAD_SIZE,
    SETTINGS_LOAD_STORAGE
} settings_load_status_t;

/* Detailed boot-time recall. stored_version receives the record's version byte
 * when one could be read. */
settings_load_status_t settings_recall_status(uint8_t *stored_version);

/* Boolean convenience wrapper. */
bool settings_recall(void);

/* Full save: snapshot every settings field from runtime into a fresh
 * SettingsBlock_t and write it as REC_SETTINGS. Returns true on success. */
bool settings_save(void);

/* Partial save: read the last stored block, update only the requested group
 * of fields from the live runtime, write it back. Fields outside the group
 * keep their stored values. If no valid current-version block exists, the
 * non-requested fields are seeded from the current runtime, so the first
 * partial save behaves like a full save. Returns true on success. */
bool settings_save_partial(settings_partial_t which);

#endif /* GPSDO_SETTINGS_STORE_H */
