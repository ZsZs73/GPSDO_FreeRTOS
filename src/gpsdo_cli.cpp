/**
 * gpsdo_cli.cpp — vCliTask — Serial / Bluetooth command line interface
 *
 * Part of GPSDO FreeRTOS
 * Author:   J. M. Niewiński
 * GitHub:   https://github.com/jmnlabs/GPSDO_FreeRTOS
 * Based on: GPSDO v0.06c by André Balsa
 * AI:       Claude Opus 5 (Anthropic), GLM-5.3 Max (Z.ai), Qwen3.8-Max
 *
 *
 * Lightweight command parser (no external library).  Reads lines from
 * Serial or Serial2 (Bluetooth), splits into verb + argument, dispatches.
 *
 * Commands cover: report mode (RH/RD/RP/RR), holdover (MH/MD),
 * algorithm selection (LA), LTIC/Kalman tuning,
 * EEPROM (ES/ER/EE), time offset (TO), and diagnostics (SW/H).
 */

#include "gpsdo_tz.h"
#include "gpsdo_config.h"
#include "gpsdo_serial_tx.h"
#include "gpsdo_build.h"
#include "gpsdo_dac.h"
#ifdef GPSDO_PWM_DITHER
  #include "gpsdo_pwm24.h"    /* PWM24_N / PWM24_TBL, for the DAC report */
#endif
#include "gpsdo_health.h"
#include "gpsdo_state.h"
#include "gpsdo_hw_cal.h"
#include <limits.h>
#include "gpsdo_algorithms.h"
#include "gpsdo_ltic.h"
#include "gpsdo_flash_ring.h"
#include "gpsdo_live_store.h"
#include "gpsdo_settings_store.h"
#include "gpsdo_config_load.h"
#include "gpsdo_ubx_timtp.h"
#include "gpsdo_gps.h"
#include "gpsdo_pps_capture.h"
#include <stdarg.h>
#include <Arduino.h>
#include <string.h>
#include <stdlib.h>

#define CLI_SERIAL g_serial

/* Case-insensitive string compare for command verbs, so the CLI accepts any
 * letter case ("LA", "la", "La" all match, likewise "up1"/"UP1"). Used in
 * place of strcmp() for the command keywords; returns true when equal. Kept
 * local (not strcasecmp) for toolchain portability under STM32duino. */
static bool cli_ieq(const char *a, const char *b)
{
    while (*a && *b) {
        char ca = *a, cb = *b;
        if (ca >= 'A' && ca <= 'Z') ca += 32;   /* to lower */
        if (cb >= 'A' && cb <= 'Z') cb += 32;
        if (ca != cb) return false;
        a++; b++;
    }
    return *a == '\0' && *b == '\0';
}

/* -----------------------------------------------------------------------
 * Output helpers - all protected by xSerialMutex
 * ----------------------------------------------------------------------- */
static void cli_puts(const char *s)
{
    if (xSemaphoreTake(xSerialMutex, portMAX_DELAY) == pdTRUE) {
        CLI_SERIAL.print(s);
        xSemaphoreGive(xSerialMutex);
    }
}
static void cli_putln(const char *s)
{
    if (xSemaphoreTake(xSerialMutex, portMAX_DELAY) == pdTRUE) {
        CLI_SERIAL.println(s);
        xSemaphoreGive(xSerialMutex);
    }
}
/* ---- persistence hints -------------------------------------------------
 * Two classes of setting, and the CLI says which is which every time so the
 * operator never has to remember:
 *
 *  - PREFERENCES (timezone, sensor offsets, boot flags, survey-in) are things
 *    you set once and expect to stick, and none of them touch the control
 *    loop. These auto-save, and the message names the group that was written.
 *  - ALGORITHM TUNING (Algo 11/12/13) stays manual: while
 *    you are experimenting, "reboot to revert" is a feature, not a nuisance.
 *    The message names the exact command that would save it.
 *
 * Note on SET_FLAGS: it carries WU/SPL/SV (preferences) together with SAW and
 * LRN (loop-affecting toggles). Auto-saving a preference therefore also commits
 * whatever SAW/LRN currently are, so the message lists the whole group rather
 * than pretending otherwise. */
/* Set when a handler rejected the argument, so the persistence hint can say
 * "out of range" instead of "not saved — run ES", which would imply there was
 * a new value worth keeping. Cleared for every command line. */
static bool s_cli_rejected = false;

static void cli_reject(const char *msg)
{
    s_cli_rejected = true;
    cli_putln(msg);
}

/* Reserve a manual LTIC write until its handler (including any flash save)
 * returns. Control defers automatic calibration while the reservation is held.
 * Check pending requests as well as running calibration; the short critical
 * section closes the gap between the check and the reservation. */
class CliLticEditGuard {
public:
    explicit CliLticEditGuard(bool requested, bool allow_settling = false) : held_(false), allowed_(!requested)
    {
        if (!requested) return;
        taskENTER_CRITICAL();
        if (!g_calib_active && !g_calib_edit_active &&
            (allow_settling || !g_pps_timing_transition) &&
            !(xEventGroupGetBits(xSysEvents) & (EVT_NEED_CT | EVT_NEED_LTIC_CAL))) {
            g_calib_edit_active = true;
            held_ = allowed_ = true;
        }
        taskEXIT_CRITICAL();
    }
    ~CliLticEditGuard()
    {
        if (held_) {
            taskENTER_CRITICAL();
            g_calib_edit_active = false;
            taskEXIT_CRITICAL();
        }
    }
    bool allowed() const { return allowed_; }
    CliLticEditGuard(const CliLticEditGuard &) = delete;
    CliLticEditGuard &operator=(const CliLticEditGuard &) = delete;
private:
    bool held_;
    bool allowed_;
};

static const char *cli_saw_mode_name(uint8_t mode)
{
    return (mode == QERR_MODE_ON) ? "1 (on, default)" : "0 (off)";
}


static void cli_autosaved(settings_partial_t grp, const char *members)
{
    if (settings_save_partial(grp)) {
        cli_puts("  [auto-saved: "); cli_puts(members); cli_putln("]");
    } else {
        cli_puts("  [AUTO-SAVE FAILED — run 'ES ' manually: "); cli_puts(members);
        cli_putln("]");
    }
}

/* Algorithm-specific tuning belongs to the loop that is currently running.
 * Queries remain available for comparison, but changing a dormant algorithm
 * is rejected so an accepted setting always changes the loop the operator is
 * actually observing. */
static bool cli_require_active_algo(const char *verb, uint8_t algo)
{
    if (gCtrl.active_algo == algo)
        return true;

    char msg[72];
    snprintf(msg, sizeof(msg),
             "%s: Algo %u is not active; use LA %u first.",
             verb, (unsigned)algo, (unsigned)algo);
    cli_reject(msg);
    return false;
}

enum {
    CLI_PERSIST_UNCHANGED = 0,
    CLI_PERSIST_SAVED     = 1,
    CLI_PERSIST_FAILED    = -1
};

/* One transaction rule for every persistent CLI setter:
 * compare -> apply in RAM -> write its owning record -> roll back on failure.
 * old_out is filled before anything changes so the caller can report exactly
 * what happened. */
static int cli_persist_change(void *dst, const void *new_value, size_t n,
                              bool (*save_fn)(void), void *old_out)
{
    memcpy(old_out, dst, n);
    if (memcmp(dst, new_value, n) == 0)
        return CLI_PERSIST_UNCHANGED;

    memcpy(dst, new_value, n);
    if (save_fn())
        return CLI_PERSIST_SAVED;

    memcpy(dst, old_out, n);
    return CLI_PERSIST_FAILED;
}



static void cli_putint(int v)
{
    static char tmp[14];
    ltoa((long)v, tmp, 10);
    if (xSemaphoreTake(xSerialMutex, portMAX_DELAY) == pdTRUE) {
        CLI_SERIAL.print(tmp);
        CLI_SERIAL.print("\r\n");
        xSemaphoreGive(xSerialMutex);
    }
}
/* Print a UTC offset as +h:mm / -h:mm. Always signed and always with the
 * minutes, so "+9:30" and "+9:00" line up and nobody has to wonder whether
 * a bare "+9" meant 9:00 or a truncated 9:30. */
static void cli_put_offset(int16_t mins)
{
    char buf[10];
    int a = mins < 0 ? -mins : mins;
    snprintf(buf, sizeof(buf), "%c%d:%02d", mins < 0 ? '-' : '+', a / 60, a % 60);
    cli_puts(buf);
}

/* Parse "9", "-5", "9:30", "-3:30", "+5:45" into signed minutes.
 * Rejects anything outside -12:00..+14:00 (the real range of civil zones —
 * Baker Island to Kiritimati) and any minutes field over 59. */
static bool cli_parse_offset(const char *s, int16_t *out)
{
    if (!s || !*s) return false;
    int sign = 1;
    if      (*s == '-') { sign = -1; s++; }
    else if (*s == '+') { s++; }
    if (*s < '0' || *s > '9') return false;

    int h = 0;
    while (*s >= '0' && *s <= '9') h = h * 10 + (*s++ - '0');
    int m = 0;
    if (*s == ':') {
        s++;
        if (*s < '0' || *s > '9') return false;
        while (*s >= '0' && *s <= '9') m = m * 10 + (*s++ - '0');
    }
    if (*s != '\0') return false;          /* trailing junk */
    if (m > 59) return false;

    int total = sign * (h * 60 + m);
    if (total < -720 || total > 840) return false;
    *out = (int16_t)total;
    return true;
}

/* x.xxe-NN, built by hand.
 *
 * This file prints no floats through printf — Float printf has to be enabled in
 * the IDE and emits "?" when it is not — and dtostrf has no exponent form. A
 * FIXED exponent was fine while the DAC report quoted two hard-coded widths;
 * with three converters of 16, 18 and 24 bits the same line has to carry
 * anything from 2.4e-12 to 9.4e-15, and "2394.9e-15" is not a number anybody
 * reads. So normalise the mantissa and print the exponent that belongs to it. */
static void cli_frac_exp(char *out, size_t n, double frac)
{
    int e = 0;
    if (frac > 0.0) {
        while (frac <  1.0) { frac *= 10.0; e++; }
        while (frac >= 10.0) { frac /= 10.0; e--; }
    }
    char m[16];
    dtostrf(frac, -1, 2, m);
    snprintf(out, n, "%se-%d", m, e);
}

/* log2 of a power of two, or 0 when it is not one.
 *
 * Exists so the DAC report can keep saying "18-bit" where that is the truth
 * and fall back to a plain count where it is not. The plain-PWM path on a
 * build with no dither engine resolves 50 000 duty values; calling that
 * "16-bit" overstates it by a third, and calling it "15-bit" throws a third of
 * it away. Neither is worth the tidier-looking line. */
static uint8_t cli_exact_bits(uint32_t steps)
{
    uint8_t b = 0;
    if (steps == 0u || (steps & (steps - 1u)) != 0u) return 0u;
    while (steps > 1u) { steps >>= 1; b++; }
    return b;
}

static void cli_putfloat(float v, int dec)
{
    static char tmp[24];
    dtostrf(v, -1, dec, tmp);
    if (xSemaphoreTake(xSerialMutex, portMAX_DELAY) == pdTRUE) {
        CLI_SERIAL.print(tmp);
        CLI_SERIAL.print("\r\n");
        xSemaphoreGive(xSerialMutex);
    }
}

/* cli_putfloat() is line-oriented. LRD builds compact multi-value lines,
 * so use the same dtostrf conversion without appending CR/LF. */
static void cli_putfloat_inline(float v, int dec)
{
    char tmp[24];
    dtostrf(v, -1, dec, tmp);
    cli_puts(tmp);
}

/* Format floats without printf float support.  The STM32 build deliberately
 * leaves that support out, so %f/%e in snprintf produces empty fields. */
static void cli_fmt_fixed(char *out, size_t n, double v, int dec, bool force_sign=false)
{
    char tmp[24];
    dtostrf(v, -1, dec, tmp);
    if (force_sign && v >= 0.0) snprintf(out, n, "+%s", tmp);
    else                        snprintf(out, n, "%s", tmp);
}

static void cli_fmt_exp(char *out, size_t n, double v, int dec, bool force_sign=false)
{
    const bool neg = (v < 0.0);
    double a = neg ? -v : v;
    int e = 0;
    if (a > 0.0) {
        while (a >= 10.0) { a /= 10.0; ++e; }
        while (a <   1.0) { a *= 10.0; --e; }
    }
    char m[24];
    dtostrf(a, -1, dec, m);
    const char sign = neg ? '-' : (force_sign ? '+' : '\0');
    if (sign) snprintf(out, n, "%c%se%+03d", sign, m, e);
    else      snprintf(out, n, "%se%+03d", m, e);
}


/* Shared with control.cpp / gpsdo_tasks.cpp */
extern float   g_pressure_offset;
extern float   g_altitude_offset;
extern int16_t g_time_offset_min;
extern bool    g_show_local_time;
extern bool    g_report_paused;
extern bool    g_svin_enabled;

/* EEPROM helpers declared in gpsdo_state.cpp */
extern void persist_save(void);
extern void persist_recall(void);
extern void persist_erase(void);

/* -----------------------------------------------------------------------
 * Help text
 * ----------------------------------------------------------------------- */
static void print_help(void)
{
    cli_putln(PROGRAM_NAME " " PROGRAM_VERSION " by jmnlabs (see V)");
    cli_putln("  algo 11 after Lars Walenius; algo 12 after Alan Cashin (MIS42N)");
    cli_putln("Commands (case-insensitive, end with Enter):");
    cli_putln("  V           Version, authors and links");
    cli_putln("  TL 0|1      per-task CPU load on the telemetry line (SW shows it once)");
    cli_putln("  H / ?       this help  (H TZ for timezone details)");
    cli_putln("  F           Flush frequency ring buffers");
    cli_putln("  CT          Calibrate PWM centre + plant gain");
    cli_putln("  T [baud]    GPS tunnel on USB (300s; opt. GPS UART baud for u-center)");
#ifdef GPSDO_UBX_CONFIG
    cli_putln("  PPT [ns]    Show timing offsets or set manual offset (-5000..5000 ns)");
    cli_putln("  PPT AUTO [0|1]  Automatic UTCPPS compensation (1=default; auto-saved)");
#endif
#ifdef GPSDO_PPS_CAPTURE
    cli_putln("  PPD         Show PICPPS and UTCPPS delays relative to GPSPPS");
#ifdef GPSDO_LTIC
    cli_putln("  TLM [PPD [0|1]]  List or configure PPS telemetry");
#endif
#endif
    cli_putln("  PPL         List digital PPS timing calibration at LRV");
    cli_putln("  SP <n>      Set PWM DAC directly (1-65535)");
    cli_putln("  DAC [PWM|DITH]  output path (no arg = report + Vctl check)");
    cli_putln("  -- Manual control --");
    cli_putln("  up1 / up10  Increase PWM by 1 / 10");
    cli_putln("  dp1 / dp10  Decrease PWM by 1 / 10");

    cli_putln("  -- Reporting and operating mode --");
    cli_putln("  RH / RD     Human readable / Tab Delimited reporting");
    cli_putln("  RP / RR     Report Pause / Report Resume");
    cli_putln("  MH / MD     Mode Holdover / Mode Disciplined");

    cli_putln("  -- Control algorithm --");
    cli_putln("  LA <n>      Loop Algorithm: 0, 11, 12 or 13");
    cli_putln("              11=LTIC-Lars, 12=multi-level, 13=Kalman");

    cli_putln("  -- LTIC detector and timing --");
    cli_putln("  LC          LTIC self-calibrate; retain existing anchor");
    cli_putln("  LC R        LTIC self-calibrate; determine a new anchor");
    cli_putln("  LL          List LTIC detector calibration");
    cli_putln("  LRM [0|1]   LTIC read: 1=edge fit (default), 0=15-sample median");
    cli_putln("  LRD [R]     LTIC bend diagnostics; R resets statistics");
    cli_putln("  LNV/LRV/LRN LTIC cal: ns/V, reference V, range ns");
    cli_putln("  LPOL [-1/0/1] PWM->phase polarity (0=not set, loop holds)");
    cli_putln("  AP          Arm picDIV");
    cli_putln("  SAW 0|1       TIM-TP qErr correction off/on (1=default; auto-saved)");

    cli_putln("  -- Algo 11: LTIC-Lars continuous PI --");
    cli_putln("  LG [val]    Gain: 0=auto from CT calibration, else manual");
    cli_putln("  LD [val]    Damping");
    cli_putln("  LTC [s]     Time constant (loop, 1-600 s)");
    cli_putln("  LFD [n]     Filter divisor (pre-filter = LTC/this)");
    cli_putln("  LTO [adc]   Stored TIC offset (currently not applied)");
    cli_putln("  LPL [ns]    Lock phase limit");
    cli_putln("  LPF [n]     Lock factor (hold = LPF*LTC seconds)");
    cli_putln("  LTK [val]   Temp coefficient (feed-forward; 0=off)");
    cli_putln("  LTR [adc]   Temp reference (ADC counts)");
    cli_putln("     (credit: Lars Walenius' original PI GPSDO loop)");

    cli_putln("  -- Algo 12: multi-level accumulator --");
    cli_putln("  MG [v]      Gain LSB/ns (0=auto from CT)");
    cli_putln("  MR [n]      Force a correction at level n (0-10)");
    cli_putln("  MLP <n> [ns] Phase limit for level n");
    cli_putln("  MF [0-3]    Limits: 0=default, 1=stored, 2=formula, 3=measured");
    cli_putln("  MFT [s]     MF 3: target seconds between noise-driven corrections");
    cli_putln("  ML          List all Algo 12 parameters");

    cli_putln("  -- Algo 13: Kalman filter --");
    cli_putln("  KR/KQ/KT    Noise R [ns], Q, estimator horizon [s] (0=measure)");
    cli_putln("  KC          Controller horizon [s] for phase nulling (0=KT/3)");
    cli_putln("  KF          Fast disturbance horizon [s] (10-250, 0=off)");
    cli_putln("  KL          List Kalman state and measured parameters");

    cli_putln("  -- Startup and display --");
    cli_putln("  WU 0|1      OCXO warmup on boot (auto-saved)");
    cli_putln("  SPL 0|1     Boot animation: 1=full show, 0=static (auto-saved)");

    cli_putln("  -- Diagnostics --");
    cli_putln("  CS          Correction statistics over 100/1k/10k/100k corrections");
    cli_putln("  EW          Flash wear stats (ring buffer erase cycles)");
    cli_putln("  FR          Flash ring status");
    cli_putln("  SW          Stack watermarks, heap, uptime source, MCU ppm");

    cli_putln("  -- Persistent settings --");
    cli_putln("  ES [obj]    Save settings to flash ring (obj: TZ/FLAGS/ALGO/PO)");
    cli_putln("  ER          Recall settings");
    cli_putln("  EE          Erase settings (reset to defaults)");

    cli_putln("  -- Offsets and time --");
    cli_putln("  PO <f>      Pressure Offset [Pa, added to BMP280 raw]");
    cli_putln("  AO <f>      Altitude Offset [m, added to GPS altitude]");
    cli_putln("  TO <n|A>    Fixed UTC offset (h or h:mm) or Auto (EU only)");
    cli_putln("  TZ <zone>   Timezone with DST, e.g. TZ Adelaide  (H TZ)");

    #ifdef GPSDO_GPS_TIMING
    cli_putln("  -- GPS timing receiver --");
    cli_putln("  SV <0|1>    Survey-in / Time Mode on timing rx (auto-saved)");
    #endif

    cli_putln("  -- System --");
    cli_putln("  RB          Reboot (warm, keep settings)");
    cli_putln("  CR YES      Cold Restart (wipe settings, factory defaults)");
}

/* TZ takes two quite different arguments and the difference matters, so it
 * gets its own page rather than a cramped line in the main list. */
static void print_help_tz(void)
{
    cli_putln("TZ — local timezone, with DST");
    cli_putln("");
    cli_putln("  TZ <city>        e.g. TZ Adelaide");
    cli_putln("                   City names are unique worldwide, so the");
    cli_putln("                   region is optional: TZ Australia/Adelaide");
    cli_putln("                   works too. Case doesn't matter.");
    cli_putln("  TZ <posix-rule>  e.g. TZ ACST-9:30ACDT,M10.1.0,M4.1.0/3");
    cli_putln("                   The raw form, for a zone this firmware");
    cli_putln("                   doesn't know or whose rule has changed.");
    cli_putln("  TZ               show the current rule and offset");
    cli_putln("");
    cli_putln("The rule format is std<off>[dst[<off>],start,end], where a");
    cli_putln("transition is Mmonth.week.day — week 5 means last. Note the");
    cli_putln("POSIX sign is inverted: -9:30 means UTC+9:30.");
    cli_putln("");
    cli_putln("  ACST-9:30ACDT,M10.1.0,M4.1.0/3");
    cli_putln("       |     |    |        |");
    cli_putln("       |     |    |        +-- ends 1st Sun of Apr, 03:00");
    cli_putln("       |     |    +----------- starts 1st Sun of Oct");
    cli_putln("       |     +---------------- summer zone name");
    cli_putln("       +---------------------- UTC+9:30 standard");
    cli_putln("");
    cli_putln("Southern-hemisphere zones need nothing special: a start month");
    cli_putln("after the end month simply means DST wraps through New Year.");
    cli_putln("");
    cli_putln("Related:");
    cli_putln("  TO <n[:mm]>      fixed offset, no DST (TO 9:30, TO -5)");
    cli_putln("  TO A             guess the zone from GPS position and apply");
    cli_putln("                   the EU DST rule. Europe only — elsewhere it");
    cli_putln("                   gives whole hours and no DST.");
    cli_putln("  LT 0|1           show UTC or local time");
    cli_putln("  ES [obj]         save settings to flash ring (obj: TZ/FLAGS/ALGO/PO)");
}

/* -----------------------------------------------------------------------
 * Command dispatcher
 * ----------------------------------------------------------------------- */
/* ADC counts <-> volts, the ONE place the detector's scale is written down on
 * the CLI side. The firmware's own conversion is gpsdo_tasks.cpp:
 *   g_ltic_voltage = (accepted / 4096.0f) * 3.3f
 * and these must agree with it. 12-bit ADC, 3.3 V reference, 4096 not 4095 —
 * counts are bucket indices, not fenceposts.
 *
 * Why they exist: two commands used to take ADC counts while everything else
 * on this detector spoke volts and nanoseconds, so the former LZO = 2.0809 V and
 * LTO = 2620 counts named the SAME physical point in two units — and did not
 * agree (2620 counts is 2.1104 V, 37 counts away, about 37 ns once the scale
 * was corrected). Nobody spots that by eye, which is the whole argument for
 * one unit at the human face. TODO item 21. */
#define ADC_FULL_SCALE_V   3.3
#define ADC_STEPS          4096.0
static double adc_to_v(uint16_t counts) { return ((double)counts / ADC_STEPS) * ADC_FULL_SCALE_V; }
static uint16_t v_to_adc(double volts)
{
    double c = (volts / ADC_FULL_SCALE_V) * ADC_STEPS + 0.5;
    if (c < 0.0) c = 0.0;
    if (c > 4095.0) c = 4095.0;
    return (uint16_t)c;
}

#ifdef GPSDO_LTIC
/* Warn before an algorithm is handed the phase detector.
 *
 * Two different states, and only one of them used to be reported. LC writes
 * three numbers: ns_per_volt, reference_voltage_v and range_ns. If ALL of them are
 * still at their build defaults, LC has never run on this board — and the
 * likeliest reason is not that the owner forgot, but that there is no detector
 * to calibrate. That is exactly the case Dave hit: a counter-only board built
 * with GPSDO_LTIC on, PA1 floating, ADC noise arriving as a phase in
 * nanoseconds and the loop faithfully disciplining the OCXO against it.
 * A merely uncalibrated detector (range known, slope not) is a much milder
 * complaint and keeps the old wording. */
static void cli_warn_ltic_cal(void)
{
    if (g_ltic_cal.ns_per_volt == 0.0f && g_ltic_cal.range_ns == 0.0f) {
        cli_putln("WARNING: no detector calibrated, phase may be floating — is the");
        cli_putln("         hardware really there?  LC has never run: TIC slope and");
        cli_putln("         detector range are both still at build defaults. Without");
        cli_putln("         the ramp detector fitted, PA1 reads ADC noise and this");
        cli_putln("         algorithm will steer the OCXO from it. Run CT, then LC.");
    } else if (g_ltic_cal.ns_per_volt == 0.0f) {
        cli_putln("WARNING: LTIC uncalibrated — run LC first for ns-accurate phase.");
    }
}
#endif

/* ---- machine-readable CLI response envelope ---------------------------
 *
 * LOG1 is reserved for unsolicited firmware events and TLM1 for telemetry.
 * Command handlers use CLI1 for their terminal response so a future host can
 * route the shared serial stream by prefix without guessing.
 *
 * `fields_fmt` is already-formatted key=value data. Keep it single-line.
 */
static void cli_replyf(const char *cmd, const char *result,
                       const char *fields_fmt, ...)
{
    char line[192];

    int n = snprintf(line, sizeof(line),
                     "CLI1 cmd=%s result=%s", cmd, result);
    if (n < 0)
        return;

    size_t used = (size_t)n;
    if (used >= sizeof(line))
        used = sizeof(line) - 1u;

    if (fields_fmt != NULL && fields_fmt[0] != '\0' &&
        used + 1u < sizeof(line)) {
        line[used++] = ' ';

        va_list ap;
        va_start(ap, fields_fmt);
        vsnprintf(line + used, sizeof(line) - used, fields_fmt, ap);
        va_end(ap);
    }

    line[sizeof(line) - 1u] = '\0';
    cli_putln(line);
}

static void dispatch(char *line)
{
    /* Strip trailing whitespace / CR */
    int len = (int)strlen(line);
    while (len > 0 && (line[len-1] == '\r' || line[len-1] == '\n' ||
                        line[len-1] == ' '))
        line[--len] = '\0';
    if (len == 0) return;

    s_cli_rejected = false;      /* per-command; see cli_reject() */

    /* Split verb / argument */
    char *verb = line;
    char *arg  = NULL;
    for (int i = 0; i < len; i++) {
        if (line[i] == ' ') {
            line[i] = '\0';
            arg = line + i + 1;
            while (*arg == ' ') arg++;
            if (*arg == '\0') arg = NULL;
            break;
        }
    }

    /* ---- version ---- */
    if (cli_ieq(verb, "V")) {
        /* Name, version AND the compile stamp on one line, in the same shape the
         * boot banner uses. The tuner asks for V on connect and the banner has
         * usually scrolled past by then, so this is where it can actually see
         * which binary it is talking to. Empty stamp (a build where the sketch
         * did not fill it) simply prints the name and version as before. */
        if (g_fw_stamp[0]) {
            char b[80];
            snprintf(b, sizeof(b), "%s %s %s",
                     PROGRAM_NAME, PROGRAM_VERSION, g_fw_stamp);
            cli_putln(b);
        } else {
            cli_putln(PROGRAM_NAME " " PROGRAM_VERSION);
        }
        /* The identity that cannot be stale — see gpsdo_build.h. Printed here
         * as well as in the banner because the banner scrolls away and this is
         * the first thing to ask when a log and a memory disagree. */
        {
            uint32_t n = fw_image_bytes();
            char b[64];
            if (n) snprintf(b, sizeof(b), "image CRC32 %08lX  (%lu bytes)",
                            (unsigned long)fw_image_crc32(), (unsigned long)n);
            else   snprintf(b, sizeof(b), "image CRC32 unavailable");
            cli_putln(b);
        }
        cli_putln("Fork by ZsZs73, with ChatGPT (OpenAI)");
        cli_putln("https://github.com/ZsZs73/GPSDO_FreeRTOS");
        cli_putln("FreeRTOS port & algorithms: J. M. Niewinski (jmnlabs)");
        cli_putln("https://github.com/jmnlabs/GPSDO_FreeRTOS");
        cli_putln("Programming assistants: Claude Opus 5, GLM-5.3 Max, Qwen3.8-Max");
        cli_putln("Inspired by v0.06c by Andre Balsa");
        cli_putln("https://github.com/AndrewBCN/STM32-GPSDO");
        cli_putln("");
        cli_putln("Algo 11 continuous-PI loop:  the late Lars Walenius");
        cli_putln("Algo 12, zero-cross, dither: Alan Cashin, MIS42N (EEVBlog)");
        cli_putln("  and the CS self-assessment idea");
        cli_putln("Algo 13 Kalman filter:       J. M. Niewinski - original here");
        cli_putln("Measurements, algos 10 & 11: Dan Wiering (Rb reference)");
        cli_putln("ILI9486/9488 support urged:  lucido (EEVBlog)");
        cli_putln("PCB design (prototype):      Scrachi (EEVBlog)");
        return;
    }

    /* ---- DAC — what the control voltage is and how finely it can move ---- */
    if (cli_ieq(verb, "DAC")) {
        /* Every line is assembled whole and emitted with one cli_putln().
         *
         * The first version built lines from cli_puts() + cli_putfloat()
         * fragments, which came out broken on the wire: cli_putfloat() always
         * terminates its line, so each number landed on one of its own and the
         * units ended up on the next. It is a line printer, not an inline
         * formatter. Assembling here also means the serial mutex is taken once
         * per line, so another task's output cannot interleave mid-sentence. */
        char l[96], b1[16], b2[16];
        uint32_t c24 = gpsdo_dac_last24();
        double   f16 = gpsdo_dac_last16f();
        uint16_t v16 = gpsdo_dac_last16();

        /* With an argument this SELECTS the path. The signal itself is switched
         * by jumpers on the board — the firmware only needs to know which one
         * it is steering, so that the step size, the telemetry and the fine
         * path describe what is actually connected. Getting the two out of
         * step is exactly what the Vctl check at the end of this block is for. */
        if (arg != NULL) {
            uint8_t want;
            if      (cli_ieq(arg, "PWM"))  want = DAC_PATH_PWM;
            else if (cli_ieq(arg, "DITH")) want = DAC_PATH_DITH;
            else { cli_reject("DAC: PWM | DITH  (no argument = report)"); return; }
            if (!gpsdo_dac_path_available(want)) {
                snprintf(l, sizeof(l), "DAC: %s is not compiled into this build",
                         gpsdo_dac_path_name(want));
                cli_reject(l);
                return;
            }
            const uint8_t old_path = g_dac_path;
            if (want == old_path) {
                snprintf(l, sizeof(l), "DAC: %s - unchanged",
                         gpsdo_dac_path_name(old_path));
                cli_putln(l);
            } else {
                g_dac_path = want;

                /* Re-issue the code the loop last asked for so the selected
                 * driver starts from the same control voltage. */
                gpsdo_dac_write24(gpsdo_dac_last24());

                if (gpsdo_algo_save_selection(gCtrl.active_algo)) {
                    snprintf(l, sizeof(l), "DAC: %s -> %s - saved",
                             gpsdo_dac_path_name(old_path),
                             gpsdo_dac_path_name(want));
                    cli_putln(l);
                } else {
                    g_dac_path = old_path;
                    gpsdo_dac_write24(gpsdo_dac_last24());
                    snprintf(l, sizeof(l),
                             "DAC: %s -> %s - SAVE FAILED; restored %s",
                             gpsdo_dac_path_name(old_path),
                             gpsdo_dac_path_name(want),
                             gpsdo_dac_path_name(old_path));
                    cli_putln(l);
                }
            }
            /* fall through to the report, so the answer includes the check */
        }

        cli_putln("-- Control voltage output --");

        {
            char av[40]; int ap = 0;
            for (uint8_t i = 0; i <= DAC_PATH_DITH; i++)
                if (gpsdo_dac_path_available(i))
                    ap += snprintf(av + ap, sizeof(av) - ap, "%s%s",
                                   ap ? " " : "", gpsdo_dac_path_name(i));
            snprintf(l, sizeof(l), "  path: %s   (compiled in: %s)",
                     gpsdo_dac_path_name(g_dac_path), av);
            cli_putln(l);
        }
#if defined(GPSDO_PWM_DITHER)
        if (g_dac_path == DAC_PATH_DITH) {
        snprintf(l, sizeof(l), "        %u-bit PWM + dither -> 24 bit, PB9/TIM4 CH4, DMA",
                 (unsigned)PWM24_N);
        cli_putln(l);
        /* TIM4 runs from the 100 MHz APB1 timer clock with no prescaler, so the
         * carrier is that divided by the period. */
        snprintf(l, sizeof(l), "        carrier %lu Hz, table %lu x2 = %lu bytes RAM",
                 (unsigned long)(100000000UL / (1UL << PWM24_N)),
                 (unsigned long)PWM24_TBL,
                 (unsigned long)(PWM24_TBL * 2UL * 2UL));
        cli_putln(l);
        }
        else {
            cli_putln("        dither engine at whole-LSB granularity — same pin,");
            cli_putln("        same voltage as plain PWM, no sub-LSB resolution");
        }
#else
        else {
            cli_putln("        plain 16-bit PWM (analogWrite) — no dither compiled in");
        }
#endif

        /* PWM command scale is 3.3 V full-code; Vctl is sensed directly. */
        snprintf(l, sizeof(l),
                 "  scale: commanded at 3.300 V full-code; Vctl ADC direct");
        cli_putln(l);

        /* Three views of one number. Printing all three is the point: a fraction
         * that never appears anywhere is a fraction nobody can trust. A 24-bit
         * code that is not a multiple of 256 is the proof the fine path is the
         * one driving the pin. */
        snprintf(l, sizeof(l), "  code: 24-bit %lu%s", (unsigned long)c24,
                 (c24 & 0xFFu) ? "  (fractional - fine path is driving)" : "");
        cli_putln(l);
        snprintf(l, sizeof(l), "        16-bit %u  (displays, flash ring)", (unsigned)v16);
        cli_putln(l);
        dtostrf(f16, -1, 4, b1);
        dtostrf(f16 - (double)v16, -1, 4, b2);
        snprintf(l, sizeof(l), "        exact  %s  (%s from the 16-bit view)", b1, b2);
        cli_putln(l);

        if (xSemaphoreTake(xCtrlMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            /* Vctl is measured directly at the ADC pin. */
            double vdd = (gCtrl.avg_vdd_adc > 0)
                    ? (1.21 * 4096.0) / (double)gCtrl.avg_vdd_adc
                    : 3.3;

            double vm = ((double)gCtrl.avg_vctl_adc / 4096.0) * vdd;
            xSemaphoreGive(xCtrlMutex);
            dtostrf(vm, -1, 4, b1);
            /* COMMANDED AGAINST MEASURED — checks that the actual Vctl follows
            * the value the PWM output was asked to produce.
            *
            * Half a volt of slack is deliberate: ADC and divider tolerances are much
            * smaller than that, but the check is intended to catch gross faults rather
            * than act as a precision calibration test.
            */
            double vc = ((double)v16 / 65536.0) * 3.3;
            dtostrf(vc, -1, 4, b2);
            snprintf(l, sizeof(l),
                    "  Vctl: %s V measured, %s V commanded", b1, b2);
            cli_putln(l);
            if (vm < vc - 0.5 || vm > vc + 0.5) {
                cli_putln("  ** MISMATCH — the control voltage is not following the");
                cli_putln("     commanded code. Check the jumper against the DAC");
                cli_putln("     setting above, and that the selected driver is the");
                cli_putln("     one wired to the filter.");
            }
        }

        /* Report the monitored 5 V rail. */
        if (xSemaphoreTake(xCtrlMutex, pdMS_TO_TICKS(10)) == pdTRUE) {
            int16_t raw = gCtrl.avg_vcc_adc;
            xSemaphoreGive(xCtrlMutex);

            if (raw > 0) {
                /* The divider halves the rail; the ADC reference is nominally 3.3 V. */
                double v = ((double)raw / 4096.0) * 3.3 * 2.0;
                dtostrf(v, -1, 3, b1);

                snprintf(l, sizeof(l), "  Vcc:  %s V", b1);
                cli_putln(l);
            }
        }

        /* The Hz figures need the plant gain, which only CT can supply. Without
         * it the resolution is still real but its meaning in frequency is
         * unknown, and saying so beats printing a number from a default. */
        double lsb_per_hz = hw_cal_lsb_per_hz();
        if (lsb_per_hz > 0.0) {
            /* TWO STEPS, AND THEY ARE NOT THE SAME NUMBER.
            *
            * The control value is 24-bit on every path — that is what the loop
            * commands and what the fine carry delivers on average.
            *
            * The physical output resolution depends on the active PWM mode:
            * DITH averages the full 24-bit value, while plain PWM moves in
            * whole PWM counts. See gpsdo_dac_output_steps().
            */
            uint32_t osteps = gpsdo_dac_output_steps();
            uint8_t  obits  = cli_exact_bits(osteps);   /* 0 = not a power of 2 */
            char lbl[16];
            if (obits) snprintf(lbl, sizeof(lbl), "%u-bit", (unsigned)obits);
            else       snprintf(lbl, sizeof(lbl), "%lu steps", (unsigned long)osteps);
            double hz_ctl = (1.0 / lsb_per_hz) / 256.0;              /* 24-bit  */
            double hz_out = (1.0 / lsb_per_hz) * 65536.0
                          / (double)osteps;
            dtostrf(hz_ctl * 1e6, -1, 3, b1);
            cli_frac_exp(b2, sizeof(b2), hz_ctl / 1.0e7);
            snprintf(l, sizeof(l), "  step: control 24-bit 1 LSB = %s uHz = %s",
                     b1, b2);
            cli_putln(l);
            dtostrf(hz_out * 1e6, -1, 3, b1);
            cli_frac_exp(b2, sizeof(b2), hz_out / 1.0e7);
            snprintf(l, sizeof(l), "        output %-9s 1 LSB = %s uHz = %s",
                     lbl, b1, b2);
            cli_putln(l);
            if (osteps < (1UL << 24)) {
                snprintf(l, sizeof(l),
                         "        (%s resolves %s; finer requests reach the pin"
                         " as a", gpsdo_dac_path_name(g_dac_path), lbl);
                cli_putln(l);
                cli_putln("         time average, not as one step)");
            }
            dtostrf(lsb_per_hz, -1, 0, b1);
            snprintf(l, sizeof(l), "        plant %s LSB/Hz (from CT)", b1);
            cli_putln(l);
        } else {
            cli_putln("  step: run CT first - plant gain unknown, so the");
            cli_putln("        resolution cannot be stated in Hz");
        }

        if (gpsdo_dac_fine_available()) {
            cli_putln("  fine: ACTIVE - sub-LSB corrections are applied, not");
            cli_putln("        truncated. Coarse writes (CT, LC, SP, holdover,");
            cli_putln("        ramps) clear the fraction by design.");
        } else {
            cli_putln("  fine: inactive - the output resolves 16 bits, so the");
            cli_putln("        fraction is carried but rounded away on the pin.");
        }
        return;
    }


    /* ---- help; "H TZ" for the one command that needs more than a line ---- */
    if (cli_ieq(verb, "H") || cli_ieq(verb, "?")) {
        if (arg && cli_ieq(arg, "TZ")) print_help_tz();
        else                           print_help();
        return;
    }

    /* ---- flush ---- */
    if (cli_ieq(verb, "F")) {
        if (xSemaphoreTake(xFreqMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            gFreq.flush_requested = true;
            xSemaphoreGive(xFreqMutex);
        }
        cli_putln("Ring buffers flush requested");
        return;
    }

    /* ---- CT: centre PWM + measure plant K -------------------------- */
    if (cli_ieq(verb, "CT")) {
        if (g_pps_timing_transition) { cli_reject("CT: wait for PPS timing adjustment to finish."); return; }
        xEventGroupSetBits(xSysEvents, EVT_NEED_CT);
        cli_putln("CT: plant calibration started (~3 min, 3 PWM points)");
        cli_putln("Measures PWM centre and K (Hz/LSB); hardware calibration is auto-saved.");
        return;
    }

#ifdef GPSDO_LTIC
    /* ---- LC: LTIC self-calibration (ns_per_volt, reference_voltage_v, range_ns) ---- */
    if (cli_ieq(verb, "LC")) {
        if (g_pps_timing_transition) { cli_reject("LC: wait for PPS timing adjustment to finish."); return; }
        const bool reanchor = arg != NULL && cli_ieq(arg, "R");
        if (arg != NULL && !reanchor) {
            cli_putln("LC: use LC to retain the anchor, or LC R to determine a new anchor.");
            return;
        }
        if (g_calib_active || (xEventGroupGetBits(xSysEvents) &
                              (EVT_NEED_CT | EVT_NEED_LTIC_CAL))) {
            cli_putln("LC: calibration already requested or running.");
            return;
        }
        /* LC steers the PWM to hit a target phase-sweep rate, and to know how far
         * to steer it needs K — the Hz-per-LSB slope that CT measures. Without it
         * the loop falls back to a generic 3000 LSB/Hz, which on a real board is
         * wrong by whatever factor its OCXO differs by. The result is not
         * obviously broken, just quietly off: one board reported ns_per_volt
         * 1592.8 before CT and 921.2 after, a factor of 1.7, with nothing to
         * suggest the first was suspect. Warn rather than refuse — a re-run of LC
         * after CT is cheap, and there are legitimate reasons to sweep first. */
        if (!hw_cal_k_valid()) {
            cli_putln("LC: WARNING — no CT calibration yet, so the sweep will use a");
            cli_putln("    generic VCO slope and the result may be off by a large factor.");
            cli_putln("    Run 'CT' first, then 'LC'. Continuing anyway.");
        }
        /* Set both bits in one operation; Control consumes the mode once. */
        xEventGroupSetBits(xSysEvents, EVT_NEED_LTIC_CAL |
                           (reanchor ? EVT_LTIC_REANCHOR : 0u));
        cli_putln(reanchor ? "LC: calibration requested; determine a new anchor."
                          : "LC: calibration requested; retain existing anchor if calibrated.");
        cli_putln("Measures sensitivity and range; saves only if calibration passes.");
#ifdef GPSDO_PPS_CAPTURE
        cli_putln("Also measures digital PPS delays at LRV during the same sweep.");
#endif
        return;
    }
#endif

#ifdef GPSDO_UBX_CONFIG
    /* ---- PPT: independent persistent automatic and manual offsets ---- */
    if (cli_ieq(verb, "PPT")) {
        bool automatic = g_ppt_auto;
        int32_t manual = g_ppt_manual_ns;
        bool query = arg == nullptr;
        if (arg) {
            char *value = strchr(arg, ' ');
            if (value) {
                *value++ = '\0';
                while (*value == ' ') ++value;
            }
            if (cli_ieq(arg, "AUTO")) {
                if (!value || !*value) query = true;
                else if (cli_ieq(value, "0") || cli_ieq(value, "1")) automatic = *value == '1';
                else { cli_reject("PPT AUTO: use 0 or 1."); return; }
            } else {
                char *end = nullptr;
                const long ns = strtol(arg, &end, 10);
                if (value || end == arg || *end != '\0' || ns < -PPT_MANUAL_LIMIT_NS || ns > PPT_MANUAL_LIMIT_NS) {
                    cli_reject("PPT: signed integer -5000..5000 ns; negative advances GPSPPS.");
                    return;
                }
                manual = (int32_t)ns;
            }
        }
        if (query) {
            if (!gpsdo_pps_timing_query()) cli_reject("PPT: another PPS timing request is running.");
            return;
        }
        /* Prevent a setting change from racing LC or an ongoing TP5 write.
         * Control defers all changes while this same short-lived reservation
         * protects the settings record, including flash verification. */
        const CliLticEditGuard guard(true, true);
        if (!guard.allowed() || g_warmup_active || gpsdo_pps_timing_busy() ||
            (xEventGroupGetBits(xSysEvents) & (EVT_ARM_PICDIV | EVT_TUNNEL_MODE))) {
            cli_reject("PPT: busy; wait for warmup, calibration, divider arming or timing adjustment to finish.");
            return;
        }
        const bool old_auto = g_ppt_auto;
        const int32_t old_manual = g_ppt_manual_ns;
        if (automatic != old_auto || manual != old_manual) {
            g_ppt_auto = automatic;
            g_ppt_manual_ns = manual;
            if (!settings_save_partial(SET_PPT)) {
                g_ppt_auto = old_auto;
                g_ppt_manual_ns = old_manual;
                cli_reject("PPT: saving failed; previous settings retained.");
                return;
            }
            cli_putln("PPT: settings saved.");
        } else {
            cli_putln("PPT: settings unchanged.");
        }
        gpsdo_pps_timing_retry();
        if (!gpsdo_pps_timing_supported())
            cli_putln("PPT: timing adjustment disabled; settings retained for a compatible receiver.");
        else if (gpsdo_pps_timing_check_update(gpsdo_pps_timing_plan(hw_cal_pps_timing()).receiver_ns))
            cli_putln("PPT: timing offset will be applied when the GPS reference is ready; use PPT to check.");
        return;
    }
#endif

    /* ---- PPL: calibrated digital delays, not live TIM3 captures ---- */
    if (cli_ieq(verb, "PPL")) {
        if (arg) { cli_reject("PPL: no argument required."); return; }
        const PpsTimingCal_t cal = hw_cal_pps_timing();
        if (!cal.picpps_valid && !cal.utcpps_valid) {
            cli_putln("Digital PPS timing calibration: unavailable; run LC with digital capture enabled.");
            return;
        }
        char lrv[24], picpps[24], utcpps[24];
        static char report[240];
        cli_fmt_fixed(lrv, sizeof(lrv), cal.reference_voltage_v, 4);
        if (cal.picpps_valid) cli_fmt_fixed(picpps, sizeof(picpps), cal.picpps_delay_ns, 1, true);
        else snprintf(picpps, sizeof(picpps), "unavailable");
        if (cal.utcpps_valid) cli_fmt_fixed(utcpps, sizeof(utcpps), cal.utcpps_delay_ns, 1, true);
        else snprintf(utcpps, sizeof(utcpps), "unavailable");
        snprintf(report, sizeof(report),
                 "Digital PPS timing calibration at LRV %s V (%s)\r\n"
                 "  PICPPS - GPSPPS: %s%s\r\n"
                 "  UTCPPS - GPSPPS: %s%s",
                 lrv, cal.saved ? "saved" : "RAM only", picpps, cal.picpps_valid ? " ns" : "",
                 utcpps, cal.utcpps_valid ? " ns" : "");
        cli_putln(report);
        return;
    }

    /* ---- PPD: read-only digital PPS delay ---- */
    if (cli_ieq(verb, "PPD")) {
        if (arg) { cli_reject("PPD: no argument required."); return; }
#ifdef GPSDO_PPS_CAPTURE
        const PpsCaptureStatus pps = gpsdo_pps_capture_status();
        if (!pps.timer_hz) { cli_reject("PPD: digital PPS measurement unavailable."); return; }
        char line[128];
        char resolution[24], delay[24];
        cli_fmt_fixed(resolution, sizeof(resolution), 1e9 / pps.timer_hz, 2);
        snprintf(line, sizeof(line), "Digital PPS measurement (%s ns/tick)", resolution);
        cli_putln(line);
        const PpsCapturePathStatus *paths[] = {&pps.picpps, &pps.utcpps};
        const char *names[] = {"PICPPS", "UTCPPS"};
        for (unsigned i = 0; i < 2; ++i) {
            const PpsCapturePathStatus &path = *paths[i];
            if (path.fresh) {
                cli_fmt_fixed(delay, sizeof(delay), path.delay_ticks * (1e9 / pps.timer_hz), 1, true);
                snprintf(line, sizeof(line), "  %s - GPSPPS: %s ns (%+ld ticks, age %lu ms)",
                         names[i], delay, (long)path.delay_ticks, (unsigned long)path.age_ms);
            } else {
                snprintf(line, sizeof(line), "  %s: no fresh PPS pair within +/-100 us.", names[i]);
            }
            cli_putln(line);
            snprintf(line, sizeof(line), "    Edges: %lu; valid pairs: %lu; unpaired: %lu",
                     (unsigned long)path.edges, (unsigned long)path.pairs, (unsigned long)path.unpaired);
            cli_putln(line);
        }
        snprintf(line, sizeof(line), "  GPSPPS edges: %lu; overcaptures: %lu; timing faults: %lu",
                 (unsigned long)pps.gpspps_edges, (unsigned long)pps.overcaptures, (unsigned long)pps.timing_faults);
        cli_putln(line);
#else
        cli_reject("PPD: digital PPS measurement not compiled (GPSDO_PPS_CAPTURE).");
#endif
        return;
    }

    /* ---- TLM: optional telemetry sections ---- */
    if (cli_ieq(verb, "TLM")) {
        char *section = arg;
        char *value = NULL;
        if (section) {
            char *sep = strchr(section, ' ');
            if (sep) {
                *sep = '\0';
                value = sep + 1;
                while (*value == ' ') ++value;
                if (!*value) value = NULL;
            }
            if (!cli_ieq(section, "PPD") ||
                (value && !cli_ieq(value, "0") && !cli_ieq(value, "1"))) {
                cli_reject("TLM: use TLM [PPD [0|1]].");
                return;
            }
        }
#if defined(GPSDO_LTIC) && defined(GPSDO_PPS_CAPTURE)
        if (value) gpsdo_pps_sync_report_set(cli_ieq(value, "1"));
        cli_putln(gpsdo_pps_sync_report_enabled()
                  ? "PPD telemetry: enabled."
                  : "PPD telemetry: disabled.");
#else
        if (section) cli_reject("TLM PPD: requires LTIC and digital PPS capture.");
        else cli_putln("No optional telemetry sections available.");
#endif
        return;
    }

    /* ---- tunnel mode ---- */
    if (cli_ieq(verb, "T")) {
        if (gpsdo_pps_timing_busy()) {
            cli_reject("T: wait for PPS timing adjustment to finish.");
            return;
        }
        /* Optional baud: "T 115200" reopens the GPS UART at that rate for the
         * bridge AND keeps it afterwards — needed when u-center reconfigures
         * the receiver's port speed (the firmware must follow to keep parsing
         * NMEA after the session). USB CDC itself has no real baud rate, so
         * only the GPS side matters. Bridge always runs on USB (Serial); with
         * Bluetooth enabled, CLI and telemetry stay on BT undisturbed. */
        extern volatile uint32_t g_tunnel_baud;
        g_tunnel_baud = 0;
        if (arg != NULL) {
            long b = atol(arg);
            if (b >= 4800 && b <= 921600) {
                g_tunnel_baud = (uint32_t)b;
                cli_puts("Tunnel GPS baud: "); cli_putint((int)b); cli_putln("");
            } else {
                cli_putln("T: baud 4800..921600 (or no arg = keep current)");
                return;
            }
        }
        xEventGroupSetBits(xSysEvents, EVT_TUNNEL_MODE);
        cli_putln("Switching to GPS tunnel mode (bridge on USB)");
        return;
    }

    /* ---- reporting format ---- */
    if (cli_ieq(verb, "RH")) {
        xEventGroupClearBits(xSysEvents, EVT_REPORT_TAB);
        cli_putln("Switching to Human Readable reporting");
        return;
    }
    if (cli_ieq(verb, "RD")) {
        xEventGroupSetBits(xSysEvents, EVT_REPORT_TAB);
        cli_putln("Switching to Tab Delimited reporting");
        return;
    }
    if (cli_ieq(verb, "RP")) {
        g_report_paused = true;
        cli_putln("Reports paused (type RR to resume)");
        return;
    }
    if (cli_ieq(verb, "RR")) {
        g_report_paused = false;
        cli_putln("Reports resumed");
        return;
    }

    /* ---- holdover / disciplined ---- */
    if (cli_ieq(verb, "MH")) {
        if (xSemaphoreTake(xCtrlMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            gCtrl.holdover_mode = true;
            gCtrl.holdover_auto = false;   /* manual override — clear auto flag */
            xSemaphoreGive(xCtrlMutex);
        }
        cli_putln("Switching to Holdover Mode (manual)");
        return;
    }
    if (cli_ieq(verb, "MD")) {
        if (xSemaphoreTake(xCtrlMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            gCtrl.holdover_mode = false;
            gCtrl.holdover_auto = false;   /* clear auto flag too */
            xSemaphoreGive(xCtrlMutex);
        }
        cli_putln("Switching to Disciplined Mode");
        return;
    }

    /* ---- arm picDIV ---- */
    if (cli_ieq(verb, "AP")) {
        if (g_pps_timing_transition) { cli_reject("AP: wait for PPS timing adjustment to finish."); return; }
#ifdef GPSDO_PICDIV
        xEventGroupSetBits(xSysEvents, EVT_ARM_PICDIV);
        cli_putln("picDIV arm requested (1.0-1.2s output gap, then syncs to 1PPS)");
        /* The phase-discipline loops re-arm automatically when detector
         * state shows that divider synchronisation has been lost. */
        cli_putln("Note: LA 11-13 hold divider phase and re-arm automatically.");
        cli_putln("LA 0 does not actively hold divider phase after a manual arm.");
#else
        cli_putln("picDIV support not compiled in (GPSDO_PICDIV)");
#endif
        return;
    }

    /* ---- PWM adjustments ---- */
    /* Block manual PWM nudges while a calibration is sweeping: LC/CT drive
     * PWM themselves and measure the response, so a manual step corrupts the
     * slope/range measurement. One guard covers up1/up10/dp1/dp10/SP. */
    if (cli_ieq(verb, "up1") || cli_ieq(verb, "up10") ||
        cli_ieq(verb, "dp1") || cli_ieq(verb, "dp10") || cli_ieq(verb, "SP")) {
        if (g_calib_active) {
            cli_putln("Busy: calibration in progress — PWM change ignored (wait for LC/CT to finish).");
            return;
        }
    }

    if (cli_ieq(verb, "up1")) {
        if (xSemaphoreTake(xCtrlMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            if (gCtrl.pwm_output < 65535) gCtrl.pwm_output++;
            gpsdo_dac_write16(gCtrl.pwm_output);
            xSemaphoreGive(xCtrlMutex);
        }
        cli_puts("PWM+1: "); cli_putint(gCtrl.pwm_output);
        return;
    }
    if (cli_ieq(verb, "up10")) {
        if (xSemaphoreTake(xCtrlMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            if (gCtrl.pwm_output <= 65525) gCtrl.pwm_output += 10;
            gpsdo_dac_write16(gCtrl.pwm_output);
            xSemaphoreGive(xCtrlMutex);
        }
        cli_puts("PWM+10: "); cli_putint(gCtrl.pwm_output);
        return;
    }
    if (cli_ieq(verb, "dp1")) {
        if (xSemaphoreTake(xCtrlMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            if (gCtrl.pwm_output > 1) gCtrl.pwm_output--;
            gpsdo_dac_write16(gCtrl.pwm_output);
            xSemaphoreGive(xCtrlMutex);
        }
        cli_puts("PWM-1: "); cli_putint(gCtrl.pwm_output);
        return;
    }
    if (cli_ieq(verb, "dp10")) {
        if (xSemaphoreTake(xCtrlMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
            if (gCtrl.pwm_output >= 11) gCtrl.pwm_output -= 10;
            gpsdo_dac_write16(gCtrl.pwm_output);
            xSemaphoreGive(xCtrlMutex);
        }
        cli_puts("PWM-10: "); cli_putint(gCtrl.pwm_output);
        return;
    }

    /* ---- SP <n> ---- */
    /* ---- SP <n> ---- */
    if (cli_ieq(verb, "SP")) {
        uint16_t new_pwm;
        if (arg == NULL) {
            /* Preserve the historical no-argument behaviour: restore the
             * compiled default, but now make that change durable as well. */
            new_pwm = DEFAULT_PWM_OUTPUT;
        } else {
            long v = atol(arg);
            if (v < 1 || v > 65535) {
                cli_reject("SP: value must be 1..65535");
                return;
            }
            new_pwm = (uint16_t)v;
        }

        uint16_t old_pwm;
        if (xSemaphoreTake(xCtrlMutex, portMAX_DELAY) != pdTRUE) {
            cli_putln("SP: control state unavailable");
            return;
        }

        old_pwm = gCtrl.pwm_output;
        if (new_pwm == old_pwm) {
            xSemaphoreGive(xCtrlMutex);
            char msg[64];
            snprintf(msg, sizeof(msg), "SP: %u - unchanged", (unsigned)old_pwm);
            cli_putln(msg);
            return;
        }

        gCtrl.pwm_output = new_pwm;
        gpsdo_dac_write16(new_pwm);
        xSemaphoreGive(xCtrlMutex);

        char msg[96];
        if (live_store_save_pwm_now(new_pwm)) {
            snprintf(msg, sizeof(msg), "SP: %u -> %u - saved",
                     (unsigned)old_pwm, (unsigned)new_pwm);
            cli_putln(msg);
        } else {
            if (xSemaphoreTake(xCtrlMutex, portMAX_DELAY) == pdTRUE) {
                gCtrl.pwm_output = old_pwm;
                gpsdo_dac_write16(old_pwm);
                xSemaphoreGive(xCtrlMutex);
            }
            snprintf(msg, sizeof(msg),
                     "SP: %u -> %u - SAVE FAILED; restored %u",
                     (unsigned)old_pwm, (unsigned)new_pwm,
                     (unsigned)old_pwm);
            cli_putln(msg);
        }
        return;
    }

    /* ---- LA <0-12> ---- */
    if (cli_ieq(verb, "LA")) {
        const uint8_t old_algo = gCtrl.active_algo;
        if (arg == NULL) {
            cli_puts("Algorithm: "); cli_putint(gCtrl.active_algo);
        } else {
            int v = atoi(arg);

#ifdef GPSDO_LTIC
            /* Phase algorithms are not selectable without a trustworthy LTIC
             * detector calibration. Refuse locally instead of allowing a loop
             * to steer from an uncalibrated/floating phase input. */
            if ((v == 11 || v == 12 || v == 13) && !hw_cal_ltic_valid()) {
                char msg[96];
                snprintf(msg, sizeof(msg),
                         "LA %d: unavailable - LTIC calibration missing or invalid; run LC first.",
                         v);
                cli_reject(msg);
                return;
            }
#endif

            if ((v == 0 || v == 11 || v == 12 || v == 13) &&
                (uint8_t)v == old_algo) {
                char msg[48];
                snprintf(msg, sizeof(msg), "LA: algorithm %u - unchanged",
                         (unsigned)old_algo);
                cli_putln(msg);
                return;
            }
            if (v == 11) {
#ifdef GPSDO_LTIC
                /* Algo 11 = LTIC-Lars continuous PI. Shares the LTIC detector
                 * calibration; gain auto-derives from CT unless set with LG. */
                /* Restore this algorithm's saved private tuning before activation. */
                gpsdo_algo_config_load(11u);
                if (xSemaphoreTake(xCtrlMutex, portMAX_DELAY) == pdTRUE) {
                    gCtrl.active_algo = 11;
                    xSemaphoreGive(xCtrlMutex);
                }
                cli_putln("Algorithm: 11 (LTIC-Lars continuous PI)");
                cli_warn_ltic_cal();
                cli_putln("Watch trend: ACQ (freq-led) / PLL (phase) / LOCK (locked).");
#else
                cli_putln("LA 11 needs GPSDO_LTIC enabled at build time.");
#endif
            } else if (v == 12) {
                /* Algo 12 needs the phase detector, like 10 and 11. It was first
                 * written to fall back to the frequency counter on boards without
                 * one; that fallback integrated quantisation noise into a random
                 * walk and destroyed the lock, so it is gone. Refuse rather than
                 * run something that cannot work. */
#ifndef GPSDO_LTIC
                cli_reject("LA 12: needs the LTIC phase detector "
                           "(enable GPSDO_LTIC and run LC)");
                return;
#endif
                /* Restore this algorithm's saved private tuning before activation. */
                gpsdo_algo_config_load(12u);
                if (xSemaphoreTake(xCtrlMutex, portMAX_DELAY) == pdTRUE) {
                    gCtrl.active_algo = 12;
                    xSemaphoreGive(xCtrlMutex);
                }
                cli_putln("Algorithm: 12 (multi-level accumulator, after MIS42N)");
                /* Guarded even though the #ifndef above already returned: the
                 * preprocessor removes that return, not this call, so without
                 * the guard a counter-only build fails to compile here. */
#ifdef GPSDO_LTIC
                cli_warn_ltic_cal();
#endif
                cli_putln("No LTC to set: the error picks its own averaging time.");
                cli_putln("UNTUNED - per-level limits are not yet measured.");
            } else if (v == 13) {
                /* Algo 13 estimates the phase, so it needs the detector too. */
#ifndef GPSDO_LTIC
                cli_reject("LA 13: needs the LTIC phase detector "
                           "(enable GPSDO_LTIC and run LC)");
                return;
#endif
                gpsdo_algo_config_load(13u);
                if (xSemaphoreTake(xCtrlMutex, portMAX_DELAY) == pdTRUE) {
                    gCtrl.active_algo = 13;
                    xSemaphoreGive(xCtrlMutex);
                }
                cli_putln("Algorithm: 13 (Kalman: phase, frequency, aging)");
#ifdef GPSDO_LTIC
                cli_warn_ltic_cal();
#endif
                cli_putln("R and Q are measured, not set. KT is the only knob "
                          "(phase horizon, default 100 s).");
                cli_putln("Holdover is automatic: no phase, no update, keeps "
                          "steering from the model.");
            } else if (v == 0) {
                if (xSemaphoreTake(xCtrlMutex, portMAX_DELAY) == pdTRUE) {
                    gCtrl.active_algo = (uint8_t)v;
                    xSemaphoreGive(xCtrlMutex);
                }
                cli_puts("Algorithm: "); cli_putint(v);
            } else {
                cli_reject("LA: supported algorithms are 0, 11, 12 and 13");
            }
        }
        if (arg != NULL && !s_cli_rejected && gCtrl.active_algo != old_algo) {
            const uint8_t new_algo = gCtrl.active_algo;
            char msg[80];

            /* LA persists only the selection/common record. The algorithm's
             * private record was merely loaded above; do not rewrite it for fun. */
            if (gpsdo_algo_save_selection(new_algo)) {
                snprintf(msg, sizeof(msg), "LA: %u -> %u - saved",
                         (unsigned)old_algo, (unsigned)new_algo);
                cli_putln(msg);
            } else {
                if (xSemaphoreTake(xCtrlMutex, portMAX_DELAY) == pdTRUE) {
                    gCtrl.active_algo = old_algo;
                    xSemaphoreGive(xCtrlMutex);
                }
                snprintf(msg, sizeof(msg),
                         "LA: %u -> %u - SAVE FAILED; restored %u",
                         (unsigned)old_algo, (unsigned)new_algo,
                         (unsigned)old_algo);
                cli_putln(msg);
            }
        }
        return;
    }

    /* Reserve only writes; read-only queries remain available throughout CT/LC. */
    const bool ltic_edit = arg != NULL &&
        (cli_ieq(verb, "LNV") || cli_ieq(verb, "LRV") || cli_ieq(verb, "LZO") ||
         cli_ieq(verb, "LRN") || cli_ieq(verb, "LPOL"));
    const CliLticEditGuard ltic_edit_guard(ltic_edit);
    if (!ltic_edit_guard.allowed()) {
        cli_reject(g_pps_timing_transition
            ? "Busy: wait for PPS timing adjustment to finish before changing LTIC calibration."
            : "Busy: calibration requested or running; wait for CT/LC to finish before changing LTIC calibration.");
        return;
    }

    /* ====================================================================
     * Shared LTIC detector calibration commands.
     *
     * These commands show or update persisted hardware-calibration values used
     * by the common LTIC timing path. A small helper handles the repeated
     * "show if no argument, otherwise set with range check" pattern.
     * ==================================================================== */
    {
        /* table-free dispatch: each verb maps to a float* and a range */
        float *fp = NULL; float lo = 0, hi = 0; const char *lbl = NULL;
        if      (cli_ieq(verb,"LNV")) { fp=&g_ltic_cal.ns_per_volt;     lo=0;     hi=1e6f;    lbl="ns_per_volt"; }
        else if (cli_ieq(verb,"LRV") || cli_ieq(verb,"LZO")) {
            /* LZO is the legacy spelling; new help and LL use LRV. */
            fp=&g_ltic_cal.reference_voltage_v; lo=0; hi=3.3f; lbl="reference_voltage[V]";
        }
        if (fp) {
            if (arg == NULL) { cli_puts(lbl); cli_puts("="); cli_putfloat(*fp, 6); }
            else {
                double v = atof(arg);
                if (v >= lo && v <= hi) {
                    if (*fp != (float)v) {
                        hw_cal_ltic_clear_timing();
                        hw_cal_pps_clear();
                    }
                    *fp = (float)v;
                    cli_puts(lbl); cli_puts("="); cli_putfloat((float)v, 6);
                }
                else { cli_puts(verb); cli_putln(": out of range"); }
            }
            return;
        }
    }
    /* ---- LPOL [-1/0/1] — PWM→phase polarity (0=not set, loop holds) ---- */
    if (cli_ieq(verb, "LRN")) {
        if (arg == NULL) {
            cli_puts("range_ns=");
            cli_putfloat(g_ltic_cal.range_ns, 6);
            cli_putln("");
        } else {
            double v = atof(arg);
            if (v > 0.0 && v <= 1.0e9) {
                if (xSemaphoreTake(xCtrlMutex, pdMS_TO_TICKS(50)) == pdTRUE) {
                    if (g_ltic_cal.range_ns != (float)v) {
                        hw_cal_ltic_clear_timing();
                        hw_cal_pps_clear();
                    }
                    g_ltic_cal.range_ns = (float)v;
                    xSemaphoreGive(xCtrlMutex);
                    cli_puts("range_ns=");
                    cli_putfloat((float)v, 6);
                    cli_putln("");
                    if (!hw_cal_save())
                        cli_putln("LRN: range changed in RAM but hardware-calibration save failed");
                } else {
                    cli_putln("LRN: busy");
                }
            } else {
                cli_reject("LRN: detector range in ns, >0");
            }
        }
        return;
    }
    if (cli_ieq(verb, "WU")) {
        if (arg == NULL) {
            cli_puts("warmup="); cli_putln(g_warmup_enable ? "1 (on)" : "0 (off)");
        } else {
            int v = atoi(arg);
            if (v == 0 || v == 1) { g_warmup_enable = (v != 0); cli_puts("warmup="); cli_putint(v); cli_putln("");
                                    cli_autosaved(SET_FLAGS, "FLAGS: WU/SPL/SAW/SV/BL"); }
            else cli_putln("WU: 0 (skip warmup) or 1 (warm up on boot)");
        }
        return;
    }
    if (cli_ieq(verb, "SPL")) {
        /* the boot animation on/off. Off = philistine mode: title + credits,
         * two seconds, no art. On = the full oscillators-into-lock show. */
        if (arg == NULL) {
            cli_puts("splash="); cli_putln(g_splash_enable ? "1 (animated)" : "0 (static)");
        } else {
            int v = atoi(arg);
            if (v == 0 || v == 1) { g_splash_enable = (v != 0); cli_puts("splash="); cli_putint(v); cli_putln("");
                                    cli_autosaved(SET_FLAGS, "FLAGS: WU/SPL/SAW/SV/BL"); }
            else cli_putln("SPL: 0 (static title only) or 1 (boot animation)");
        }
        return;
    }
    if (cli_ieq(verb, "LPOL")) {
        if (arg == NULL) {
            cli_puts("polarity="); cli_putint(g_ltic_cal.polarity);
            /* NOT "(auto)". All three LTIC loops treat 0 as REFUSE TO RUN and
             * print a line asking for it to be set; calling that auto told the
             * operator the firmware would work it out, which is the one thing
             * it will not do. LC measures the polarity — that is the "auto"
             * that exists, and it has to be run. */
            cli_putln(g_ltic_cal.polarity == 0 ? " (not set - loop holds)" : "");
        } else {
            int v = atoi(arg);
            if (v == -1 || v == 0 || v == 1) {
                if (g_ltic_cal.polarity != (int8_t)v) {
                    hw_cal_ltic_clear_timing();
                    hw_cal_pps_clear();
                }
                g_ltic_cal.polarity = (int8_t)v;
                cli_puts("polarity="); cli_putint(v);
            }
            else cli_reject("LPOL: -1, 0 (not set), or 1");
        }
        if (arg != NULL && !s_cli_rejected && !hw_cal_save())
            cli_putln("LPOL: changed in RAM but hardware-calibration save failed");
        return;
    }

    /* ---- LTIC-Lars (algo 11) parameters ---- */
    if (cli_ieq(verb, "LG")) {                 /* gain: 0=auto from CT, else manual */
        char t[112], a[24], b[24];
        if (arg == NULL) {
            cli_fmt_fixed(a, sizeof(a), (double)g_lars.gain, 3);
            snprintf(t, sizeof(t), "gain=%s%s", a,
                     g_lars.gain <= 0.0f ? " (auto from CT calibration)" : " LSB/ns");
            cli_putln(t);
        } else {
            if (!cli_require_active_algo(verb, 11u)) return;
            double v = atof(arg);
            if (v < 0.0 || v > 10000.0) {
                cli_reject("LG: 0..10000 (0=auto from CT, else manual VCO gain)");
                return;
            }

            float oldv, newv = (float)v;
            int r = cli_persist_change(&g_lars.gain, &newv, sizeof(newv),
                                       algo11_store_save, &oldv);
            cli_fmt_fixed(a, sizeof(a), (double)oldv, 3);
            cli_fmt_fixed(b, sizeof(b), (double)newv, 3);
            if (r == CLI_PERSIST_UNCHANGED)
                snprintf(t, sizeof(t), "LG: %s%s - unchanged", a,
                         oldv <= 0.0f ? " (auto from CT)" : " LSB/ns");
            else if (r == CLI_PERSIST_SAVED)
                snprintf(t, sizeof(t), "LG: %s -> %s LSB/ns - saved%s",
                         a, b, newv <= 0.0f ? " (auto from CT)" : "");
            else
                snprintf(t, sizeof(t),
                         "LG: %s -> %s LSB/ns - SAVE FAILED; restored %s",
                         a, b, a);
            cli_putln(t);
        }
        return;
    }
    if (cli_ieq(verb, "LD")) {                 /* damping */
        char t[96], a[24], b[24];
        if (arg == NULL) {
            cli_fmt_fixed(a, sizeof(a), (double)g_lars.damping, 3);
            snprintf(t, sizeof(t), "damping=%s", a);
            cli_putln(t);
        } else {
            if (!cli_require_active_algo(verb, 11u)) return;
            double v = atof(arg);
            if (!(v > 0.0 && v <= 1000.0)) {
                cli_reject("LD: 0..1000 (loop damping)");
                return;
            }

            float oldv, newv = (float)v;
            int r = cli_persist_change(&g_lars.damping, &newv, sizeof(newv),
                                       algo11_store_save, &oldv);
            cli_fmt_fixed(a, sizeof(a), (double)oldv, 3);
            cli_fmt_fixed(b, sizeof(b), (double)newv, 3);
            if (r == CLI_PERSIST_UNCHANGED)
                snprintf(t, sizeof(t), "LD: %s - unchanged", a);
            else if (r == CLI_PERSIST_SAVED)
                snprintf(t, sizeof(t), "LD: %s -> %s - saved", a, b);
            else
                snprintf(t, sizeof(t),
                         "LD: %s -> %s - SAVE FAILED; restored %s", a, b, a);
            cli_putln(t);
        }
        return;
    }
    if (cli_ieq(verb, "LTC")) {                /* time constant [s] */
        char t[96];
        if (arg == NULL) {
            snprintf(t, sizeof(t), "time_const_s=%u", (unsigned)g_lars.time_const_s);
            cli_putln(t);
        } else {
            if (!cli_require_active_algo(verb, 11u)) return;
            long v = atol(arg);
            if (v < 1 || v > 600) {
                cli_reject("LTC: 1..600 s (loop time constant)");
                return;
            }

            uint16_t oldv, newv = (uint16_t)v;
            int r = cli_persist_change(&g_lars.time_const_s, &newv, sizeof(newv),
                                       algo11_store_save, &oldv);
            if (r == CLI_PERSIST_UNCHANGED)
                snprintf(t, sizeof(t), "LTC: %u s - unchanged", (unsigned)oldv);
            else if (r == CLI_PERSIST_SAVED)
                snprintf(t, sizeof(t), "LTC: %u -> %u s - saved",
                         (unsigned)oldv, (unsigned)newv);
            else
                snprintf(t, sizeof(t),
                         "LTC: %u -> %u s - SAVE FAILED; restored %u",
                         (unsigned)oldv, (unsigned)newv, (unsigned)oldv);
            cli_putln(t);
        }
        return;
    }
    if (cli_ieq(verb, "LFD")) {                /* filter divisor */
        char t[96];
        if (arg == NULL) {
            snprintf(t, sizeof(t), "filter_div=%u", (unsigned)g_lars.filter_div);
            cli_putln(t);
        } else {
            if (!cli_require_active_algo(verb, 11u)) return;
            long v = atol(arg);
            if (v < 1 || v > 100) {
                cli_reject("LFD: 1..100 (pre-filter = time_const / this)");
                return;
            }

            uint8_t oldv, newv = (uint8_t)v;
            int r = cli_persist_change(&g_lars.filter_div, &newv, sizeof(newv),
                                       algo11_store_save, &oldv);
            if (r == CLI_PERSIST_UNCHANGED)
                snprintf(t, sizeof(t), "LFD: %u - unchanged", (unsigned)oldv);
            else if (r == CLI_PERSIST_SAVED)
                snprintf(t, sizeof(t), "LFD: %u -> %u - saved",
                         (unsigned)oldv, (unsigned)newv);
            else
                snprintf(t, sizeof(t),
                         "LFD: %u -> %u - SAVE FAILED; restored %u",
                         (unsigned)oldv, (unsigned)newv, (unsigned)oldv);
            cli_putln(t);
        }
        return;
    }
    if (cli_ieq(verb, "LTO")) {                /* TIC offset (phase target) [V] */
        char t[128], a[24], b[24];
        if (arg == NULL) {
            cli_fmt_fixed(a, sizeof(a), adc_to_v(g_lars.tic_offset), 4);
            snprintf(t, sizeof(t), "tic_offset=%s V (%u counts)",
                     a, (unsigned)g_lars.tic_offset);
            cli_putln(t);
        } else {
            if (!cli_require_active_algo(verb, 11u)) return;
            double v = atof(arg);
            if (v >= 0.0 && v <= ADC_FULL_SCALE_V) {
                uint16_t oldv, newv = v_to_adc(v);
                int r = cli_persist_change(&g_lars.tic_offset, &newv, sizeof(newv),
                                           algo11_store_save, &oldv);
                cli_fmt_fixed(a, sizeof(a), adc_to_v(oldv), 4);
                cli_fmt_fixed(b, sizeof(b), adc_to_v(newv), 4);
                if (r == CLI_PERSIST_UNCHANGED)
                    snprintf(t, sizeof(t), "LTO: %s V (%u counts) - unchanged",
                             a, (unsigned)oldv);
                else if (r == CLI_PERSIST_SAVED)
                    snprintf(t, sizeof(t),
                             "LTO: %s -> %s V (%u -> %u counts) - saved",
                             a, b, (unsigned)oldv, (unsigned)newv);
                else
                    snprintf(t, sizeof(t),
                             "LTO: %s -> %s V - SAVE FAILED; restored %s V",
                             a, b, a);
                cli_putln(t);
            } else if (v > ADC_FULL_SCALE_V && v <= 4095.0) {
                char fs[16], fv[16];
                cli_fmt_fixed(fs, sizeof(fs), ADC_FULL_SCALE_V, 3);
                cli_fmt_fixed(fv, sizeof(fv), adc_to_v((uint16_t)v), 4);
                snprintf(t, sizeof(t),
                         "LTO now takes VOLTS (0..%s). %ld counts = %s V - type that.",
                         fs, (long)v, fv);
                cli_reject(t);
            } else {
                cli_reject("LTO: 0..3.300 V (phase reference)");
            }
        }
        return;
    }
    if (cli_ieq(verb, "LPL")) {                /* lock phase window [ns] */
        char t[96];
        if (arg == NULL) {
            snprintf(t, sizeof(t), "lock_ns_lim=%u", (unsigned)g_lars.lock_ns_lim);
            cli_putln(t);
        } else {
            if (!cli_require_active_algo(verb, 11u)) return;
            long v = atol(arg);
            if (v < 1 || v > 10000) {
                cli_reject("LPL: 1..10000 ns (lock phase window)");
                return;
            }

            uint16_t oldv, newv = (uint16_t)v;
            int r = cli_persist_change(&g_lars.lock_ns_lim, &newv, sizeof(newv),
                                       algo11_store_save, &oldv);
            if (r == CLI_PERSIST_UNCHANGED)
                snprintf(t, sizeof(t), "LPL: %u ns - unchanged", (unsigned)oldv);
            else if (r == CLI_PERSIST_SAVED)
                snprintf(t, sizeof(t), "LPL: %u -> %u ns - saved",
                         (unsigned)oldv, (unsigned)newv);
            else
                snprintf(t, sizeof(t),
                         "LPL: %u -> %u ns - SAVE FAILED; restored %u",
                         (unsigned)oldv, (unsigned)newv, (unsigned)oldv);
            cli_putln(t);
        }
        return;
    }
    if (cli_ieq(verb, "LPF")) {                /* lock factor */
        char t[96];
        if (arg == NULL) {
            snprintf(t, sizeof(t), "lock_factor=%u", (unsigned)g_lars.lock_factor);
            cli_putln(t);
        } else {
            if (!cli_require_active_algo(verb, 11u)) return;
            long v = atol(arg);
            if (v < 1 || v > 100) {
                cli_reject("LPF: 1..100 (lock hold = factor * time_const)");
                return;
            }

            uint8_t oldv, newv = (uint8_t)v;
            int r = cli_persist_change(&g_lars.lock_factor, &newv, sizeof(newv),
                                       algo11_store_save, &oldv);
            if (r == CLI_PERSIST_UNCHANGED)
                snprintf(t, sizeof(t), "LPF: %u - unchanged", (unsigned)oldv);
            else if (r == CLI_PERSIST_SAVED)
                snprintf(t, sizeof(t), "LPF: %u -> %u - saved",
                         (unsigned)oldv, (unsigned)newv);
            else
                snprintf(t, sizeof(t),
                         "LPF: %u -> %u - SAVE FAILED; restored %u",
                         (unsigned)oldv, (unsigned)newv, (unsigned)oldv);
            cli_putln(t);
        }
        return;
    }
    if (cli_ieq(verb, "LTK")) {                /* temp coefficient */
        char t[104];
        if (arg == NULL) {
            snprintf(t, sizeof(t), "temp_coeff=%d", (int)g_lars.temp_coeff);
            cli_putln(t);
        } else {
            if (!cli_require_active_algo(verb, 11u)) return;
            long v = atol(arg);
            if (v < -32000 || v > 32000) {
                cli_reject("LTK: -32000..32000 (temp feed-forward, DAC/ADC step)");
                return;
            }

            int16_t oldv, newv = (int16_t)v;
            int r = cli_persist_change(&g_lars.temp_coeff, &newv, sizeof(newv),
                                       algo11_store_save, &oldv);
            if (r == CLI_PERSIST_UNCHANGED)
                snprintf(t, sizeof(t), "LTK: %d LSB/ADC step - unchanged", (int)oldv);
            else if (r == CLI_PERSIST_SAVED)
                snprintf(t, sizeof(t), "LTK: %d -> %d LSB/ADC step - saved",
                         (int)oldv, (int)newv);
            else
                snprintf(t, sizeof(t),
                         "LTK: %d -> %d LSB/ADC step - SAVE FAILED; restored %d",
                         (int)oldv, (int)newv, (int)oldv);
            cli_putln(t);
        }
        return;
    }
    if (cli_ieq(verb, "LTR")) {                /* temp reference [V] */
        char t[128], a[24], b[24];
        if (arg == NULL) {
            cli_fmt_fixed(a, sizeof(a), adc_to_v(g_lars.temp_ref), 4);
            snprintf(t, sizeof(t), "temp_ref=%s V (%u counts)",
                     a, (unsigned)g_lars.temp_ref);
            cli_putln(t);
        } else {
            if (!cli_require_active_algo(verb, 11u)) return;
            double v = atof(arg);
            if (v >= 0.0 && v <= ADC_FULL_SCALE_V) {
                uint16_t oldv, newv = v_to_adc(v);
                int r = cli_persist_change(&g_lars.temp_ref, &newv, sizeof(newv),
                                           algo11_store_save, &oldv);
                cli_fmt_fixed(a, sizeof(a), adc_to_v(oldv), 4);
                cli_fmt_fixed(b, sizeof(b), adc_to_v(newv), 4);
                if (r == CLI_PERSIST_UNCHANGED)
                    snprintf(t, sizeof(t), "LTR: %s V (%u counts) - unchanged",
                             a, (unsigned)oldv);
                else if (r == CLI_PERSIST_SAVED)
                    snprintf(t, sizeof(t),
                             "LTR: %s -> %s V (%u -> %u counts) - saved",
                             a, b, (unsigned)oldv, (unsigned)newv);
                else
                    snprintf(t, sizeof(t),
                             "LTR: %s -> %s V - SAVE FAILED; restored %s V",
                             a, b, a);
                cli_putln(t);
            } else if (v > ADC_FULL_SCALE_V && v <= 4095.0) {
                char fs[16], fv[16];
                cli_fmt_fixed(fs, sizeof(fs), ADC_FULL_SCALE_V, 3);
                cli_fmt_fixed(fv, sizeof(fv), adc_to_v((uint16_t)v), 4);
                snprintf(t, sizeof(t),
                         "LTR now takes VOLTS (0..%s). %ld counts = %s V - type that.",
                         fs, (long)v, fv);
                cli_reject(t);
            } else {
                cli_reject("LTR: 0..3.300 V (temperature reference)");
            }
        }
        return;
    }
    /* ---- LRM [0|1] — upstream LTIC A/B read selector ---------------- */
    if (cli_ieq(verb, "LRM")) {
#ifdef GPSDO_LTIC
        if (arg != NULL) {
            if ((arg[0] == '0' || arg[0] == '1') && arg[1] == '\0') {
                g_ltic_read_mode = (uint8_t)(arg[0] - '0');
            } else {
                cli_reject("LRM: 1=edge fit (default), 0=15-sample median");
                return;
            }
        }

        char t[96];
        if (g_ltic_read_mode == LTIC_READ_EDGE)
            snprintf(t, sizeof(t),
                     "ltic_read=1 (line through %u direct ADC conversions at the edge)",
                     (unsigned)LTIC_EDGE_N);
        else
            snprintf(t, sizeof(t),
                     "ltic_read=0 (median of %u analogRead samples)",
                     (unsigned)LTIC_OVERSAMPLE);
        cli_putln(t);

        ltic_counts_t c;
        ltic_counts_get(&c);

        cli_puts("  bend=");
        cli_putfloat(g_ltic_bend, 2);
        cli_puts(" ref=");
        cli_putfloat(g_ltic_bend_ref, 2);
        cli_putln("");

        snprintf(t, sizeof(t), "  fit: line=%lu",
                 (unsigned long)c.line);
        cli_putln(t);

        snprintf(t, sizeof(t),
                 "  refused: few=%lu off=%lu bendReject=%lu other=%lu",
                 (unsigned long)c.few, (unsigned long)c.off,
                 (unsigned long)c.bend, (unsigned long)c.other);
        cli_putln(t);

        snprintf(t, sizeof(t),
                 "  kept=%lu noEdge=%lu thirdDrop=%lu bendJump=%lu",
                 (unsigned long)c.kept, (unsigned long)c.noedge,
                 (unsigned long)c.third, (unsigned long)c.bendjump);
        cli_putln(t);

        snprintf(t, sizeof(t),
                 "  edge: caught=%lu early=%lu missed=%lu stuck=%lu untried=%lu",
                 (unsigned long)c.caught, (unsigned long)c.early,
                 (unsigned long)c.missed, (unsigned long)c.stuck,
                 (unsigned long)c.untried);
        cli_putln(t);

        if (arg != NULL)
            cli_putln("  not saved; boot default is edge fit");
#else
        cli_reject("LRM unavailable: LTIC not compiled");
#endif
        return;
    }

    /* ---- LRD [R] — bend-gate diagnostics ----------------------------- */
    if (cli_ieq(verb, "LRD")) {
#ifdef GPSDO_LTIC
        if (arg != NULL) {
            if (cli_ieq(arg, "R")) {
                ltic_bend_diag_reset();
                cli_putln("LTIC bend diagnostics reset");
                return;
            }
            cli_reject("LRD: no argument to show, R to reset");
            return;
        }

        ltic_bend_diag_t d;
        ltic_bend_diag_get(&d);

        char t[112];
        snprintf(t, sizeof(t),
                 "bend diag: n=%lu reject=%lu mismatch=%lu",
                 (unsigned long)d.n, (unsigned long)d.rejected,
                 (unsigned long)d.mismatch);
        cli_putln(t);

        snprintf(t, sizeof(t),
                 "  gate: neither=%lu bendOnly=%lu sigmaOnly=%lu both=%lu",
                 (unsigned long)d.neither, (unsigned long)d.bend_only,
                 (unsigned long)d.sigma_only, (unsigned long)d.both);
        cli_putln(t);

        if (d.n == 0u) {
            cli_putln("  no judged edge bursts since reset");
            return;
        }

        cli_puts("  level: min=");
        cli_putfloat_inline(d.level_min, 1);
        cli_puts(" max=");
        cli_putfloat_inline(d.level_max, 1);
        cli_puts(" band=");
        cli_putfloat_inline(d.band_lo, 1);
        cli_puts("..");
        cli_putfloat_inline(d.band_hi, 1);
        snprintf(t, sizeof(t), " below=%lu above=%lu",
                 (unsigned long)d.below_band, (unsigned long)d.above_band);
        cli_putln(t);

        cli_puts("  bend/level: slope=");
        cli_putfloat_inline(d.bend_level_slope, 4);
        cli_puts(" corr=");
        cli_putfloat_inline(d.bend_level_corr, 3);
        cli_puts(" meanBend=");
        cli_putfloat_inline(d.mean_bend, 2);
        cli_putln("");

        cli_puts("  error/level: slope=");
        cli_putfloat_inline(d.err_level_slope, 4);
        cli_puts(" corr=");
        cli_putfloat_inline(d.err_level_corr, 3);
        cli_puts(" meanErr=");
        cli_putfloat_inline(d.mean_err, 2);
        cli_putln("");

        cli_puts("  error std=");
        cli_putfloat_inline(d.err_std, 2);
        cli_puts("  |err| p50=");
        cli_putfloat_inline(d.err_abs_p50, 2);
        cli_puts("  |err| p90=");
        cli_putfloat_inline(d.err_abs_p90, 2);
        cli_puts("  |err| p95=");
        cli_putfloat_inline(d.err_abs_p95, 2);
        cli_puts("  |err| p99=");
        cli_putfloat_inline(d.err_abs_p99, 2);
        cli_putln("");

        char bend_max[12];
        dtostrf(d.bend_max, -1, 1, bend_max);

        snprintf(t, sizeof(t),
                 "  error sign: neg=%lu pos=%lu  |err|>%s neg=%lu pos=%lu",
                 (unsigned long)d.err_neg, (unsigned long)d.err_pos,
                 bend_max,
                 (unsigned long)d.err_hi_neg, (unsigned long)d.err_hi_pos);
        cli_putln(t);

        cli_putln("  |bend-ref| histogram (all judged bursts):");
        for (int j = 0; j < 16; ++j) {
            /* Display 0.5-code bins while retaining 0.25-code internal
             * resolution for percentile estimates. */
            const int i = 2 * j;
            const uint32_t c =
                d.err_abs_hist[i] + d.err_abs_hist[i + 1];

            snprintf(t, sizeof(t),
                     "    %d.%d..%d.%d: %lu",
                     j / 2, (j & 1) ? 5 : 0,
                     (j + 1) / 2, ((j + 1) & 1) ? 5 : 0,
                     (unsigned long)c);
            cli_putln(t);
        }

        uint32_t tail_8_16 = 0u;
        for (int i = 32; i < LTIC_BEND_ERR_HIST_BINS; ++i)
            tail_8_16 += d.err_abs_hist[i];

        snprintf(t, sizeof(t),
                 "    8.0..16.0: %lu  >=16.0: %lu",
                 (unsigned long)tail_8_16,
                 (unsigned long)d.err_abs_hist[LTIC_BEND_ERR_HIST_BINS]);
        cli_putln(t);

        snprintf(t, sizeof(t),
                 "  rejected |err|: <5=%lu 5..8=%lu >=8=%lu",
                 (unsigned long)d.err_lt5, (unsigned long)d.err_5_8,
                 (unsigned long)d.err_8_up);
        cli_puts(t);
        cli_puts(" range=");
        cli_putfloat_inline(d.rej_err_min, 2);
        cli_puts("..");
        cli_putfloat_inline(d.rej_err_max, 2);
        cli_putln("");

        snprintf(t, sizeof(t),
                 "  rejected sigma: 5..6=%lu 6..10=%lu >=10=%lu",
                 (unsigned long)d.sig_5_6, (unsigned long)d.sig_6_10,
                 (unsigned long)d.sig_10_up);
        cli_puts(t);
        cli_puts(" range=");
        cli_putfloat_inline(d.rej_sig_min, 2);
        cli_puts("..");
        cli_putfloat_inline(d.rej_sig_max, 2);
        cli_putln("");

        if (d.band_hi > d.band_lo) {
            for (int i = 0; i < LTIC_BEND_DIAG_BINS; ++i) {
                const float a = d.band_lo +
                    (d.band_hi - d.band_lo) * (float)i /
                    (float)LTIC_BEND_DIAG_BINS;
                const float b = d.band_lo +
                    (d.band_hi - d.band_lo) * (float)(i + 1) /
                    (float)LTIC_BEND_DIAG_BINS;

                const uint32_t n = d.bin[i].n;
                const float mb = n ? d.bin[i].bend_sum / (float)n : 0.0f;
                const float me = n ? d.bin[i].err_sum  / (float)n : 0.0f;

                snprintf(t, sizeof(t),
                         "  bin%d ", i);
                cli_puts(t);
                cli_putfloat_inline(a, 0);
                cli_puts("..");
                cli_putfloat_inline(b, 0);
                snprintf(t, sizeof(t), ": n=%lu reject=%lu",
                         (unsigned long)n, (unsigned long)d.bin[i].reject);
                cli_puts(t);
                cli_puts(" bend=");
                cli_putfloat_inline(mb, 2);
                cli_puts(" err=");
                cli_putfloat_inline(me, 2);
                cli_putln("");
            }
        }
#else
        cli_reject("LRD unavailable: LTIC not compiled");
#endif
        return;
    }

    /* ---- LL — list shared LTIC detector calibration ---- */
    if (cli_ieq(verb, "LL")) {
        char nsv[24], reference[24], range[24], band[24];
        cli_fmt_fixed(nsv, sizeof(nsv), g_ltic_cal.ns_per_volt, 4);
        cli_fmt_fixed(reference, sizeof(reference), g_ltic_cal.reference_voltage_v, 4);
        cli_fmt_fixed(range, sizeof(range), g_ltic_cal.range_ns, 2);
        cli_fmt_fixed(band, sizeof(band), ltic_acquisition_threshold_ns(), 2);

        /* Keep command=value prefixes for the tuner. Format before taking
         * the serial mutex so periodic reports cannot split this reply. */
        static char report[512];
        snprintf(report, sizeof(report),
                 "LTIC detector calibration: %s\r\n"
                 "  LNV=%-11s ns/V  Sensitivity\r\n"
                 "  LRV=%-11s V     Reference voltage\r\n"
                 "  LRN=%-11s ns    Measurement range\r\n"
                 "  LPOL=%-10d       Detector polarity\r\n"
                 "  Acquisition band: %s ns\r\n"
                 "LTIC timing model:",
                 hw_cal_ltic_valid() ? "valid" : "unavailable",
                 nsv, reference, range, (int)g_ltic_cal.polarity, band);
        const size_t used = strlen(report);
        if (hw_cal_ltic_timing_valid()) {
            char vsat[24], tau[24], offset[24];
            cli_fmt_fixed(vsat, sizeof(vsat), g_ltic_cal.vsat, 4);
            cli_fmt_fixed(tau, sizeof(tau), g_ltic_cal.tau_ns, 1);
            cli_fmt_fixed(offset, sizeof(offset), g_ltic_cal.timing_offset_ns, 1);
            snprintf(report + used, sizeof(report) - used,
                     "\r\n  Saturation voltage:    %s V"
                     "\r\n  RC time constant:      %s ns"
                     "\r\n  Operating-point delay: %s ns", vsat, tau, offset);
        } else {
            snprintf(report + used, sizeof(report) - used,
                     "\r\n  Unavailable; run LC to measure it.");
        }
        cli_putln(report);
        return;
    }

    /* ---- LT [0|1] — show UTC or local time --------------------------------
     * The help has always documented this and g_show_local_time has always been
     * read by the display and report paths, but the handler itself was never
     * written, so the verb silently did nothing. Implemented here to match what
     * the help promises. Saved by ES with the rest of the timezone group. */
    if (cli_ieq(verb, "LT")) {
        if (arg == NULL) {
            cli_puts("Time display: ");
            cli_putln(g_show_local_time ? "1 (local)" : "0 (UTC)");
            return;
        }
        if (arg[0] == '0' || arg[0] == '1') {
            g_show_local_time = (arg[0] == '1');
            cli_puts("Time display: ");
            cli_putln(g_show_local_time ? "1 (local)" : "0 (UTC)");
            cli_autosaved(SET_TZ, "TZ: zone/offset/LT");
        } else {
            cli_putln("LT: 0 = UTC, 1 = local time");
        }
        return;
    }

    /* ---- TO [n[:mm] | A] — fixed offset, or the legacy EU auto mode ---- */
    if (cli_ieq(verb, "TO")) {
        if (arg == NULL) {
            cli_puts("Time offset: ");
            cli_put_offset(g_time_offset_min);
            switch (g_tz_mode) {
            case TZ_MODE_AUTO_EU: cli_putln("  (auto: GPS position + EU DST)"); break;
            case TZ_MODE_POSIX:   cli_puts("  (zone: "); cli_puts(g_tz_str);
                                  cli_putln(")"); break;
            default:              cli_putln("  (manual)"); break;
            }
            return;
        }
        if (arg[0] == 'A' || arg[0] == 'a') {
            g_tz_mode = TZ_MODE_AUTO_EU;
            cli_putln("Time offset: AUTO — zone from GPS position, EU DST rule");
            cli_putln("Reliable in Europe only: no DST elsewhere, whole hours");
            cli_putln("only. For anywhere else use TZ (see H TZ).");
            cli_autosaved(SET_TZ, "TZ: zone/offset/LT");
            return;
        }
        /* Accept "9:30" and "-3:30" as well as plain hours — half-hour zones
         * are the whole reason this command grew minutes. */
        int16_t mins;
        if (!cli_parse_offset(arg, &mins)) {
            cli_putln("TO: use -14..+14, or h:mm (e.g. 9:30, -3:30), or A");
            return;
        }
        g_tz_mode        = TZ_MODE_MANUAL;
        g_tz_manual_min  = mins;
        g_time_offset_min = mins;        /* apply now, don't wait for a fix */
        cli_puts("Time offset: ");
        cli_put_offset(mins);
        cli_putln("  (manual, no DST)");
        cli_autosaved(SET_TZ, "TZ: zone/offset/LT");
        return;
    }

    /* ---- TZ [zone | posix-rule] — full timezone with DST ---- */
    if (cli_ieq(verb, "TZ")) {
        if (arg == NULL) {
            if (g_tz_mode == TZ_MODE_POSIX) {
                cli_puts("TZ: "); cli_putln(g_tz_str);
                cli_puts("    current offset ");
                cli_put_offset(g_time_offset_min);
                cli_putln("");
            } else {
                cli_putln(g_tz_mode == TZ_MODE_AUTO_EU
                          ? "TZ: not set (TO A active — EU auto)"
                          : "TZ: not set (TO manual offset active)");
            }
            cli_putln("Set with a zone name (TZ Adelaide) or a POSIX rule.");
            cli_putln("H TZ explains both.");
            return;
        }
        int r = tz_set_posix(arg);
        if (r == 0) {
            cli_puts("TZ: unknown zone or bad rule: "); cli_putln(arg);
            cli_putln("Try a city name (TZ Adelaide) — see H TZ.");
            return;
        }
        cli_puts("TZ: "); cli_putln(g_tz_str);
        if (r < 0) {
            /* Morocco is the only zone in current tzdata that lands here:
             * its DST follows Ramadan, which no fixed rule can express. */
            cli_putln("Note: this zone's DST rule can't be expressed in the");
            cli_putln("POSIX form — using its standard offset year-round.");
        }
        cli_putln("(takes effect on the next fix)");
        cli_autosaved(SET_TZ, "TZ: zone/offset/LT");
        return;
    }

    /* ---- SV [0|1] — survey-in (Time Mode) enable, saved by ES ---- */
    if (cli_ieq(verb, "SV")) {
#ifdef GPSDO_GPS_TIMING
        if (arg == NULL) {
            cli_puts("Survey-in (Time Mode): ");
            cli_putln(g_svin_enabled ? "ENABLED" : "DISABLED");
            cli_putln("(SV 1 = on, SV 0 = off; takes effect at next boot; auto-saved)");
        } else {
            int v = atoi(arg);
            if (v == 0 || v == 1) {
                g_svin_enabled = (v == 1);
                cli_puts("Survey-in: ");
                cli_putln(g_svin_enabled ? "ENABLED (next boot)" : "DISABLED (next boot)");
                cli_autosaved(SET_FLAGS, "FLAGS: WU/SPL/SAW/SV/BL");
                cli_putln("(reboot to apply)");
            } else {
                cli_putln("SV: use 0 (off) or 1 (on)");
            }
        }
#else
        cli_putln("SV: firmware built without GPSDO_GPS_TIMING");
#endif
        return;
    }

    /* ---- PO <f> ---- Calibration offset in pascals, added to the BMP280's
     * raw reading before the /100 to hPa. Zero is legal — it means "show the
     * sensor's own pressure". Range matches the recall guard in
     * gpsdo_settings_store.cpp so nothing accepted here is silently dropped on
     * the next boot. */
    if (cli_ieq(verb, "PO")) {
        if (arg == NULL) {
            cli_puts("Pressure offset [Pa]: "); cli_putfloat(g_pressure_offset, 2);
        } else {
            float v = (float)atof(arg);
            if (v >= -5000.0f && v <= 5000.0f) {
                g_pressure_offset = v;
                cli_puts("Pressure offset [Pa]: "); cli_putfloat(v, 2);
                cli_autosaved(SET_PO, "PO/AO");
            } else {
                cli_putln("PO: -5000..5000 Pa");
            }
        }
        return;
    }

    /* ---- AO <f> ---- Offset in metres added to the GPS altitude wherever it
     * is shown (serial report and TFT). It is NOT a barometric correction:
     * the old implementation mixed it into readAltitude()'s sea-level hPa
     * argument, silently changing units and feeding a value nothing ever
     * displayed. Range matches the recall guard. */
    if (cli_ieq(verb, "AO")) {
        if (arg == NULL) {
            cli_puts("Altitude offset [m]: "); cli_putfloat(g_altitude_offset, 2);
        } else {
            float v = (float)atof(arg);
            if (v >= -3000.0f && v <= 3000.0f) {
                g_altitude_offset = v;
                cli_puts("Altitude offset [m]: "); cli_putfloat(v, 2);
                cli_autosaved(SET_PO, "PO/AO");
            } else {
                cli_putln("AO: -3000..3000 m");
            }
        }
        return;
    }

    /* ---- Settings persistence (flash ring) ----
     * Plain ES saves common settings and requests a live-PWM save.
     * ES <object> updates one common-settings group; ES ALGO also saves the
     * active algorithm's private record. */
    if (cli_ieq(verb, "ES")) {
        if (arg == NULL) {
            const bool settings_saved = settings_save();
            live_store_request_save();

            if (settings_saved) {
                cli_replyf("ES", "OK", "msg=\"settings saved to flash\"");
            } else {
                cli_replyf("ES", "ERROR",
                           "msg=\"settings save failed; current settings will not survive restart\"");
            }
        } else if (cli_ieq(arg, "TZ")) {
            cli_putln("Saving TZ...");
            settings_save_partial(SET_TZ);
            cli_putln("Done.");
        } else if (cli_ieq(arg, "FLAGS")) {
            cli_putln("Saving flags...");
            settings_save_partial(SET_FLAGS);
            cli_putln("Done.");
        } else if (cli_ieq(arg, "ALGO")) {
            cli_putln("Saving algorithm configuration...");
            gpsdo_algo_save_active(gCtrl.active_algo);
            cli_putln("Done.");
        } else if (cli_ieq(arg, "PO")) {
            cli_putln("Saving pressure/alt offset...");
            settings_save_partial(SET_PO);
            cli_putln("Done.");
        } else {
            cli_putln("ES usage: ES | ES TZ|FLAGS|ALGO|PO");
        }
        return;
    }
    if (cli_ieq(verb, "ER")) {
        const CliLticEditGuard guard(true, true);
        if (!guard.allowed() || gpsdo_pps_timing_busy()) {
            cli_reject("ER: wait for calibration or PPS timing adjustment to finish.");
            return;
        }
        cli_putln("Recalling settings...");
        persist_recall();
        gpsdo_pps_timing_retry();
        return;
    }
    if (cli_ieq(verb, "EE")) {
        cli_putln("Erasing settings (will reset to defaults on next boot if sector wiped)...");
        persist_erase();
        cli_putln("Done.");
        return;
    }
    if (cli_ieq(verb, "CS")) {
        /* Correction statistics - the loop assessing itself, so a builder with no
         * reference standard has something better than a lock indicator to go on.
         * The idea is Alan's (MIS42N on EEVblog), whose own design relies on
         * exactly this and therefore needs no secondary standard.
         *
         * See gpsdo_health.h for the caveat that matters: this says whether the
         * loop is SETTLED, not whether the output is GOOD, and the two part
         * company precisely when the phase detector is noisy. */
        health_stats_t h;
        health_get(&h);
        char line[120];

        if (!h.counting) {
            cli_putln("Corrections: NOT COUNTING - loop not locked, calibrating,");
            cli_putln("  or running algorithm 0 (no live lock state to gate on).");
        }
        snprintf(line, sizeof(line),
                 "Corrections: %lu counted, %lu skipped, peak %u LSB",
                 (unsigned long)h.updates, (unsigned long)h.gated,
                 (unsigned)h.peak);
        cli_putln(line);
        {
            char f1[24], f2[24], f3[24], f4[24];
            cli_fmt_fixed(f1, sizeof(f1), h.rms_100,  2);
            cli_fmt_fixed(f2, sizeof(f2), h.rms_1k,   2);
            cli_fmt_fixed(f3, sizeof(f3), h.rms_10k,  2);
            cli_fmt_fixed(f4, sizeof(f4), h.rms_100k, 2);
            snprintf(line, sizeof(line),
                     "  RMS  100=%s  1k=%s  10k=%s  100k=%s LSB",
                     f1, f2, f3, f4);
            cli_putln(line);
        }

        /* Windows are counted in corrections, not seconds, because the rate
         * depends on the active algorithm. Print what they currently mean in
         * wall-clock time so the reader does not have to work it out. */
        if (h.secs_per_corr > 0.0) {
            double w100k = 100000.0 * h.secs_per_corr / 3600.0;
            char f1[24], f2[24], f3[24];
            cli_fmt_fixed(f1, sizeof(f1), h.secs_per_corr, 1);
            cli_fmt_fixed(f2, sizeof(f2), 100.0 * h.secs_per_corr / 60.0, 1);
            cli_fmt_fixed(f3, sizeof(f3), w100k, 1);
            snprintf(line, sizeof(line),
                     "  (corrections, %s s apart: 100 = %s min, 100k = %s h)",
                     f1, f2, f3);
            cli_putln(line);
        }

        if (h.have_k) {
            double f = h.k_hz_per_lsb / 10.0e6;
            char f1[24], f2[24], f3[24], f4[24];
            cli_fmt_exp(f1, sizeof(f1), h.rms_100  * f, 2);
            cli_fmt_exp(f2, sizeof(f2), h.rms_1k   * f, 2);
            cli_fmt_exp(f3, sizeof(f3), h.rms_10k  * f, 2);
            cli_fmt_exp(f4, sizeof(f4), h.rms_100k * f, 2);
            snprintf(line, sizeof(line),
                     "  as df/f: 100=%s  1k=%s  10k=%s  100k=%s",
                     f1, f2, f3, f4);
            cli_putln(line);
            cli_fmt_fixed(f1, sizeof(f1), h.bias_100k,     2, true);
            cli_fmt_exp  (f2, sizeof(f2), h.bias_100k * f, 2, true);
            snprintf(line, sizeof(line), "  steady bias: %s LSB = %s df/f per correction",
                     f1, f2);
            cli_putln(line);
        } else {
            cli_putln("  (run CT to express these in fractional frequency)");
        }

        cli_putln("  Counted only while locked and not calibrating: the CT and LC");
        cli_putln("  sweeps and the acquisition ramp are commands, not corrections.");
        cli_putln("  Small and steady = the loop is not fighting anything.");
        cli_putln("  Growing = something is wrong. Cannot distinguish a bad");
        cli_putln("  oscillator from a noisy detector - see the CS header above.");
        return;
    }
    /* ---- Algorithm 12: multi-level accumulator ------------------------- */
    if (cli_ieq(verb, "MG")) {                 /* gain, LSB per ns */
        char t[112], a[24], b[24], ct[24];
        if (arg == NULL) {
            cli_fmt_fixed(a, sizeof(a), (double)g_mlacc_gain, 3);
            snprintf(t, sizeof(t), "m_gain=%s%s", a,
                     g_mlacc_gain <= 0.0f ? " (auto from CT)" : " LSB/ns");
            cli_putln(t);
        } else {
            if (!cli_require_active_algo(verb, 12u)) return;
            double v = atof(arg);
            if (v < 0.0 || v > 10000.0) {
                cli_reject("MG: 0..10000 LSB/ns (0 = auto from CT)");
                return;
            }

            float oldv, newv = (float)v;
            int r = cli_persist_change(&g_mlacc_gain, &newv, sizeof(newv),
                                       algo12_store_save, &oldv);
            cli_fmt_fixed(a, sizeof(a), (double)oldv, 3);
            cli_fmt_fixed(b, sizeof(b), (double)newv, 3);

            if (r == CLI_PERSIST_UNCHANGED) {
                snprintf(t, sizeof(t), "MG: %s%s - unchanged", a,
                         oldv <= 0.0f ? " (auto from CT)" : " LSB/ns");
                cli_putln(t);
            } else if (r == CLI_PERSIST_SAVED) {
                snprintf(t, sizeof(t), "MG: %s -> %s LSB/ns - saved%s",
                         a, b, newv <= 0.0f ? " (auto from CT)" : "");
                cli_putln(t);

                double der = hw_cal_lsb_per_hz() / 100.0;
                if (v > 0.0 && der > 0.0 && (v > 4.0 * der || v * 4.0 < der)) {
                    cli_fmt_fixed(ct, sizeof(ct), der, 2);
                    snprintf(t, sizeof(t), "  CT measured %s LSB/ns", ct);
                    cli_putln(t);
                    cli_putln("  that is far from what you typed - algo 12's corrections scale with it.");
                    cli_putln("  'MG 0' uses the measured one. Algo 11's LG is a different quantity.");
                }
            } else {
                snprintf(t, sizeof(t),
                         "MG: %s -> %s LSB/ns - SAVE FAILED; restored %s",
                         a, b, a);
                cli_putln(t);
            }
        }
        return;
    }
    if (cli_ieq(verb, "MR")) {                 /* forced-correction level */
        char t[96];
        if (arg == NULL) {
            snprintf(t, sizeof(t), "m_run_level=%u", (unsigned)g_mlacc_run_level);
            cli_putln(t);
        } else {
            if (!cli_require_active_algo(verb, 12u)) return;
            long v = atol(arg);
            if (v < 0 || v >= MLACC_LEVELS) {
                cli_reject("MR: 0..10 (level at which a correction is forced)");
                return;
            }

            uint8_t oldv, newv = (uint8_t)v;
            int r = cli_persist_change(&g_mlacc_run_level, &newv, sizeof(newv),
                                       algo12_store_save, &oldv);
            if (r == CLI_PERSIST_UNCHANGED)
                snprintf(t, sizeof(t), "MR: %u - unchanged", (unsigned)oldv);
            else if (r == CLI_PERSIST_SAVED)
                snprintf(t, sizeof(t), "MR: %u -> %u - saved",
                         (unsigned)oldv, (unsigned)newv);
            else
                snprintf(t, sizeof(t),
                         "MR: %u -> %u - SAVE FAILED; restored %u",
                         (unsigned)oldv, (unsigned)newv, (unsigned)oldv);
            cli_putln(t);
        }
        return;
    }
    /* ---- Algorithm 13: Kalman ------------------------------------------ */
    if (cli_ieq(verb, "KR") || cli_ieq(verb, "KQ") || cli_ieq(verb, "KT")) {
        char t[72], fv[24];
        bool isR = cli_ieq(verb, "KR"), isQ = cli_ieq(verb, "KQ");
        if (arg == NULL) {
            if (isR) {
                cli_fmt_fixed(fv, sizeof(fv), (double)g_kf_r_ns, 3);
                snprintf(t, sizeof(t), "k_R=%s ns%s", fv,
                         g_kf_r_ns <= 0.0f ? " (measured)" : "");
            } else if (isQ) {
                cli_fmt_exp(fv, sizeof(fv), (double)g_kf_q, 3);
                snprintf(t, sizeof(t), "k_Q=%s (ns/s)^2/s%s", fv,
                         g_kf_q <= 0.0f ? " (adapted)" : "");
            } else {
                snprintf(t, sizeof(t), "k_T=%u s", (unsigned)g_kf_horizon_s);
            }
            cli_putln(t);
        } else {
            if (!cli_require_active_algo(verb, 13u)) return;
            double v = atof(arg);
            bool ok;
            if (isR)      ok = (v >= 0.0 && v <= 1000.0);
            else if (isQ) ok = (v >= 0.0 && v <= 1.0);
            else          ok = (v >= 10.0 && v <= 10000.0);

            if (!ok) {
                cli_reject(isR ? "KR: 0..1000 ns (0 = measure it)"
                         : isQ ? "KQ: 0..1 (ns/s)^2 per s (0 = adapt it)"
                               : "KT: 10..10000 s");
            } else if (isR) {
                const float oldv = g_kf_r_ns;
                const float newv = (float)v;
                char a[24], b[24];
                cli_fmt_fixed(a, sizeof(a), oldv, 3);
                cli_fmt_fixed(b, sizeof(b), newv, 3);
                if (oldv == newv) {
                    snprintf(t, sizeof(t), "KR: %s ns%s - unchanged",
                             a, oldv <= 0.0f ? " (measured)" : "");
                    cli_putln(t);
                } else {
                    g_kf_r_ns = newv;
                    if (kf_store_save()) {
                        snprintf(t, sizeof(t), "KR: %s -> %s ns - saved%s",
                                 a, b, newv <= 0.0f ? " (measured)" : "");
                        cli_putln(t);
                    } else {
                        g_kf_r_ns = oldv;
                        snprintf(t, sizeof(t),
                                 "KR: %s -> %s ns - SAVE FAILED; restored %s",
                                 a, b, a);
                        cli_putln(t);
                    }
                }
            } else if (isQ) {
                const float oldv = g_kf_q;
                const float newv = (float)v;
                char a[24], b[24];
                cli_fmt_exp(a, sizeof(a), oldv, 3);
                cli_fmt_exp(b, sizeof(b), newv, 3);
                if (oldv == newv) {
                    snprintf(t, sizeof(t), "KQ: %s (ns/s)^2/s%s - unchanged",
                             a, oldv <= 0.0f ? " (adapted)" : "");
                    cli_putln(t);
                } else {
                    g_kf_q = newv;
                    if (kf_store_save()) {
                        snprintf(t, sizeof(t), "KQ: %s -> %s (ns/s)^2/s - saved%s",
                                 a, b, newv <= 0.0f ? " (adapted)" : "");
                        cli_putln(t);
                    } else {
                        g_kf_q = oldv;
                        snprintf(t, sizeof(t),
                                 "KQ: %s -> %s (ns/s)^2/s - SAVE FAILED; restored %s",
                                 a, b, a);
                        cli_putln(t);
                    }
                }
            } else {
                const uint16_t oldv = g_kf_horizon_s;
                const uint16_t newv = (uint16_t)v;
                if (oldv == newv) {
                    snprintf(t, sizeof(t), "KT: %u s - unchanged",
                             (unsigned)oldv);
                    cli_putln(t);
                } else {
                    g_kf_horizon_s = newv;
                    if (kf_store_save()) {
                        snprintf(t, sizeof(t), "KT: %u -> %u s - saved",
                                 (unsigned)oldv, (unsigned)newv);
                        cli_putln(t);
                    } else {
                        g_kf_horizon_s = oldv;
                        snprintf(t, sizeof(t),
                                 "KT: %u -> %u s - SAVE FAILED; restored %u",
                                 (unsigned)oldv, (unsigned)newv, (unsigned)oldv);
                        cli_putln(t);
                    }
                }
                /* Said here because the loop cannot say it any other way. The
                 * process noise Sg is seeded and capped at R/KT^3, so a long
                 * horizon forces the ESTIMATOR to be as slow as the CONTROLLER -
                 * and those are different things. Past a few hundred seconds the
                 * cap binds permanently and the loop stops being able to follow
                 * its own oscillator: replayed, phase sd 0.64 -> 2.82 ns at
                 * KT 300 and 3.04 -> 47.6 ns at KT 1000. Removing the cap fixes
                 * KT 1000 and brings the ratchet straight back at KT 100, so
                 * there is no setting of it that serves both.
                 *
                 * THAT PARAGRAPH USED TO END "separating the two needs Sg
                 * measured from the oscillator, which needs a reference this
                 * board does not have." It was wrong. Separating them needs a
                 * second variable and nothing else - see KC and the derivation
                 * at g_kf_ctl_s - because the controller acts on an ESTIMATE
                 * whose white noise the filter has already removed. KT is now
                 * the estimator's horizon alone, and 100 s remains the measured
                 * setting for it. */
                if (!isR && !isQ && g_kf_horizon_s > 200u)
                    cli_putln("  ^ above ~200 s the filter sits against its Q ceiling"
                              " and tracks poorly. 100 s is the measured setting.");
            }
        }
        return;
    }
    if (cli_ieq(verb, "KC")) {
        char t[120];
        if (arg == NULL) {
            kf_stats_t k; kf_get_stats(&k);
            snprintf(t, sizeof(t), "k_C=%u s%s   (in force: %u s)",
                     (unsigned)g_kf_ctl_s,
                     g_kf_ctl_s == 0u ? " (auto = KT/3)" : "", (unsigned)k.ctl_s);
            cli_putln(t);
        } else {
            if (!cli_require_active_algo(verb, 13u)) return;
            double v = atof(arg);
            if (!(v == 0.0 || (v >= 10.0 && v <= 10000.0))) {
                cli_reject("KC: 10..10000 s, or 0 for auto (KT/3)");
            } else {
                const uint16_t oldv = g_kf_ctl_s;
                const uint16_t newv = (uint16_t)v;
                if (oldv == newv) {
                    kf_stats_t k; kf_get_stats(&k);
                    snprintf(t, sizeof(t), "KC: %u s%s - unchanged (in force: %u s)",
                             (unsigned)oldv,
                             oldv == 0u ? " (auto = KT/3)" : "",
                             (unsigned)k.ctl_s);
                    cli_putln(t);
                } else {
                    g_kf_ctl_s = newv;
                    if (kf_store_save()) {
                        kf_stats_t k; kf_get_stats(&k);
                        snprintf(t, sizeof(t),
                                 "KC: %u -> %u s - saved%s (in force: %u s)",
                                 (unsigned)oldv, (unsigned)newv,
                                 newv == 0u ? " (auto = KT/3)" : "",
                                 (unsigned)k.ctl_s);
                        cli_putln(t);
                    } else {
                        g_kf_ctl_s = oldv;
                        snprintf(t, sizeof(t),
                                 "KC: %u -> %u s - SAVE FAILED; restored %u",
                                 (unsigned)oldv, (unsigned)newv, (unsigned)oldv);
                        cli_putln(t);
                    }
                }
                kf_stats_t k; kf_get_stats(&k);
                /* Both directions are worth naming, because this knob trades
                 * standing phase error against DAC motion and nothing else. */
                if (k.ctl_s > 60u)
                    cli_putln("  ^ a long KC tolerates a standing phase error for"
                              " that long, and books it into the frequency state.");
                if (k.ctl_s < 15u)
                    cli_putln("  ^ below ~15 s the phase stops improving and the DAC"
                              " moves more. The measured knee is 20-30 s.");
            }
        }
        return;
    }
    /* KF (build 69): controller horizon used only while a disturbance lasts. */
    if (cli_ieq(verb, "KF")) {
        char t[120];
        if (arg != NULL) {
            if (!cli_require_active_algo(verb, 13u)) return;
            double v = atof(arg);
            if (!(v == 0.0 || (v >= 10.0 && v <= 250.0))) {
                cli_reject("KF: 10..250 s, or 0 for off");
                return;
            }
            const uint16_t oldv = g_kf_fast_s;
            const uint16_t newv = (uint16_t)v;
            if (oldv == newv) {
                snprintf(t, sizeof(t), "KF: %u s%s - unchanged",
                         (unsigned)oldv, oldv == 0u ? " (off)" : "");
                cli_putln(t);
                return;
            }
            g_kf_fast_s = newv;
            if (kf_store_save()) {
                snprintf(t, sizeof(t), "KF: %u -> %u s - saved%s",
                         (unsigned)oldv, (unsigned)newv,
                         newv == 0u ? " (off)" : "");
                cli_putln(t);
            } else {
                g_kf_fast_s = oldv;
                snprintf(t, sizeof(t),
                         "KF: %u -> %u s - SAVE FAILED; restored %u",
                         (unsigned)oldv, (unsigned)newv, (unsigned)oldv);
                cli_putln(t);
                return;
            }
        }

        kf_stats_t k; kf_get_stats(&k);
        if (g_kf_fast_s == 0u) {
            snprintf(t, sizeof(t), "k_F=0 (off)   (in force: %u s)",
                     (unsigned)k.ctl_s);
        } else {
            snprintf(t, sizeof(t), "k_F=%u s%s   (in force: %u s%s)",
                     (unsigned)g_kf_fast_s,
                     g_kf_fast_s == 16u ? " (default)" : "",
                     (unsigned)k.ctl_s,
                     k.dist ? ", disturbance" : "");
        }
        cli_putln(t);
        return;
    }

    if (cli_ieq(verb, "KL")) {
        char t[128], f1[24], f2[24], f3[24];
        kf_stats_t k; kf_get_stats(&k);
        cli_putln("Algo 13 (Kalman: phase, frequency, aging):");
        cli_fmt_fixed(f1, sizeof(f1), (double)g_kf_r_ns, 3);
        cli_fmt_exp  (f2, sizeof(f2), (double)g_kf_q, 3);
        snprintf(t, sizeof(t), "  KR=%s ns%s   KQ=%s%s   KT=%u s   KC=%u s%s",
                 f1, g_kf_r_ns <= 0.0f ? "(meas)" : "",
                 f2, g_kf_q    <= 0.0f ? "(adapt)" : "",
                 (unsigned)g_kf_horizon_s, (unsigned)k.ctl_s,
                 g_kf_ctl_s == 0u ? "(auto)" : "");
        cli_putln(t);
        snprintf(t, sizeof(t), "  KF=%u s%s   disturbance: %s",
                 (unsigned)g_kf_fast_s,
                 g_kf_fast_s == 0u ? " (off)" : "",
                 k.dist ? "yes, KF in force" : "no");
        cli_putln(t);
        cli_fmt_fixed(f1, sizeof(f1), (double)k.r_ns, 2);
        cli_fmt_exp  (f2, sizeof(f2), (double)k.q, 3);
        snprintf(t, sizeof(t), "  in use: R=%s ns  Q=%s (ns/s)^2/s%s",
                 f1, f2,
                 k.q_at_max ? "  [at ceiling]"
                            : (k.q_at_min ? "  [at floor]"
                                          : (k.q_held ? "  [held]" : "")));
        cli_putln(t);
        /* WHAT THE ADAPTATION IS DOING, not just where it ended up. A ratio
         * above 1 is the innovations asking for more process noise, below 1
         * asking for less; the law moves Q by 0.1% of the mismatch per second.
         * The water marks are there because an unattended night yields one KL,
         * and "Q = 8.2e-06 at the ceiling" reads identically whether Q sat
         * there all night or arrived a minute ago. */
        if (k.q_adapting) {
            cli_fmt_fixed(f1, sizeof(f1), (double)k.q_ratio, 2);
            cli_fmt_exp  (f2, sizeof(f2), (double)k.q_lo, 3);
            cli_fmt_exp  (f3, sizeof(f3), (double)k.q_hi, 3);
            snprintf(t, sizeof(t), "          ratio %s (%s)   Q while tracking: %s .. %s",
                     f1,
                     (k.q_ratio > 1.05f) ? "wants more Q"
                                         : ((k.q_ratio < 0.95f) ? "wants less" : "consistent"),
                     f2, f3);
            cli_putln(t);
        }
        /* The other half of the clock model. Q above is Sg, the frequency random
         * walk; this is Sf, the phase one, measured from the detector's own
         * differences at two lags. Zero means the two lags agree, i.e. the
         * detector shows no walk this filter can distinguish from its own
         * estimator noise - which is the right answer on a clean detector. */
        cli_fmt_exp(f1, sizeof(f1), (double)k.sf, 3);
        snprintf(t, sizeof(t), "          Sf=%s ns^2/s (phase walk, measured)", f1);
        cli_putln(t);
        /* The ceiling is the loop refusing to run more than twice as fast as
         * its horizon. Sitting on it is not a fault - it is the filter being
         * told the detector is noisier than the innovations think - but it is
         * the state that used to end in 195x the seed and a DAC moving four
         * times more than it needed to, so it is worth naming. */
        if (k.q_at_max) {
            cli_fmt_exp(f1, sizeof(f1), (double)k.q_max, 3);
            snprintf(t, sizeof(t), "  ^ Q at ceiling %s: innovations want a loop"
                                   " faster than KT %u s.", f1,
                     (unsigned)g_kf_horizon_s);
            cli_putln(t);
        }
        /* THE OTHER RAIL, and it was invisible until 02.09. Three captures on
         * one board read Q = 7.777e-06, 9.936e-08 and 7.949e-07 at KT 100, 40
         * and 20; the first was the ceiling and the other two were the floor,
         * each to four significant figures. KL reported only the first, so two
         * of the three looked like a healthy adaptation and a whole KT sweep
         * was spent measuring where a rail happened to sit. */
        if (k.q_at_min) {
            cli_fmt_exp(f1, sizeof(f1), (double)k.q_min, 3);
            snprintf(t, sizeof(t), "  ^ Q on the FLOOR %s: the adaptation has"
                                   " walked all the way down.", f1);
            cli_putln(t);
            cli_putln("    Q that small makes the filter trust its own model over"
                      " the detector - expect a slow loop whatever KT says.");
        }
        /* And the state that should now replace that walk: the innovations came
         * out smaller than R alone, so they say nothing about Q and the
         * adaptation stands still rather than shrinking Q to repair R. */
        if (k.q_held) {
            if (k.q_freeze_s) {
                snprintf(t, sizeof(t), "  ^ Q FROZEN for %lu more s: an arm moved the"
                                       " reference, so the innovations",
                         (unsigned long)k.q_freeze_s);
                cli_putln(t);
                cli_putln("    describe the landing rather than the oscillator.");
            } else if (k.rej_pct >= 5.0f) {
                cli_putln("  ^ Q HELD: the gate is rejecting heavily, so the"
                          " innovation average is not a clean observation.");
            } else {
                cli_putln("  ^ Q HELD: innovations came out below the detector's own"
                          " white floor - nothing to infer about Q this second.");
            }
        }
        cli_fmt_fixed(f1, sizeof(f1), (double)k.phase_ns, 2, true);
        cli_fmt_fixed(f2, sizeof(f2), (double)k.freq_ns_s * 1000.0, 3, true);
        cli_fmt_exp  (f3, sizeof(f3), (double)k.aging_ns_s2, 2, true);
        snprintf(t, sizeof(t), "  estimate: phase %s ns  freq %s ps/s  aging %s ns/s2",
                 f1, f2, f3);
        cli_putln(t);
        cli_fmt_fixed(f1, sizeof(f1), (double)k.sigma_ns, 2);
        cli_fmt_fixed(f2, sizeof(f2), (double)k.innov_ns, 2, true);
        snprintf(t, sizeof(t), "  sigma(phase)=%s ns  last innovation %s ns", f1, f2);
        cli_putln(t);
        cli_fmt_fixed(f1, sizeof(f1), (double)k.rej_pct, 1);
        snprintf(t, sizeof(t), "  gate rejected %lu readings, %s%% over the last ~5 min",
                 (unsigned long)k.rejects, f1);
        cli_putln(t);
        /* Said here because it is the setting that causes a rejection storm and
         * the one nobody remembers changing. A twelve-hour run on 29.08 threw
         * away 11% of its readings with KR pinned at 2.5 ns; the same board
         * measuring R rejected none. */
        if (k.r_pinned && k.rej_pct >= 2.0f)
            cli_putln("  ^ KR is PINNED. A rate above a few per cent usually means it is"
                      " too small - try KR 0 (measure).");
        /* And the same for KQ, because the 01.09 capture cost an evening's
         * analysis to this: the loop was moving the DAC six times less than the
         * week before, which looked like the new ceiling on the adaptation
         * working, and it was not — KQ had been pinned at the seed in an
         * earlier experiment and recalled from the flash ring on every boot
         * since, so the adaptation was never running at all. The header line
         * says so by omitting "(adapt)", which is not enough of a signal for a
         * setting that survives reboots and changes what every other number in
         * this report means. */
        if (!k.q_adapting)
            cli_putln("  ^ KQ is PINNED - the adaptation and its ceiling are OFF."
                      " KQ 0 restores them.");
        if (k.holdover_s) {
            snprintf(t, sizeof(t), "  HOLDOVER: %lu s on the model alone",
                     (unsigned long)k.holdover_s);
            cli_putln(t);
        }
        cli_putln("  R and Q are measured by default; KR/KQ pin them for an experiment.");
        return;
    }

    if (cli_ieq(verb, "MF")) {                 /* where the limits come from */
        static const char *const NAMES[4] = {
            "default: sigma formula", "stored table", "sigma formula", "measured"
        };
        char t[128];

        if (arg == NULL) {
            uint8_t s = g_mlacc_thr_src;
            snprintf(t, sizeof(t), "m_thr_src=%u (%s)", (unsigned)s,
                     (s < 4u) ? NAMES[s] : "?");
            cli_putln(t);
        } else {
            if (!cli_require_active_algo(verb, 12u)) return;
            long v = atol(arg);
            if (v < 0 || v > 3) {
                cli_reject("MF: 0=default (formula)  1=stored  2=sigma formula  3=measured");
                return;
            }

            uint8_t oldv, newv = (uint8_t)v;
            int r = cli_persist_change(&g_mlacc_thr_src, &newv, sizeof(newv),
                                       algo12_store_save, &oldv);
            if (r == CLI_PERSIST_UNCHANGED)
                snprintf(t, sizeof(t), "MF: %u (%s) - unchanged",
                         (unsigned)oldv, NAMES[oldv]);
            else if (r == CLI_PERSIST_SAVED)
                snprintf(t, sizeof(t), "MF: %u (%s) -> %u (%s) - saved",
                         (unsigned)oldv, NAMES[oldv],
                         (unsigned)newv, NAMES[newv]);
            else
                snprintf(t, sizeof(t),
                         "MF: %u (%s) -> %u (%s) - SAVE FAILED; restored %u",
                         (unsigned)oldv, NAMES[oldv],
                         (unsigned)newv, NAMES[newv], (unsigned)oldv);
            cli_putln(t);
        }
        return;
    }
    if (cli_ieq(verb, "MFT")) {                /* target s between noise fires */
        char t[128];
        if (arg == NULL) {
            unsigned cur = (g_mlacc_thr_tgt_s > 0u)
                         ? (unsigned)g_mlacc_thr_tgt_s
                         : (unsigned)MLACC_THR_TGT_DEFAULT;
            snprintf(t, sizeof(t), "m_thr_tgt=%us%s", cur,
                     g_mlacc_thr_tgt_s == 0u ? " (default)" : "");
            cli_putln(t);
        } else {
            if (!cli_require_active_algo(verb, 12u)) return;
            long v = atol(arg);
            if (!(v == 0 || (v >= (long)(1u << MLACC_LEVELS) && v <= 65535))) {
                cli_reject("MFT: 0 (default 3600) or 2048..65535 s");
                return;
            }

            uint16_t oldv, newv = (uint16_t)v;
            int r = cli_persist_change(&g_mlacc_thr_tgt_s, &newv, sizeof(newv),
                                       algo12_store_save, &oldv);
            unsigned old_eff = oldv ? (unsigned)oldv : (unsigned)MLACC_THR_TGT_DEFAULT;
            unsigned new_eff = newv ? (unsigned)newv : (unsigned)MLACC_THR_TGT_DEFAULT;

            if (r == CLI_PERSIST_UNCHANGED)
                snprintf(t, sizeof(t), "MFT: %u s%s - unchanged", old_eff,
                         oldv == 0u ? " (default)" : "");
            else if (r == CLI_PERSIST_SAVED)
                snprintf(t, sizeof(t), "MFT: %u%s -> %u%s s - saved",
                         old_eff, oldv == 0u ? " (default)" : "",
                         new_eff, newv == 0u ? " (default)" : "");
            else
                snprintf(t, sizeof(t),
                         "MFT: %u%s -> %u%s s - SAVE FAILED; restored %u",
                         old_eff, oldv == 0u ? " (default)" : "",
                         new_eff, newv == 0u ? " (default)" : "", old_eff);
            cli_putln(t);
        }
        return;
    }
    if (cli_ieq(verb, "MLP")) {
        if (arg == NULL) {
            cli_reject("MLP <level 0..10> [ns]  (ML lists them)");
            return;
        }

        long n = atol(arg);
        if (n < 0 || n >= MLACC_LEVELS) {
            cli_reject("MLP: level must be 0..10");
            return;
        }

        const char *p2 = arg;
        while (*p2 && *p2 != ' ') p2++;
        while (*p2 == ' ') p2++;

        char t[128];
        if (*p2 == '\0') {
            snprintf(t, sizeof(t), "lim[%ld]=%ldns (%ld units over %us)",
                     n, (long)(g_mlacc_lim[n] >> (n + 2)),
                     (long)g_mlacc_lim[n],
                     (unsigned)(1u << (n + 1)));
            cli_putln(t);
            return;
        }

        if (!cli_require_active_algo(verb, 12u)) return;
        long v = atol(p2);
        long vmax = 500000L >> (n + 2);
        if (v < 1 || v > vmax) {
            snprintf(t, sizeof(t), "MLP: 1..%ld ns at level %ld", vmax, n);
            cli_reject(t);
            return;
        }

        int32_t oldv;
        int32_t newv = (int32_t)(v << (n + 2));
        int r = cli_persist_change(&g_mlacc_lim[n], &newv, sizeof(newv),
                                   algo12_store_save, &oldv);
        long old_ns = (long)(oldv >> (n + 2));

        if (r == CLI_PERSIST_UNCHANGED)
            snprintf(t, sizeof(t),
                     "MLP[%ld]: %ld ns (%ld units) - unchanged",
                     n, old_ns, (long)oldv);
        else if (r == CLI_PERSIST_SAVED)
            snprintf(t, sizeof(t),
                     "MLP[%ld]: %ld -> %ld ns (%ld -> %ld units) - saved",
                     n, old_ns, v, (long)oldv, (long)newv);
        else
            snprintf(t, sizeof(t),
                     "MLP[%ld]: %ld -> %ld ns - SAVE FAILED; restored %ld ns",
                     n, old_ns, v, old_ns);
        cli_putln(t);
        return;
    }
    if (cli_ieq(verb, "ML")) {
        char line[76], fgain[24];
        cli_putln("Algo 12 (multi-level accumulator, after MIS42N):");
        cli_fmt_fixed(fgain, sizeof(fgain), (double)g_mlacc_gain, 3);
        snprintf(line, sizeof(line), " m_gain=%s%s  m_run_level=%u",
                 fgain,
                 g_mlacc_gain <= 0.0f ? " (auto from CT)" : " LSB/ns", (unsigned)g_mlacc_run_level);
        cli_putln(line);
        {
            mlacc_stats_t st;  mlacc_get_stats(&st);
            mlacc_fit_t   ft;  mlacc_get_fit(&ft);
            char sl[80], b1[16], b2[16];
            uint8_t s = g_mlacc_thr_src;
            static const char *const NAMES[4] = {
                "default", "stored table", "sigma formula", "measured"
            };
            /* MF 0 is the sigma formula now, whatever MG says — the limits
             * stopped following the gain (see mlacc_thr_source). */
            unsigned eff = (s != 0u) ? s : 2u;
            snprintf(sl, sizeof(sl), "  limits from: MF %u (%s) -> %s",
                     (unsigned)s, (s < 4u) ? NAMES[s] : "?",
                     (eff < 4u) ? NAMES[eff] : "?");
            cli_putln(sl);
            snprintf(sl, sizeof(sl), "  measured phase noise: %ld ns 1-sigma",
                     (long)st.sigma_ns);
            cli_putln(sl);
            if (eff == 3u) {
                /* The exponent is the whole point of the measured table, so it
                 * gets printed rather than hidden: 0.50 is what the formula
                 * assumes, and anything near 1.00 says averaging is buying this
                 * board nothing and the formula's table would be far too tight
                 * at every level above the bottom. */
                if (ft.valid) {
                    dtostrf((double)ft.exponent, -1, 3, b1);
                    dtostrf((double)((g_mlacc_thr_tgt_s > 0u)
                            ? g_mlacc_thr_tgt_s : MLACC_THR_TGT_DEFAULT), -1, 0, b2);
                    snprintf(sl, sizeof(sl),
                             "  fitted exponent %s over %u levels (0.50 = white), target %ss",
                             b1, (unsigned)ft.levels_used, b2);
                } else {
                    snprintf(sl, sizeof(sl),
                             "  fit not ready: %u of %u levels have enough tests",
                             (unsigned)ft.levels_used, (unsigned)MLACC_FIT_MIN_LVL);
                }
                cli_putln(sl);
            }
        }
        cli_putln("  phase limits by averaging span (units = phase):");
        for (int i = 0; i < MLACC_LEVELS; i++) {
            snprintf(line, sizeof(line), "    %2d: %5us  %4ld ns = %7ld units%s",
                     i, (unsigned)(1u << (i + 1)),
                     (long)(g_mlacc_lim[i] >> (i + 2)), (long)g_mlacc_lim[i],
                     (i == 6) ? "  <- the one derived value" : "");
            cli_putln(line);
        }
        cli_putln("  UNTUNED: only the 128s limit came from a specification.");
        return;
    }
    if (cli_ieq(verb, "EW")) {
        /* flash-wear diagnostics for the ring buffer */
        uint16_t slots = flash_ring_slot_count();
        if (slots == 0) {
            cli_replyf("EW", "ERROR",
                       "reason=storage_not_ready msg=\"flash ring is not initialized\"");
        } else {
            cli_replyf("EW", "OK",
                       "erase_count=%lu slots_used=%u slots_total=%u sector=%u base=0x%08lX",
                       (unsigned long)flash_ring_erase_count(),
                       (unsigned)flash_ring_slots_used(), (unsigned)slots,
                       (unsigned)flash_ring_sector_no(),
                       (unsigned long)flash_ring_base_addr());
        }
        return;
    }

    if (cli_ieq(verb, "SAW")) {
        /* sawtooth (qErr) correction auto/on/off + status. Subtracts the receiver
         * quantization error (UBX-TIM-TP) from the TIC phase. */
        if (arg == NULL) {
            /* Which pulse does the qErr describe, and did we find it?
             * UBX-13003221-R15 p.66: the TIM-TP sent after pulse N-1 belongs
             * to pulse N, and bit 3 of the flags byte says which convention
             * the receiver is using. Both reduce to the same lookup here, but
             * an assumption that is never checked is the one that bites, so
             * print the receiver's own answer AND how often the lookup found
             * its pulse. A paired count near zero means the TIM-TP frame is
             * arriving after the pulse it describes and the correction is
             * being skipped, not misapplied.
             *
             * The lag histogram shows where misses land. The rule accepts +1;
             * anything else means the loop subtracts nothing and steers on a
             * phase with the sawtooth still in it. */
            char line[240], qerr[20];
            if (g_qerr_valid) {
                dtostrf(g_qerr_ns, 0, 1, qerr);
                snprintf(line, sizeof(line),
                         "SAW: %s  qErr=%sns  frames=%lu  TIM-TP=%s  flags=0x%02X  paired=%lu/%lu",
                         cli_saw_mode_name(g_qerr_mode), qerr,
                         (unsigned long)g_qerr_count,
                         g_qerr_mode_next ? "next" : "this",
                         (unsigned)g_qerr_flags,
                         (unsigned long)g_qerr_paired,
                         (unsigned long)(g_qerr_paired + g_qerr_unpaired));
            } else {
                snprintf(line, sizeof(line),
                         "SAW: %s  qErr=--  frames=%lu  TIM-TP=%s  flags=0x%02X  paired=%lu/%lu",
                         cli_saw_mode_name(g_qerr_mode),
                         (unsigned long)g_qerr_count,
                         g_qerr_mode_next ? "next" : "this",
                         (unsigned)g_qerr_flags,
                         (unsigned long)g_qerr_paired,
                         (unsigned long)(g_qerr_paired + g_qerr_unpaired));
            }
            cli_putln(line);

            snprintf(line, sizeof(line),
                     "  lag <-1/0/+1/+2/+3/>=+4  latch:%lu %lu %lu %lu %lu %lu  frame:%lu %lu %lu %lu %lu %lu",
                     (unsigned long)g_qerr_latchlag[0], (unsigned long)g_qerr_latchlag[1],
                     (unsigned long)g_qerr_latchlag[2], (unsigned long)g_qerr_latchlag[3],
                     (unsigned long)g_qerr_latchlag[4], (unsigned long)g_qerr_latchlag[5],
                     (unsigned long)g_qerr_lag[0],      (unsigned long)g_qerr_lag[1],
                     (unsigned long)g_qerr_lag[2],      (unsigned long)g_qerr_lag[3],
                     (unsigned long)g_qerr_lag[4],      (unsigned long)g_qerr_lag[5]);
            cli_putln(line);
        } else {
            uint8_t new_mode;
            if (strcmp(arg, "0") == 0)
                new_mode = QERR_MODE_OFF;
            else if (strcmp(arg, "1") == 0)
                new_mode = QERR_MODE_ON;
            else {
                cli_reject("SAW: use 0 (off) or 1 (on/default); no arg = status");
                return;
            }

            const uint8_t old_mode = g_qerr_mode;
            const bool old_enable = g_qerr_enable;
            char msg[112];

            if (new_mode == old_mode) {
                snprintf(msg, sizeof(msg), "SAW: %s - unchanged",
                         cli_saw_mode_name(old_mode));
                cli_putln(msg);
            } else {
                g_qerr_mode = new_mode;
                g_qerr_enable = (new_mode == QERR_MODE_ON);

                if (settings_save_partial(SET_FLAGS)) {
                    snprintf(msg, sizeof(msg), "SAW: %s -> %s - saved",
                             cli_saw_mode_name(old_mode),
                             cli_saw_mode_name(new_mode));
                    cli_putln(msg);
                } else {
                    g_qerr_mode = old_mode;
                    g_qerr_enable = old_enable;
                    snprintf(msg, sizeof(msg),
                             "SAW: %s -> %s - SAVE FAILED; restored %s",
                             cli_saw_mode_name(old_mode),
                             cli_saw_mode_name(new_mode),
                             cli_saw_mode_name(old_mode));
                    cli_putln(msg);
                }
            }
        }
        return;
    }

    if (cli_ieq(verb, "FR")) {
        /* flash_ring is always enabled in v0.96+ (settings + live data share
         * sector 7). FR is retained as a read-only status command for users
         * familiar with the old toggle. */
        cli_putln("flash_ring: always on (settings + live data in sector 7)");
        cli_putln("Use 'EW' for wear diagnostics.");
        return;
    }

    /* ---- RB — warm reboot: software reset, EEPROM kept ----
     * Restarts the firmware via NVIC_SystemReset(). Settings (PWM, model,
     * calibration, LTIC params in the flash ring) are preserved, so after
     * reboot the OCXO — still warm — recalls its disciplined state. Does NOT
     * auto-save first; run ES beforehand if you have unsaved changes. */
    if (cli_ieq(verb, "RB")) {
        cli_putln("Warm reboot (settings kept). Resetting...");
        vTaskDelay(pdMS_TO_TICKS(150));   /* let the line flush */
        NVIC_SystemReset();
        return;                           /* not reached */
    }
    /* ---- CR YES — cold restart: wipe settings, then software reset ----
     * Resets to compile-time defaults (PWM=DEFAULT, survey-in from scratch,
     * no learned OCXO model, LTIC params reset) and reboots, as if powered on
     * for the first time. The flash ring sector is marked invalid so the next
     * boot falls back to defaults. Requires the literal confirmation "CR YES"
     * because it discards the learned model (days to rebuild). */
    if (cli_ieq(verb, "CR")) {
        if (arg != NULL && cli_ieq(arg, "YES")) {
            cli_putln("Cold restart: wiping settings and rebooting...");
            persist_erase();
            vTaskDelay(pdMS_TO_TICKS(150));
            NVIC_SystemReset();
        } else {
            cli_putln("Cold restart wipes settings (PWM, model, calibration, "
                      "LTIC). Type 'CR YES' to confirm.");
        }
        return;
    }

    /* ---- SW - stack watermarks ---- */
    /* ---- TL: the per-task load on the telemetry line ---- */
    if (cli_ieq(verb, "TL")) {
        if (arg) {
            if (arg[0] == '0' || arg[0] == '1') {
                g_cpu_task_line = (arg[0] == '1');
            } else {
                cli_putln("TL: 0 = off, 1 = on");
                return;
            }
        }
        /* Deliberately NOT stored. The line is a diagnostic for a session at
         * the bench, it costs a line of telemetry every second, and a setting
         * that survives a reboot is one nobody remembers turning on. Every
         * boot starts quiet. */
        cli_putln(g_cpu_task_line
                  ? "TL: per-task load ON in telemetry (not stored - off after reset)"
                  : "TL: per-task load off (SW still shows it once)");
        return;
    }

    if (cli_ieq(verb, "SW")) {
        cli_putln("Stack high-water marks (min free words since start):");
        char tmp[56];
        #define SWPR(h, name) \
            snprintf(tmp, sizeof(tmp), "  %-12s %4u w free", name, \
                (unsigned)((h) ? uxTaskGetStackHighWaterMark(h) : 0u)); \
            cli_putln(tmp);
        SWPR(xFreqRelayTask, "FreqRelay");
        SWPR(xControlTask,   "Control");
        SWPR(xGpsTask,       "GPS");
        SWPR(xCliTask,       "CLI");
        SWPR(xSensorTask,    "Sensor");
        SWPR(xDisplayTask,   "Display");
        SWPR(xUptimeTask,    "Uptime");
        snprintf(tmp, sizeof(tmp), "  Heap free:  %u B",
                 (unsigned)xPortGetFreeHeapSize());
        cli_putln(tmp);
        #undef SWPR

        /* CPU per task. One-shot here because that is when it is wanted — the
         * question "what is the board spending its time on" is asked, not
         * watched. TL 1 puts the same numbers on the telemetry line for anyone
         * who does want to watch them. */
        {
            cpu_task_t t[CPU_TASKS_MAX];
            uint8_t n = cpu_tasks_get(t, CPU_TASKS_MAX);
            uint16_t f = cpu_tasks_filled();
            if (n == 0) {
                cli_putln("CPU per task: no switches counted yet");
            } else {
                if (f >= CPU_WINDOW_S)
                    cli_putln("CPU per task (mean over the last 100 s):");
                else {
                    snprintf(tmp, sizeof(tmp),
                             "CPU per task (only %u s of 100 so far):", (unsigned)f);
                    cli_putln(tmp);
                }
                for (uint8_t i = 0; i < n; i++) {
                    snprintf(tmp, sizeof(tmp), "  %-12s %5u.%02u %%",
                             t[i].name, (unsigned)(t[i].pct100 / 100u),
                             (unsigned)(t[i].pct100 % 100u));
                    cli_putln(tmp);
                }
                if (n >= (uint8_t)CPU_TASKS_MAX)
                    cli_putln("  (slot table full - any further task is uncounted)");
                cli_putln("  Shares of switched time; interrupt time lands on the");
                cli_putln("  task it interrupted, so these are 'processor was here'.");
            }
        }

        /* Uptime source and the MCU clock error that made it worth changing.
         * Uptime is counted from the PPS now, so this number no longer affects
         * the clock — but it is the only figure the box has about its own
         * crystal, it costs nothing to keep, and it is what would tell you the
         * board came up on the internal RC oscillator instead of the crystal. */
        {
            uint32_t last = gUpPpsMs;
            bool     live = (last != 0u) && ((millis() - last) < 1500u);
            snprintf(tmp, sizeof(tmp), "  Uptime:     %lu s  (%s)",
                     (unsigned long)gUpSecs,
                     live ? "PPS" : "holdover - MCU crystal");
            cli_putln(tmp);
            if (gMcuPpm == INT32_MIN)
                cli_putln("  MCU clock:  measuring (needs 1024 s of PPS)");
            else {
                snprintf(tmp, sizeof(tmp), "  MCU clock:  %+ld ppm vs GPS",
                         (long)gMcuPpm);
                cli_putln(tmp);
            }
        }
        return;
    }

    /* ---- Unknown ---- */
    cli_puts("Unknown command: "); cli_putln(verb);
    cli_putln("Type H for help");
}

/* -----------------------------------------------------------------------
 * vCliTask - reads serial line by line, dispatches commands
 * ----------------------------------------------------------------------- */
void vCliTask(void *pvParameters)
{
    (void)pvParameters;

    static char buf[64];
    int pos = 0;

    for (;;)
    {
        if (CLI_SERIAL.available() > 0) {
            char c = (char)CLI_SERIAL.read();
            /* Line-based input only: RP/RR pause and resume the telemetry.
             * A bare-TAB/bare-ESC toggle was tried here after Alan's
             * suggestion and REMOVED: real terminals and the tuner send
             * CR/LF-terminated lines and never a bare TAB or ESC, so the
             * feature could not be reached from the tools people actually
             * use. RP and RR do the same job and work everywhere. */
            if (c == '\n' || c == '\r') {
                if (pos > 0) {
                    buf[pos] = '\0';
                    dispatch(buf);
                    pos = 0;
                }
            } else {
                if (pos < (int)sizeof(buf) - 1)
                    buf[pos++] = c;
            }
        } else {
            vTaskDelay(pdMS_TO_TICKS(10));
        }
    }
}
