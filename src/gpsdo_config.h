/**
 * gpsdo_config.h — Compile-time configuration
 *
 * Part of GPSDO FreeRTOS
 * Author:   J. M. Niewiński
 * GitHub:   https://github.com/jmnlabs/GPSDO_FreeRTOS
 * Based on: GPSDO v0.06c by André Balsa
 * AI:       Claude Opus 5 (Anthropic), GLM-5.3 Max (Z.ai), Qwen3.8-Max
 *
 *
 * All hardware features, pin assignments, display selection, RTOS task
 * priorities and stack sizes are controlled here.  Sanity checks enforce
 * mutual exclusion rules
 *
 * OUT_SERIAL macro routes all user-facing output to Serial2 when
 * GPSDO_BLUETOOTH is defined, or to Serial (USB) otherwise.
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/* ── Serial buffers ─────────────────────────────────────────────────────
 * The serial RX/TX buffer sizes are set in build_opt.h (in the sketch
 * folder) as compiler flags, NOT here. A #define in this header does not
 * reach HardwareSerial.cpp in the STM32duino core (separate translation
 * unit), so it would be silently ignored. See build_opt.h:
 *     -DSERIAL_RX_BUFFER_SIZE=256 -DSERIAL_TX_BUFFER_SIZE=256
 * ────────────────────────────────────────────────────────────────────── */

/* ── Version ─────────────────────────────────────────────────────────── */
#define PROGRAM_NAME     "GPSDO"
#define PROGRAM_VERSION  "v1.08zz"

/* ── Development / startup options ─────────────────────────────────────
 * GPSDO_FASTBOOT shortens warmup, calibration and survey-in timing so
 * repeated flash/reboot/test cycles do not require the full normal delays.
 * Disable it for normal long-term operation and final validation. */
#define GPSDO_FASTBOOT
#define DEBUG_BUILD_TAG ""

/* ---- Serial output macro ----
 * OUT_SERIAL routes user-facing output to Serial2 (Bluetooth) or Serial
 * (USB). It depends on GPSDO_BLUETOOTH, so it is defined LATER in this file,
 * AFTER all feature switches — otherwise GPSDO_BLUETOOTH would not yet be
 * visible here and OUT_SERIAL would always resolve to USB. See the
 * "Derived macros" section below. */
#define AUTHOR_NAME      "J. M. Niewinski (jmnlabs)"   /* this firmware's author (ASCII for serial) */
#define ORIG_AUTHOR_NAME "Andre Balsa"   /* author of the original GPSDO v0.06c (ASCII for serial) */

/* ── Feature switches ────────────────────────────────────────────────── */

/* ── OLED display type — select exactly one, or comment all out ──────── */
#define GPSDO_OLED_SH1106        /* SH1106  128x64 I2C — original hardware */
//#define GPSDO_OLED_SSD1306       /* SSD1306 128x64 I2C                     */
//#define GPSDO_OLED_SSD1309       /* SSD1309 128x64 I2C (same init as 1306) */
#define GPSDO_OLED_FLIP   1   /* 1 = rotate OLED 180°, 0 = normal orientation */

// Counter input select: HIGH = OCXO 10 MHz, LOW = external FCin
#define PIN_FCSEL     PB2

/* ── OLED page alternation: seconds per page ─────────────────────────── */
#define OLED_PAGE_SWITCH_SECS   10u   /* flip between page A and B every N seconds */

/* ── LCD line-2 rotation: seconds per view ──────────────────────────── */
#define LCD_LINE2_SWITCH_SECS   10u   /* rotate line 2 content every N seconds     */

/* ── Remaining feature switches (sensors, comms, GPS timing, etc.) ───── */
//#define GPSDO_AHT10
//#define GPSDO_BMP280_I2C
#define GPSDO_BME280_I2C
#define GPSDO_INA219
#define GPSDO_OCXO_TEMP          /* one exclusive OCXO temp sensor: PCT2075/TMP1075/SE95/TMP116 */
#define GPSDO_OCXO_TEMP_ADDRESS 0x48
//#define GPSDO_BLUETOOTH
/* GPSDO_BLUETOOTH_PARALLEL — USB + Bluetooth at the same time: telemetry, CLI
 * and boot output mirror to BOTH ports, and commands are accepted from either.
 * Needs the Serial2 wiring (PA2/PA3). This switch supersedes GPSDO_BLUETOOTH;
 * leave that one off when using parallel mode. */
#define GPSDO_BLUETOOTH_PARALLEL
/*
 * The remote serial/TCP bridge path can lose back-to-back startup log records.
 *
 * During early boot the RTOS scheduler is not running yet, so structured
 * LOG1 records are emitted synchronously. Serial2.flush() only guarantees
 * that bytes have left the STM32 UART; it does not guarantee that the
 * downstream bridge/client path has consumed them.
 *
 * Give the transport a short inter-record guard during early boot.
 * This does not affect normal runtime logging after the scheduler starts.
 */
#define GPSDO_BT_BOOT_GUARD_MS 40
#define GPSDO_VCC
#define GPSDO_VDD
#define GPSDO_UBX_CONFIG

/* Chinese u-blox CLONE (fake M8N etc.): talk NMEA only, configure nothing.
 * Clones answer the baud probe but ignore CFG-MSG/CFG-NAV5 and lack
 * survey-in and TIM-TP; the unanswered config stream can even upset their
 * auto-baud (module goes silent → "acquiring" until a T-tunnel re-probe).
 * With this defined the firmware probes the baud rate and sends NOTHING
 * else. Discipline is unaffected (PPS never needed UBX); you lose NMEA
 * silencing, stationary mode, survey-in/Time Mode and qErr.
 * Leave commented out for genuine u-blox modules. */
 
//#define GPSDO_FAKE_UBLOX

/* ── GPS timing module (LEA-6T / LEA-M8T) ─────────────────────────────
 *
 * Uncomment to enable Time Mode (survey-in → time-only fix) on a u-blox
 * timing receiver. Survey-in runs at every power-up; it averages the
 * antenna position, then switches to a fixed-position time solution with
 * a much cleaner 1PPS (single-satellite timing, no navigation jitter).
 *
 * Position is still reported in NMEA after survey-in (the frozen, averaged
 * fix), so location display and auto-timezone (TO A) keep working.
 *
 * Protocol: both LEA-6T and LEA-M8T (TIM 1.10, PROTVER 22) use the SAME
 * messages — CFG-TMODE2 (0x06 0x3D) to start survey-in and TIM-SVIN
 * (0x0D 0x04) to read progress. (CFG-TMODE3/NAV-SVIN is only on newer
 * high-precision firmware like NEO-M8P/ZED-F9P, not on these timing units;
 * verified in u-center against a LEA-M8T-0 / TIM 1.10.)
 *
 * NEO-M8T is fully compatible with LEA-M8T here (same M8 + FW3, same
 * CFG-TMODE2/TIM-SVIN) — no code change needed beyond this switch.
 *
 * ZED-F9T (Gen9) is also supported: ubx_start_survey_in() additionally tries
 * a CFG-VALSET (CFG-TMODE-* keys) variant, and the monitor falls back to
 * NAV-SVIN (0x01 0x3B) when TIM-SVIN does not answer. Tested on real hardware
 * by EEVblog user danieljw. The legacy CFG-NAV5 sent for stationary mode may
 * NAK on an F9T; that is tolerated (the survey-in path is independent).
 *
 * Survey-in ends when EITHER limit is met (whichever comes first):       */
#define GPSDO_GPS_TIMING     /* u-blox timing rx: LEA-6T / LEA/NEO-M8T / ZED-F9T */
#ifdef GPSDO_FASTBOOT        /* minimum survey-in duration [s]     */
  #define GPSDO_SVIN_MIN_SECS   30u
#else
  #define GPSDO_SVIN_MIN_SECS  300u
#endif
#define GPSDO_SVIN_ACC_LIMIT  5000u   /* position accuracy limit [mm] (5 m) */
#define GPSDO_PICDIV
/* GPSDO_LTIC REQUIRES THE PHYSICAL RAMP DETECTOR ON PA1. It is not a software
 * option: the algorithms behind it (10, 11 and 12) read a real voltage ramp
 * built by an external charge/discharge circuit — the PPS starts the ramp, the
 * OCXO-derived edge stops it, and PA1 samples what is left. Without that
 * circuit PA1 is a floating analog input, ADC noise is read as a phase in
 * nanoseconds, and the loop disciplines the oscillator against nothing.
 * Enable this ONLY if the detector hardware is fitted; a counter-only board
 * leaves it commented out and can use the primitive counter loop (algorithm 0). */
#define GPSDO_LTIC           /* Lars' TIC: read Vphase on PA1, discharge 1nF capacitor */
/* GPSDO_EEPROM removed in v1.00: persistence is 100% flash ring
 * (settings_store + live_store, sector 7). See doc/FLASH_RING_BRINGUP_*. */
/* ---- Control-voltage output --------------------------------------------
 * Without GPSDO_PWM_DITHER, the control-voltage output is plain PWM on
 * PIN_VCTL_PWM: about 50 uV per step at 3.3 V, near 2.7e-11 fractional on
 * a 5.3 Hz/V oscillator.
 *
 * GPSDO_PWM_DITHER replaces the plain 16-bit PWM with a shorter PWM whose duty
 * is dithered from period to period, giving 24 bits after the filter. Idea from
 * Alan Cashin (MIS42N); the table is replayed by DMA rather than run in an
 * interrupt, so it costs no measurable CPU.
 *
 * The point is the carrier, not the extra bits. At 13 bits the carrier is
 * 12.2 kHz against 2 kHz now, which lets the filter corner move from 0.7 Hz to
 * 4.2 Hz for the same ripple — a six-fold shorter time constant, and filter delay
 * goes straight into the loop as phase lag.
 *
 * Same pin (PB9, TIM4 CH4), so the existing filter and wiring are unchanged.
 * Costs 2 x 2^(24-N) x 2 bytes of RAM: 8 KB at 13 bits, 16 KB at 12. */
#define GPSDO_PWM_DITHER
#define GPSDO_PWM_DITHER_BITS  13   /* 12 = 24.4 kHz/16 KB, 13 = 12.2 kHz/8 KB */

/* Historical bring-up aid; OFF by default per the v1.06 policy. */
/* #define GPSDO_GEN_2kHz_PB5 */

/* Optional digital PPS delay measurement. Enable only after PA6/PA7/PB0 wiring
 * is installed and verified. TIM3 is dedicated to this function. */
#define GPSDO_PPS_CAPTURE
#if defined(GPSDO_PPS_CAPTURE) && defined(GPSDO_GEN_2kHz_PB5)
  #error "GPSDO_PPS_CAPTURE requires exclusive use of TIM3"
#endif


/* ── Sanity checks ───────────────────────────────────────────────────── */
#if defined(GPSDO_OLED_SH1106) && defined(GPSDO_OLED_SSD1306)
  #error "Select only one OLED type"
#endif
#if defined(GPSDO_OLED_SH1106) && defined(GPSDO_OLED_SSD1309)
  #error "Select only one OLED type"
#endif
#if defined(GPSDO_OLED_SSD1306) && defined(GPSDO_OLED_SSD1309)
  #error "Select only one OLED type"
#endif
/*
 * The control-voltage output supports plain PWM and dithered PWM on PB9/TIM4.
 * The DAC command can switch between those two modes at runtime when both are
 * compiled in.
 */
/* ── Convenience alias: any OLED defined ────────────────────────────── */
#if defined(GPSDO_OLED_SH1106) || defined(GPSDO_OLED_SSD1306) || defined(GPSDO_OLED_SSD1309)
  #define GPSDO_OLED
#endif

/* ── Derived macros (must come AFTER all feature switches) ────────────────
 * OUT_SERIAL depends on the comms switches, so it is evaluated here — after
 * they are defined above. In parallel mode all user-facing output goes to the
 * tee (USB + Bluetooth); with plain Bluetooth it goes to Serial2; otherwise to
 * USB Serial (still available for low-level boot diagnostics regardless).
 * CLI_SERIAL and REPORT_SERIAL follow the same pattern in their .cpp files. */
#if defined(GPSDO_BLUETOOTH_PARALLEL)
  /* g_serial is a GpsdoSerial (defined in gpsdo_serial_tx.h). We must NOT include that
   * header here — this file is inside an extern "C" block and gpsdo_serial_tx.h pulls
   * in Arduino.h with C++ templates, which are illegal under C linkage. Each
   * .cpp that uses OUT_SERIAL includes gpsdo_serial_tx.h itself, outside extern "C". */
  #define OUT_SERIAL g_serial
#elif defined(GPSDO_BLUETOOTH)
  #define OUT_SERIAL Serial2
#else
  #define OUT_SERIAL Serial
#endif


/* Serial TX transport.
 * Queue full = producer waits; output is not silently discarded.
 * Serial2 line pacing protects simple serial/TCP bridges from long bursts.
 * Set the line gap to 0 for a future peer with robust flow control. */
#define GPSDO_SERIAL_TX_CHUNK        128u
#define GPSDO_SERIAL_TX_QUEUE_DEPTH   24u
#define GPSDO_SERIAL_TX_STACK        512u
#define GPSDO_SERIAL_TX_PRIORITY     (tskIDLE_PRIORITY + 2u)
/*
 * Optional inter-line pacing for Serial2.
 *
 * This was introduced while debugging serial-gateway truncation with
 * ESP Easy, whose bridge could overrun on long bursts. A more robust
 * gateway (Tasmota) handled the same traffic correctly at 57600 baud
 * with no pacing, so the normal setting is 0 ms.
 *
 * Increase only if a downstream serial bridge cannot reliably absorb
 * sustained output bursts and has no better flow-control mechanism.
 */
#define GPSDO_SERIAL2_LINE_GAP_MS      0u

/* ── Pin definitions ─────────────────────────────────────────────────── */
#define PIN_UTCPPS_EN    PC13  /* Active high output gate; held high for now */
#define PIN_ALARM_LED   PB8
#define PIN_VCTL_PWM     PB9
#define PIN_VCTL_ADC     PB1
#define PIN_VCC_DIV2     PA0
#define PIN_OCXO_ETR     PA15
#define PIN_GPSPPS_TIM2  PB10 /* TIM2 CH3: GPSPPS */
#define PIN_GPSPPS_TIM3  PA6  /* TIM3 CH1: GPSPPS */
#define PIN_UTCPPS_TIM3  PA7  /* TIM3 CH2: UTCPPS after output gate */
#define PIN_PICPPS_TIM3  PB0  /* TIM3 CH3: PICPPS before output gate */
#define PIN_TEST_2KHZ    PB5
#define PIN_PICDIV_ARM   PB3
#define PIN_BT_RX        PA3   /* Bluetooth UART (Serial2) RX — module TX  */
#define PIN_BT_TX        PA2   /* Bluetooth UART (Serial2) TX — module RX  */

/* ── LTIC (Lars TIC) ────────────────────────────────────────────────── */
#ifdef GPSDO_LTIC
  #define PIN_LTIC_VPHASE   PA1   /* ADC input + open-drain output to discharge 1nF cap */
  #define LTIC_DISCHARGE_MS   1   /* ms to discharge 1nF capacitor via open-drain low   */
  #define LTIC_OVERSAMPLE    15   /* LRM 0: legacy median reader; odd count gives a true middle */
  /* LRM 1 (default): direct ADC1 conversions around the PPS edge. */
  #define LTIC_EDGE_N        64
  #define LTIC_ADC_CHANNEL    1   /* PA1 = ADC1_IN1 */
  /* How many consecutive railed cycles with no improvement in |e_freq| before
   * the loop declares a runaway and freezes. A cold or far-off OCXO rails the
   * detector while it is legitimately being pulled in, so the guard waits for
   * evidence that the correction is NOT working rather than firing on a large
   * error alone. ACQ corrects every 5 s, so 5 cycles is roughly 25 s of no
   * progress. Raise it if a very sluggish OCXO gets frozen mid-acquisition. */
  #define LTIC_RUNAWAY_STALL  5
  /* Active discharge for the CURRENT-SOURCE ramp detector variant. Leave this
   * commented out for the classic RC Kaashoek detector — that one self-clears
   * through leakage and driving PA1 low would corrupt the measured charge. Only
   * enable it if you have rebuilt the front end as a gated current integrator
   * (diode-hold cap with no leakage path), where the cap must be actively zeroed
   * after each read. LTIC_RESET_US is the low-pulse width; a few microseconds is
   * plenty to sink the cap through PA1's drive. */
  // #define GPSDO_LTIC_ACTIVE_RESET   /* current-source variant only — see docs */
  #define LTIC_RESET_US       5   /* PA1 low-pulse width to zero the hold cap (us)      */
  /* Fallback voltage-to-time calibration constant for the TIC ramp. The TIC
   * charges a 1 nF capacitor with constant current during the GPS-1PPS ->
   * OCXO-1PPS interval, so the latched voltage tracks phase difference.
   *
   * This compile-time value is only a fallback. The `LC` command measures the
   * actual detector slope for each board and stores ns_per_volt, reference_voltage_v and
   * range_ns in hardware calibration. The LTIC timing path and displays use that
   * measured calibration.
   *
   * Leave this at 0 for normal operation: displays show volts until a valid LC
   * calibration is available, then show phase in nanoseconds. */
  #define LTIC_NS_PER_VOLT    0.0f /* 0 = use measured LC calibration (normal) */
  /* Self-calibration (LC command) parameters. LC forces a small PWM offset so
   * the phase ramps linearly across the detector, measures the ramp rate from
   * the TIM2 frequency error, and regresses the TIC voltage vs time to get the
   * slope. LTIC_CAL_PWM_OFFSET sets how hard to push (bigger = faster ramp,
   * but must stay inside the OCXO's pull range); LTIC_CAL_SECS is how long to
   * log. A narrow detector (small ns range) needs a SLOW ramp or the phase
   * wraps every second and every sample rails — LC scales this offset down
   * automatically when it measures a fast drift, but the starting value is kept
   * small (60 LSB) so it is gentle by default. */
  #define LTIC_CAL_PWM_OFFSET   70   /* LSB added to centre PWM during LC  */ 
  #define LTIC_CAL_SECS        300u  /* seconds of ramp logging. Sized for a    
                                      /* wide detector window: LVC74 @ 3.3 V
                                      * spans ~700+ ns, so at ~4 ns/s the sweep
                                      * needs ≥ ~180 s of clean ramp plus margin
                                      * for a railed start. 300 s covers ~1200
                                      * ns with room to spare. (HC74 @ 5 V was
                                      * narrower and fit in 180 s.)            */
  #define LTIC_DET_PERIOD_NS  100.0  /* unambiguous range of the phase detector */
                                      /* = one period of its clock. The xx74
                                      * flip-flop is clocked at 10 MHz here, so
                                      * 100 ns BY CONSTRUCTION — a physical
                                      * constant, not something to estimate.
                                      * (Lars' HC4046 at 1 MHz would be 1000.) */
  /* Operating-point anchor for the calibration (Option D).
   *
   * The ramp detector is exponential, so ns/V is NOT constant along it, and a
   * whole-transit average (range/span) depends on where the picDIV arm happened
   * to park the phase — back-to-back runs disagreed ~20 %. Two full 1 s-resolved
   * runs showed the local slope dV/dt is REPEATABLE to ~0.3 % in a narrow band
   * near ~1.85 V and diverges above and below it. That voltage is the physical
   * sweet spot of THIS detector (Vsat·(1−1/e) ≈ 0.63·Vsat, near the middle of
   * its usable range and clear of Dan Wiering's measured dead zones: the diode
   * drop + pull-down below ~0.05 V, and the ADC rail/wraparound near 3.3 V).
   * We anchor the loop's reference_voltage_v at 0.632·Vsat (measured per board by LC)
   * and read ns/V from the local slope in a ±window around it, instead of
   * averaging the whole ramp.
   *
   * NOTE: on the reference board (LVC74 @ 3.3 V, 1k/1n ramp) that sweet spot
   * lands near 1.85 V, since Vsat ≈ 2.93 V. LC now derives the anchor from the
   * measured Vsat rather than a fixed constant, so it adapts to any detector;
   * see do_ltic_calibrate() in gpsdo_control.cpp. */
  #define LTIC_ANCHOR_WIN_V   0.20f  /* half-width for the local-slope fit [V] */
#define LTIC_CAL_MIN_POINTS   12   /* reject fit with fewer samples          */
#endif

/* ── OCXO / frequency ────────────────────────────────────────────────── */
#define BASE_FREQ        10000000UL
#define FREQ_LOWER       9999500UL
#define FREQ_UPPER       10000500UL
#define CIRCBUF_SIZE     20000u

/* ── Timing ──────────────────────────────────────────────────────────── */
#define OCXO_WARMUP_SECS      300u
#ifdef GPSDO_FASTBOOT
  #define OCXO_CALIB_SECS      15u
#else
  #define OCXO_CALIB_SECS      60u
#endif
#define TUNNEL_TIMEOUT_SECS 300u
#define POS_LOST_TIMEOUT_MS 10000u   /* ms without position fix before clearing pos_valid */
#define PPS_LOST_TIMEOUT_MS 10000u   /* GPS 1PPS considered lost after this interval */
#define PICDIV_PPS_FRESH_MS  1500u   /* Maximum PPS age allowed before arming picDIV */
#define PICDIV_ARM_MS       1001u

/* ── Holdover blink period (ms) ──────────────────────────────────────── */
#define HOLDOVER_BLINK_MS   500u   /* OLED/LCD [H] blink period (ms) */
#define LED_SLOW_BLINK_MS  1000u   /* Alarm LED slow pulse — manual holdover */
#define LED_FAST_BLINK_MS   200u   /* Alarm LED fast pulse — fix lost / auto holdover */

/* ── Default PWM (pre-calibration start point) ────────────────────────
 *
 * The OCXO type no longer needs to be selected: CT measures the actual plant
 * gain K and finds the PWM code that centres the oscillator at 10 MHz.
 *
 * Before the first CT run, the loop starts from a universal mid-range
 * value. PWM DAC output is 0..3.3 V (STM32 Vcc); 32767 is the 16-bit
 * midpoint ≈ 1.65 V, a safe neutral start for any 0..4 V EFC oscillator.
 * CT auto-saves plant calibration and the resulting live PWM.
 * ──────────────────────────────────────────────────────────────────── */
#define DEFAULT_PWM_OUTPUT  32767u   /* 16-bit midpoint ~1.65 V */

/* ── RTOS task priorities ────────────────────────────────────────────── */
#define PRI_ISR_RELAY    (configMAX_PRIORITIES - 1)
#define PRI_CONTROL      (configMAX_PRIORITIES - 2)
#define PRI_GPS          (configMAX_PRIORITIES - 3)
#define PRI_CLI          (configMAX_PRIORITIES - 4)
#define PRI_SENSORS      (configMAX_PRIORITIES - 5)
#define PRI_DISPLAY      (configMAX_PRIORITIES - 6)
#define PRI_UPTIME       (configMAX_PRIORITIES - 7)

/* ── RTOS stack sizes (words = 4 bytes each) ─────────────────────────────
 *
 * FreqRelayTask: PpsEvent processing and frequency ring buffer math.
 *                                                          192 words = 768B
 * ControlTask:   Calibration, control-loop math, ADC reads and
 *                persistent calibration/live state storage.
 *                                                          832 words = 3328B
 * GpsTask:       TinyGPS++ state machine, NMEA/UBX processing,
 *                receiver configuration and PPS timing adjustment.
 *                                                          640 words = 2560B
 * CliTask:       Command parsing, formatted responses and
 *                persistent settings storage.
 *                                                          768 words = 3072B
 * SensorTask:    Sensor acquisition and I2C library calls.
 *                                                          384 words = 1536B
 * DisplayTask:   Serial report formatting and display updates.
 *                                                          512 words = 2048B
 * UptimeTask:    Uptime counting and string formatting.
 *                                                          192 words = 768B
 *
 * Verify stack margins with SW after significant firmware changes.
 * ─────────────────────────────────────────────────────────────────────── */
#define STACK_ISR_RELAY  192
#define STACK_CONTROL    832   /* writes the ring too: CT auto-save, live_store */
#define STACK_GPS        640   /* Includes runtime PPS timing configuration */
/* CLI and CONTROL both write the flash ring, and that path is stack-hungry:
 * fr_write() builds a 512-byte slot image and a second 512-byte read-back copy
 * on the stack, and settings_store adds a ~324-byte SettingsBlock_t on top —
 * about 1.4 KB before any call frames. The old 1 KB CLI stack overflowed and
 * corrupted its neighbour: the symptom was the board printing the save
 * confirmation and then hanging, with the display frozen. Sized with ~1 KB of
 * head-room over the measured worst case; check with SW after any change. */
#define STACK_CLI        768
#define STACK_SENSORS    384
#define STACK_DISPLAY  512
#define STACK_UPTIME     192

#ifdef __cplusplus
}
#endif

/* g_serial declaration for parallel USB+Bluetooth. This sits AFTER the extern "C"
 * block above, because gpsdo_serial_tx.h pulls in Arduino.h (C++ templates), which is
 * illegal under C linkage. Every .cpp includes this config header, so declaring
 * g_serial here makes the OUT_SERIAL macro resolve everywhere without touching each
 * file. The single definition lives in the .ino. */
#if defined(__cplusplus) && defined(GPSDO_BLUETOOTH_PARALLEL)
  #include "gpsdo_serial_tx.h"
  extern GpsdoSerial g_serial;
#endif
