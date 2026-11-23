# GPSDO FreeRTOS — User Manual

## 1. Project overview

A GPS-disciplined oscillator (GPSDO) is a precision 10 MHz frequency source in which an oven-controlled crystal oscillator (OCXO) provides the short-term frequency stability while GPS provides the long-term frequency and time reference.

This firmware runs on an STM32F411 BlackPill and disciplines the OCXO using frequency measurements referenced to GPS 1PPS together with phase measurements from the LTIC detector.

The OCXO's 10 MHz output is also divided by picDIV to produce a single `PPSUTC` signal. The firmware arms picDIV, and an arriving physical GPS PPS edge synchronizes the `PPSUTC` rising edge to the UTC second. That same signal is used by the LTIC as the local PPS reference and is buffered to the front-panel BNC. After synchronization, `PPSUTC` continues from the local OCXO even if the GPS reference is later lost.

Once calibrated, the GPSDO is designed to operate largely automatically. Startup progress, control state, lock state and faults are reported through the serial interface and OLED display.


## Terminology

| Term | Meaning |
|---|---|
| `CT` | OCXO control calibration; centres PWM and measures plant gain `K` |
| `LC` | LTIC detector calibration |
| `LTIC` | phase/time-interval detector path |
| `PWM` | digital control value used to tune the OCXO |
| `Vctl` | measured OCXO control voltage |
| `Vphase` | LTIC detector voltage |
| `PPSUTC` | OCXO-derived 1 PPS signal from picDIV; synchronized to the GPS/UTC second when picDIV is armed, used by LTIC, and buffered to the front-panel BNC |
| `qErr` | receiver PPS quantization/sawtooth correction |
| `dph` | current corrected instantaneous phase sample |
| `phase` | filtered/estimated phase used by the active algorithm |
| `ACQ` | lock state: discipline active, lock being acquired |
| `FLCK` | lock state: frequency lock |
| `PLCK` | lock state: phase lock |
| `D-ACQ` | OLED label for `DISCIPLINE` + `ACQ` |
| `D-FLCK` | OLED label for `DISCIPLINE` + `FLCK` |
| `D-PLCK` | OLED label for `DISCIPLINE` + `PLCK` |
| `MHOLD` | manual holdover |
| `AHOLD` | auto holdover after reference loss |
| `WGPS` | waiting for GPS fix |
| `WPPS` | waiting for PPS |
| `WFREQ` | waiting for fresh 100-second frequency average |
| `WARMUP` | OCXO warm-up |
| `CALIB` | calibration |

## 2. Building and flashing

### 2.1 Prerequisites

Before building and flashing the firmware, you need:

- PlatformIO installed
- the GPSDO project source
- an ST-Link programmer or a USB-C data cable for DFU programming
- a USB data cable for the serial console
- a serial terminal capable of 115200 baud
- an assembled and powered GPSDO board

### 2.2 Building the firmware

The firmware is built with PlatformIO for the STM32F411 BlackPill.

From the project directory, run:

```bash
pio run
```

PlatformIO selects the required STM32 framework and project dependencies from the repository configuration.

A successful build produces the firmware image for the `blackpill_f411ce` target.

### 2.3 Flashing

To upload using the programmer configured in PlatformIO:

```bash
pio run -t upload
```

The STM32F411 can also be programmed using ST-Link or its built-in DFU bootloader.

With ST-Link V2, the board normally resets automatically after programming and the new firmware starts immediately. Depending on the programming method, a manual reset is required before the new firmware starts.

### 2.4 Do not erase the calibration data

The STM32 flash also contains the GPSDO's saved settings and calibration data.

A normal firmware upload preserves this data.

**Do not perform a full-chip erase on a calibrated unit unless you intentionally want to remove all saved settings and calibration.**

If the stored data is erased, the firmware will start from defaults and the unit must calibrate again before normal operation.


## 3. First startup

The normal first startup is automatic. The operator mainly needs to watch the control state and allow each prerequisite to complete.

The unit reports one control state at a time. GPS acquisition and PPS monitoring can continue in background tasks while another control state is displayed. The normal startup order is:

```text
WARMUP
   |
   v
WAIT_GPS
   |
   v
WAIT_PPS
   |
   v
CALIBRATION, if required
   |
   v
WAIT_FREQ
   |
   v
DISCIPLINE
```

Each state represents the first unsatisfied prerequisite in that order. States whose requirements are already satisfied are skipped. For example, an already-calibrated unit proceeds from `WAIT_PPS` directly to `WAIT_FREQ`. GPS acquisition can still progress in the background while `WARMUP` is displayed.

### 3.1 Connect

Connect the GPS antenna, power the GPSDO and open a serial terminal on the USB serial interface.

Use:

```text
Baud rate:    115200
Data:         8 bit
Parity:       none
Stop:         1 bit
Flow Control: none
```

After reset, the firmware prints startup diagnostics, checks the hardware, restores saved data, and identifies and configures the GPS receiver.

The startup messages report useful information such as:

- reset reason
- saved configuration and calibration status
- GPS receiver detection and configuration
- sensor and hardware checks
- OCXO warm-up status

Some GPS receivers do not support every optional configuration command. A warning about an unsupported receiver feature does not necessarily indicate a fault; the firmware continues using the capabilities that are available.

Problems that prevent normal operation are reported together with the reason or fallback where possible.

### 3.2 WARMUP

`WARMUP` remains active until the OCXO reaches the configured warm-up temperature threshold or the configured maximum warm-up time expires. When either condition is met, warm-up is considered complete.

During this time the control status shows:

```text
Control: OCXO warmup 118s
```

GPS acquisition continues in parallel. When a fix is acquired, the GPS status changes from `NOFIX` to `FIX` while the OCXO can still be warming.

Frequency measurements are intentionally not shown during warm-up:

```text
PWM:34874  Vctl:1.755V  Freq:---
```

No operator action is required.

Short label: `WARMUP`

### 3.3 WAIT_GPS

If a usable GPS fix is not yet available, the control state shows:

```text
Control: waiting for GPS fix
```

The receiver continues acquiring satellites while the OCXO warm-up branch runs independently.

The GPSDO does not need to be restarted if GPS is unavailable at power-up. It remains in a free-running condition and continues waiting for a usable reference.

Short label: `WGPS`

### 3.4 WAIT_PPS

After a valid GPS fix is available, the firmware waits for a recent valid PPS timing reference:

```text
Control: waiting for PPS
```

This state confirms that navigation data is available but PPS timing has not yet been accepted as usable.

Short label: `WPPS`

Once PPS is valid, the GPS/PPS prerequisite branch is complete.

### 3.5 CALIBRATION

A new board, or a board whose stored hardware calibration has been erased, must be calibrated before normal disciplined operation.

This is normally a **one-time procedure**. Passing calibration values are saved and restored on later starts, so CT and LC are not repeated on every boot.

The unit detects missing calibration automatically. Once both warm-up and GPS/PPS prerequisites are ready, it runs the required sequence itself:

```text
CT -> LC
```

`CT` is required by all supported discipline algorithms. `LC` is additionally required by LTIC phase algorithms 11-13.

Typical calibration times are approximately:

- **CT:** about **1 minute**
- **LC:** typically **5-10 minutes**

LC is adaptive, so its exact duration varies from run to run.

During CT, telemetry shows progress such as:

```text
Control: CT cal 34s | PWM 39322, settling
```

During LC, telemetry shows the current phase of the procedure, for example:

```text
Control: LTIC cal 110s | measuring phase rate at PWM 34727
```

```text
Control: LTIC cal 42s | waiting for detector ramp
```

```text
Control: LTIC cal 5s | transit 295s: V=1.742, samples=228
```

Calibration start, completion, results, warnings and errors are reported through `LOG1 [CAL]`.

**Do not use the front-panel `PPSUTC` BNC as a precision UTC timing output while CT or LC is running.** Both calibration procedures deliberately move the OCXO away from its normal operating point: CT steps the OCXO tuning control to measure gain, while LC applies a controlled frequency offset to sweep phase through the LTIC detector range. Because `PPSUTC` is derived from that OCXO, its timing is deliberately disturbed during calibration.

On the current hardware the BNC output is not yet gated off during calibration, so pulses can still be present even though they are not valid for external UTC timing use.

No operator command is required during normal first startup.

See [Calibration](#4-calibration) for a more detailed description of CT, LC, validation, storage and failure handling.

Short label: `CALIB`

### 3.6 WAIT_FREQ

After warm-up, GPS/PPS qualification, and any required calibration are complete, the firmware starts building the fresh 100-second frequency average:

```text
Control: waiting for frequency average (100s)
```

Frequency measurements may already have occurred during earlier startup states, but measurements that do not belong to the current operating conditions are discarded. After warm-up, calibration, or reference recovery, the averaging data is reset as required so that the fresh 100-second frequency average reflects the current operating conditions.

As measurements accumulate, valid averages appear in telemetry:

```text
PWM:34874  Vctl:1.756V  Freq:10000000 Hz
```

then:

```text
PWM:34874  Vctl:1.755V  Freq:10000000 Hz  10s:10000000.0
```

Short label: `WFREQ`

When the fresh 100-second frequency average is complete, the firmware enters `DISCIPLINE`.

### 3.7 DISCIPLINE

When all prerequisites are satisfied, the unit enables the selected discipline algorithm:

```text
Control: discipline  Acquire
```

`DISCIPLINE` means steering is allowed. It does **not** mean the oscillator is already locked.

Lock state is reported separately, and the corresponding short display label changes with it:

| Lock state | Serial status | Short display label |
|---|---|---|
| acquiring | `Control: discipline  Acquire` | `D-ACQ` |
| frequency lock | `Control: discipline  Freq lock` | `D-FLCK` |
| phase lock | `Control: discipline  Phase lock` | `D-PLCK` |

The normal progression is:

```text
DISCIPLINE / ACQ
        |
        v
       FLCK
        |
        v
       PLCK
```

The exact qualification thresholds and transitions are described in [Lock states](#6-lock-states).

## 4. Calibration

### 4.1 Overview

The current firmware uses two hardware calibration procedures:

- `CT` — OCXO control calibration
- `LC` — LTIC detector calibration


Calibration progress is shown in the regular telemetry. Discrete calibration events, results, warnings and errors are reported as `LOG1` messages in the `CAL` category.

For example:

```text
LOG1 ... lvl=INFO [CAL] No valid CT calibration found; starting CT automatically.
LOG1 ... lvl=INFO [CAL] CT calibration started.
```

while the live progress appears as:

```text
Control: CT cal 34s | PWM 39322, settling
```

### 4.2 CT calibration

CT measures the OCXO tuning response and finds the control point for approximately 10 MHz.

A normal CT run takes about **1 minute**. When CT automatically runs the wider second measurement pass, the total calibration time is longer.

During CT the firmware:

1. applies several PWM control values;
2. waits for the OCXO to settle;
3. measures the resulting frequency;
4. fits frequency versus PWM;
5. determines the OCXO plant gain `K`;
6. determines the PWM value corresponding to 10 MHz;
7. applies the new operating PWM;
8. saves the calibration.

A typical result is:

```text
LOG1 ... lvl=INFO [CAL] CT result: K 0.4455 mHz/LSB, 10 MHz PWM 34727.
LOG1 ... lvl=INFO [CAL] CT calibration complete and saved.
```

For a low-sensitivity OCXO, CT automatically runs a wider second measurement pass when the first pass does not provide sufficient tuning span.

### 4.3 LC calibration

LC calibrates the LTIC phase detector used by algorithms 11, 12 and 13.

The procedure is automatic and typically takes about **5-10 minutes**. The exact time varies because LC adaptively measures and adjusts the phase sweep before collecting the detector transit.

The firmware:

1. establishes the required PPS/picDIV relationship;
2. measures and adjusts the phase sweep rate;
3. waits for the detector output to enter the usable ramp;
4. records the detector transit;
5. refines the actual sweep rate from the frequency counter;
6. calculates detector scale, offset, range and polarity;
7. validates the result;
8. saves a passing calibration.

Live progress is shown in telemetry, for example:

```text
Control: LTIC cal 110s | measuring phase rate at PWM 34727
```

```text
Control: LTIC cal 42s | waiting for detector ramp
```

```text
Control: LTIC cal 5s | transit 295s: V=1.742, samples=228
```

Because LC is adaptive, the displayed countdown represents the remaining time in the **current LC phase**, not a prediction of the total time until LC completes. When a new LC phase starts, the countdown is rebased for that phase.

A passing calibration produces result messages similar to:

```text
LOG1 ... lvl=INFO [CAL] LTIC refined sweep rate: -7.333 ns/s over 300 PPS.
LOG1 ... lvl=INFO [CAL] LTIC detector model: Vsat 3.081 V, anchor 1.948 V.
LOG1 ... lvl=INFO [CAL] LTIC transit: 15 s to 230 s at -7.33 ns/s.
LOG1 ... lvl=INFO [CAL] LTIC result: 1082.354 ns/V, zero 1.9476 V, span 1.844 V, range 1970.8 ns.
LOG1 ... lvl=INFO [CAL] LTIC detector polarity: -1.
LOG1 ... lvl=INFO [CAL] LTIC calibration passed and was saved.
```

### 4.4 Manual calibration

The commands remain available for service and troubleshooting:

```text
CT
LC
```

Normal operation does not require manual CT or LC; missing calibration is started automatically.

Algorithms 11-13 cannot be selected without a valid LTIC calibration.

For example:

```text
LA 11
```

is rejected if LC calibration is not valid.

### 4.5 Calibration failure

If CT fails, the firmware does not proceed into normal disciplined control because the OCXO tuning response is not known reliably.

If LC fails and no valid LTIC calibration existed before the attempt, phase algorithms 11-13 cannot be used. The firmware falls back at runtime to algorithm 0, which is frequency-only.

If a manual LC recalibration fails when a valid LTIC calibration already exists, the firmware restores the previous calibration and continues using it. The failed recalibration does not overwrite the saved LC calibration or force a fallback to algorithm 0.

A runtime fallback to algorithm 0 does not silently overwrite the saved algorithm selection.

## 5. Control states in normal operation

Section 3 describes how the states appear during first startup. This section focuses on what they mean later in day-to-day operation, especially during recovery and reference loss.

### 5.1 WARMUP

`WARMUP` is entered after power-up or reboot.

If the OCXO is already hot, `WARMUP` is very brief. A cold start remains in `WARMUP` until the temperature condition or maximum warm-up time is reached.

Short label: `WARMUP`

### 5.2 WAIT_GPS

`WAIT_GPS` means the unit has not established a usable GPS reference for the current control session.

This can occur at initial startup or after a recovery path that requires the receiver to reacquire a navigation fix.

Short label: `WGPS`

### 5.3 WAIT_PPS

`WAIT_PPS` means GPS navigation data is usable but a recent PPS reference has not yet been accepted.

PPS presence uses hysteresis so a brief interruption does not immediately change the control state:

- PPS must be absent continuously for about **10 seconds** before it is declared lost;
- PPS must then be present continuously for about **10 seconds** before it is declared usable again.

Because the reference is nominally 1 PPS, this corresponds to roughly ten missing or ten good pulses, but the qualification is based on continuous elapsed time.

The firmware does not begin rebuilding the fresh 100-second frequency average until PPS is available again.

Short label: `WPPS`

### 5.4 CALIBRATION

`CALIBRATION` is normally seen only when required calibration is missing or when CT/LC has been started manually for service.

A successful calibration is saved and reused on later boots, so a normal already-calibrated unit skips this state.

Short label: `CALIB`

### 5.5 WAIT_FREQ

`WAIT_FREQ` means the references and required calibration are ready, but the firmware is intentionally building the fresh 100-second frequency average.

This state is expected after startup calibration, after recovery from a lost reference, or after an explicit reset of the frequency averaging data. After reference recovery, the fresh 100-second frequency average is deliberately rebuilt before the unit is allowed back into `DISCIPLINE`.

Short label: `WFREQ`

### 5.6 DISCIPLINE

`DISCIPLINE` means the selected discipline algorithm is allowed to steer the OCXO.

Short labels: `D-ACQ`, `D-FLCK`, `D-PLCK`

There is no separate `DISC` label. While in `DISCIPLINE`, the display shows `D-ACQ`, `D-FLCK`, or `D-PLCK` according to the current lock state.

The `D-` prefix makes these lock states visibly distinct from the top-level control-state labels.

### 5.7 HOLDOVER

`HOLDOVER` is different from the waiting states.

The waiting states mean that a usable reference has not yet been established for the current control session. `HOLDOVER` means the unit had already established normal control and then lost the reference.

While `HOLDOVER` is active, the discipline loop stops updating PWM; steering of the OCXO is therefore frozen, so missing or invalid GPS measurements cannot steer the oscillator.

When GPS/PPS returns, the unit re-qualifies the reference and rebuilds the fresh 100-second frequency average before returning to `DISCIPLINE`.

After returning to `DISCIPLINE`, the lock state is acquired again according to the thresholds in [Lock states](#6-lock-states).

A typical recovery is:

```text
HOLDOVER
   |
   v
WAIT_PPS / WAIT_FREQ
   |
   v
DISCIPLINE / ACQ
   |
   v
FLCK -> PLCK
```

Short labels: `MHOLD` for manual holdover, `AHOLD` for automatic holdover

## 6. Lock states

Inside `DISCIPLINE`, lock state is reported separately from the control state. It represents the quality of the signals provided at the GPSDO outputs: the 10 MHz frequency output and the phase alignment of the OCXO-derived `PPSUTC` output to the physical GPS PPS reference.

The three lock states are `ACQ`, `FLCK`, and `PLCK`. While the unit is in `DISCIPLINE`, their short display labels use a `D-` prefix so they are visually distinct from top-level control states:

| Lock state | Meaning | Short display label |
|---|---|---|
| Acquire | steering is active but lock is not yet qualified | `D-ACQ` |
| Frequency lock | frequency criterion is qualified | `D-FLCK` |
| Phase lock | frequency and phase criteria are qualified | `D-PLCK` |

### 6.1 Acquire

```text
Control: discipline  Acquire
```

The control loop is active, but lock criteria have not yet been satisfied long enough.

### 6.2 Frequency lock

The firmware enters frequency lock when the 100-second average remains within approximately:

```text
±0.02 Hz
```

for 30 continuous seconds.

The displayed state becomes:

```text
Control: discipline  Freq lock
```

Frequency lock is lost if the error exceeds approximately:

```text
±0.03 Hz
```

for 5 continuous seconds.

### 6.3 Phase lock

From frequency lock, the unit enters phase lock when the **absolute phase error between the physical `PPSUTC` signal and the qErr-corrected physical GPS PPS reference** remains within approximately:

```text
±100 ns
```

for 30 continuous seconds.

The displayed state becomes:

```text
Control: discipline  Phase lock
```

Phase lock falls back to frequency lock if the **absolute phase error between the physical `PPSUTC` signal and the qErr-corrected physical GPS PPS reference** exceeds approximately:

```text
±150 ns
```

or valid corrected phase becomes unavailable for 5 continuous seconds.

A sustained frequency failure has priority and returns the lock state to `ACQ`.

The qualification timers are reset when the GPSDO is outside `DISCIPLINE`.

## 7. Supported algorithms

The current fork intentionally exposes only algorithms 0, 11, 12 and 13. They all use the same calibrated OCXO hardware path, but differ in how they turn frequency and phase measurements into control corrections.

For normal LTIC-equipped operation, algorithm 11 is the default. Algorithm 0 remains the frequency-only fallback when a valid LTIC calibration is unavailable.

### 7.1 Algorithm 0 — frequency-only controller

```text
LA 0
```

Algorithm 0 disciplines the OCXO from GPS-referenced frequency measurements only.

It does not use the LTIC phase detector, so it can operate without LC calibration. It still requires valid CT calibration because the firmware must know the OCXO tuning gain and centered control point.

Algorithm 0 is useful as:

- the fallback when LTIC calibration is unavailable;
- a diagnostic mode when checking whether a problem belongs to the frequency path or phase path;
- the normal controller on hardware without an LTIC detector.

Because it has no phase input, it can maintain long-term frequency accuracy but cannot intentionally align the local PPS phase to GPS in the way algorithms 11-13 can.

### 7.2 Algorithm 11 — LTIC-Lars

```text
LA 11
```

Algorithm 11 is the default discipline algorithm in this fork.

It combines frequency-led acquisition with LTIC phase control using the proportional–integral (PI) control loop originally written by Lars Walenius. When the unit is far from the operating point, frequency information leads the acquisition so the controller does not depend on a usable phase measurement too early. Once the detector is usable, phase information becomes the fine control reference.

The algorithm maintains a filtered phase estimate rather than reacting directly to every raw LTIC sample. This helps reject short-term detector noise while still steering the OCXO toward phase alignment.

Algorithm 11 publishes an internal trend/status indication. `ACQ`, `PLL`, and `LOCK` describe its normal control progress; `ARM` is a transient indication that picDIV is being re-referenced. It also publishes a binary internal lock verdict, shown at the end of its telemetry as `acq` or `LOCK`. This Algorithm 11 status is separate from the unit-wide `ACQ`/`FLCK`/`PLCK` lock state described in Section 6.

Algorithm 11 requires:

- valid CT calibration;
- valid LC calibration;
- usable GPS/PPS;
- the LTIC detector path.

It is the recommended general-purpose choice for this hardware.

### 7.3 Algorithm 12 — multi-level accumulator

```text
LA 12
```

Algorithm 12 is based on Alan Cashin's multi-level accumulator control concept, adapted to the LTIC phase detector.

Instead of relying on one single control timescale, it accumulates phase/frequency information across multiple levels. The intent is to respond to persistent error while preventing short-lived measurement noise from causing excessive control movement.

It is useful as an alternative phase-discipline strategy for comparing long-term behavior and stability against algorithm 11.

Algorithm 12 requires valid CT and LC calibration and the same LTIC measurement path used by the other phase algorithms.

### 7.4 Algorithm 13 — Kalman

```text
LA 13
```

Algorithm 13 uses a Kalman estimator to separate the underlying oscillator state from measurement noise.

A Kalman filter is a well-known mathematical state-estimation method, originally developed by Rudolf E. Kalman. The GPSDO implementation is specific to this project: it applies that general method to the oscillator's phase, frequency trend and related state.

The estimator tracks quantities such as phase and frequency trend, then uses that estimated state for control rather than treating each LTIC sample independently. This gives the controller a model of where the oscillator is heading as well as where it is now.

In practical terms, algorithm 13 combines model-based estimation with measurement-noise rejection and a controlled response to real frequency or phase disturbances.

It requires valid CT and LC calibration and the LTIC phase path.

### 7.5 Selecting an algorithm

Use:

```text
LA 0
LA 11
LA 12
LA 13
```

Algorithms 11-13 require valid LTIC calibration. If LC calibration is missing or invalid, those selections are rejected and algorithm 0 is the available frequency-only operating path.

Algorithm choice changes the control strategy, not the operator-facing control-state definitions. `WARMUP`, `WAIT_GPS`, `WAIT_PPS`, `WAIT_FREQ`, `DISCIPLINE`, `HOLDOVER`, and the `ACQ`/`FLCK`/`PLCK` lock states keep the same meaning.

## 8. Telemetry

The normal human-readable telemetry is deliberately compact and operator-oriented.

A typical report is:

```text
Up: 000d 00:07:46  UTC: 16/11/2026 11:50:37  GPS:FIX  Sat:11  HDOP:0.85
Control: discipline  Acquire  Algo:11 (LTIC-Lars) ...
PWM:34727  Vctl:1.749V  Freq:10000000 Hz  10s:10000000.0 100s:9999999.93
Encl:27.6C  967.1hPa  30.1%rH  OCXO:53.7C  4.95V  99mA  Vphase:...
```

### 8.1 Line 1 — time and GPS

Shows:

- uptime
- UTC date and time
- GPS fix status
- satellite count
- HDOP or timing-mode status

`Sat:` is the number of satellites the GPS receiver reports as being used in the current navigation solution. It is not a count of every satellite merely visible above the horizon.

`HDOP` means **Horizontal Dilution of Precision**. It describes the satellite geometry of the receiver's position solution; lower values correspond to more favorable geometry.

On timing receivers that have entered **time-only mode**, the position is intentionally fixed and normal navigation HDOP is no longer meaningful. In that case the human-readable report shows:

```text
HDOP:TIME
```

instead of displaying the receiver's deliberately large HDOP value. `TIME` therefore means the receiver is operating in its fixed-position timing mode, not that HDOP itself has been renamed.

Normal telemetry does not include latitude, longitude or altitude.

### 8.2 Line 2 — control state

This is the main operator status line.

Examples:

```text
Control: OCXO warmup ...
Control: CT cal ...
Control: LTIC cal ...
Control: waiting for GPS fix
Control: waiting for PPS
Control: waiting for frequency average (...)
Control: discipline  Acquire
Control: discipline  Freq lock
Control: discipline  Phase lock
Control: holdover
```

During calibration, the current activity is appended:

```text
Control: CT cal 34s | PWM 39322, settling
```

```text
Control: LTIC cal 110s | measuring phase rate at PWM 34727
```

### 8.3 Line 3 — oscillator control and frequency

Shows the values relevant to the current state:

- PWM
- measured control voltage
- instantaneous frequency
- frequency averages when enough samples are available

During warm-up, frequency is intentionally hidden because it is not yet qualified:

```text
Freq:---
```

### 8.4 Line 4 — environment and phase

Shows available values such as:

- enclosure temperature
- atmospheric pressure
- humidity
- OCXO temperature
- **OCXO supply voltage**
- **OCXO current** — current drawn by the OCXO only
- LTIC detector/phase information when relevant

Typical phase-related fields are:

- `Vphase` — LTIC detector output voltage
- `qErr` — GPS receiver timing error for the physical PPS edge
- `dph` — corrected instantaneous phase offset for this second

Section 10 explains how these values are related.

### 8.5 Telemetry and LOG1

The two outputs serve different purposes.

Telemetry answers:

> What is the GPSDO doing right now?

`LOG1` answers:

> What event happened, and was it normal, a warning, or an error?

Typical categories include:

```text
[BOOT]
[POST]
[CONFIG]
[GPS]
[OCXO]
[CAL]
[ALGO]
```

Routine calibration progress belongs in telemetry. Calibration start, completion, results, warnings and errors belong in `LOG1 [CAL]`.

## 9. Operator indicators

The GPSDO provides two enclosure-visible operator indicators:

- the 128x64 OLED display;
- the red `ALARM` LED.

Together they provide the main at-a-glance indication of the GPSDO's current operating condition.

### 9.1 OLED display

The OLED alternates between two pages. Both pages show the measured frequency. The bottom row shows the **absolute corrected phase offset** together with the current control or lock-state label.

The bottom line uses these short status labels:

| Label | Meaning |
|---|---|
| `WARMUP` | OCXO warm-up |
| `CALIB` | hardware calibration |
| `WGPS` | waiting for a usable GPS reference |
| `WPPS` | waiting for usable PPS |
| `WFREQ` | building the fresh 100-second frequency average |
| `D-ACQ` | `DISCIPLINE`, acquiring |
| `D-FLCK` | `DISCIPLINE`, frequency lock |
| `D-PLCK` | `DISCIPLINE`, phase lock |
| `MHOLD` | manual holdover |
| `AHOLD` | auto holdover after reference loss |

These labels correspond directly to the control and lock states described earlier in this manual. Holdover is shown explicitly as `MHOLD` for manual holdover or `AHOLD` for auto holdover following reference loss.

The bottom row is fixed at 16 characters. Characters 1-9 contain the absolute corrected phase offset, character 10 is a separator, and the state begins at character 11:

```text
1234567890123456
P:12.3ns  D-PLCK
P:123.4ns D-FLCK
P:1234ns  D-ACQ
P:---ns   WGPS
```

The OLED deliberately shows the **absolute** phase offset because this compact line is intended as an at-a-glance stability indication. The signed phase remains available in detailed telemetry and in the PC tuner. If the LTIC phase reading is unavailable or invalid, the OLED shows `P:---ns`.

#### GPS page

The GPS-focused page shows:

- local time and day;
- measured frequency;
- GPS position or acquisition information;
- altitude and satellite information;
- uptime;
- UTC time and enclosure temperature;
- absolute corrected phase offset and current control or lock state.

#### Sensor page

The sensor-focused page shows:

- local time and day;
- measured frequency;
- enclosure temperature and pressure;
- enclosure humidity;
- OCXO temperature, supply voltage and current;
- satellite count and HDOP;
- UTC time and day;
- absolute corrected phase offset and current control or lock state.

When the receiver is operating in timing mode, the GPS-quality line shows:

```text
HDOP:TIME
```

instead of a numeric HDOP value.

### 9.2 RED ALARM LED

The red `ALARM` LED follows alarm-style signalling: **off indicates that no alarm condition is currently being signalled**, while illumination or blinking indicates startup, missing reference, calibration or holdover.

For control-state purposes, normal GPS-disciplined operation is `DISCIPLINE`. The ALARM LED is intentionally a coarser indicator than the OLED control state: once a usable GPS fix is present and holdover is inactive, the LED is off even while the firmware is still qualifying PPS or building the fresh 100-second frequency average.

| ALARM LED | Meaning |
|---|---|
| **Steady on** | startup is still in progress, calibration is active, or no usable GPS fix has been established |
| **Off** | a usable GPS fix is present and the unit is not in holdover |
| **Slow blink** | manual holdover |
| **Fast blink** | automatic holdover following loss of the established GPS/PPS reference |

The slow-blink period is approximately 1 second and the fast-blink period approximately 200 ms.

`ALARM` on does not strictly mean a fault. It means the unit has not yet reached, or is no longer in, its normal GPS-disciplined operating condition.

In summary:

```text
OFF        usable GPS fix, no holdover
ON         startup / waiting for GPS / calibration
slow blink manual holdover
fast blink automatic holdover / reference lost
```

For the exact control state, lock state and recovery progress, use the OLED display or serial telemetry.

## 10. Phase measurements

The normal telemetry exposes several values from the phase-control path. For day-to-day operation, they can be read as follows:

| Value | Operator meaning |
|---|---|
| `Vphase` | analog output of the LTIC phase detector |
| `qErr` | receiver-reported timing error of the physical GPS PPS edge |
| `dph` | corrected instantaneous phase measurement for the current second |
| `phase` | the selected algorithm's filtered or estimated phase used for control |
| `PWM` | digital OCXO steering command |
| `Vctl` | filtered analog control voltage applied to the OCXO EFC input |

`dph` can move noticeably from one second to the next because it is an instantaneous measurement. `phase` is the discipline algorithm's filtered or estimated view and normally changes more smoothly. The exact relationship depends on the selected algorithm.

picDIV divides the OCXO's 10 MHz output to produce one `PPSUTC` signal. The firmware asserts the picDIV ARM input for slightly more than one second so that a physical GPS PPS rising edge arrives while picDIV is armed. That GPS PPS edge establishes the UTC alignment of the `PPSUTC` rising edge.

The LTIC uses that same `PPSUTC` signal directly as the local PPS reference, while a buffered copy is available on the front-panel BNC. The BNC output is therefore the same signal, not a separately generated PPS.

If the GPS PPS reference is later lost, `PPSUTC` does **not** stop. It continues from the local OCXO using the last established synchronization. When GPS PPS returns and passes the normal recovery qualification, the firmware arms picDIV again and `PPSUTC` is re-synchronized to the restored GPS/UTC reference.

During CT or LC calibration, however, the OCXO is deliberately steered away from normal operation. `PPSUTC` therefore also moves in frequency and/or phase during calibration. The present hardware still exposes that signal on the BNC, so it must not be used as an external UTC timing reference while calibration is active.

The complete closed-loop signal path — **OCXO → picDIV → LTIC → LC conversion → qErr correction → discipline algorithm → PWM → RC filter → Vctl → OCXO** — is documented in [REFERENCE.md — Hardware signal path](REFERENCE.md#2-hardware-signal-path).

For implementation details of the detector measurement and Vphase acquisition methods, see [REFERENCE.md — LTIC phase measurement](REFERENCE.md#6-ltic-phase-measurement). For the picDIV output and synchronization path, see [REFERENCE.md — picDIV and the PPSUTC output](REFERENCE.md#8-picdiv-and-the-ppsutc-output). For receiver sawtooth correction and the exact `dph` relationship, see [REFERENCE.md — UBX-TIM-TP sawtooth correction](REFERENCE.md#9-ubx-tim-tp-sawtooth-correction).

## 11. Reference loss and holdover

Before entering `DISCIPLINE`, the unit will be in one of these startup or waiting states:

```text
WARMUP
WAIT_GPS
WAIT_PPS
WAIT_FREQ
```

After the unit has established normal control, loss of the GPS reference produces:

```text
HOLDOVER
```

During holdover the firmware keeps the last valid control output rather than steering from invalid data.

When GPS/PPS returns, the reference is not accepted immediately. The firmware first requires about **10 seconds of continuously returning PPS** to confirm that the reference is stable enough. It then remains in `WAIT_FREQ` until the fresh 100-second frequency average is complete before disciplined steering resumes.

Frequency samples collected during the PPS recovery qualification already contribute to the fresh 100-second frequency average, so `WAIT_FREQ` begins with less than the full 100 seconds remaining.

A typical recovery is:

```text
HOLDOVER
   |
   v
WAIT_PPS / WAIT_FREQ
   |
   v
DISCIPLINE
   |
   v
ACQ -> FLCK -> PLCK
```

## 12. GPS receiver behavior

At startup the firmware detects and configures the connected receiver.

Typical GPS log messages report:

- detected serial speed
- UBX receiver identity
- receiver firmware/hardware information
- supported GNSS constellations
- NMEA sentence configuration
- stationary navigation configuration
- timing/survey-in capability
- TIM-TP availability
- initialization completion

Not every UBX-compatible receiver supports every command.

A receiver can provide usable navigation, PPS and TIM-TP even when survey-in or another optional configuration command is unsupported.

Unsupported optional features are reported, but the firmware continues using the capabilities that are available.

## 13. Persistence

Saved data is divided by purpose.

The firmware stores, as appropriate:

- common settings
- live operating state
- hardware calibration
- algorithm-specific configuration

Hardware calibration is independent of ordinary settings.

Therefore:

- missing settings do not necessarily mean calibration is missing;
- missing calibration does not necessarily mean settings are missing.

Passing CT and LC results are saved automatically.

## 14. Factory reset

The factory-reset command is:

```text
CR YES
```

A factory reset removes saved settings and calibration so the next startup behaves like a fresh board.

After factory reset, expect:

1. built-in defaults;
2. no valid CT calibration;
3. no valid LC calibration;
4. automatic CT;
5. automatic LC on LTIC builds;
6. fresh 100-second frequency average;
7. normal discipline.

The operator-facing term is **Factory reset**.


## 15. Useful commands

The exact command set compiled into the running firmware is always available with:

```text
H
```

### 15.1 General

```text
H / ?       Help
V           Version, authors and build information
SW          Stack/runtime diagnostics
```

### 15.2 Reporting

```text
RH          Human-readable reporting
RD          Tab-delimited reporting
RP          Pause periodic reports
RR          Resume periodic reports
```

Calibration does not silently alter the operator's report pause/resume setting.

### 15.3 Calibration

```text
CT          Run CT manually
LC          Run LC manually
```

These are service commands; missing calibration is handled automatically.

### 15.4 Algorithm selection

```text
LA 0
LA 11
LA 12
LA 13
```

Algorithms 11-13 are rejected if LTIC calibration is not valid.

### 15.5 Manual control

```text
F           Flush frequency averaging data
SP <n>      Set PWM directly
up1 / up10  Increase PWM
dp1 / dp10  Decrease PWM
```

These commands are for testing and service, not normal disciplined operation.

### 15.6 Holdover

```text
MH          Enter manual holdover
MD          Return to disciplined operation
```

## 16. Normal daily operation

Required calibration is started automatically, and successful CT and LC results are saved automatically. Normal startup requires no operator intervention.

A typical warm start is:

```text
WARMUP
  -> WAIT_FREQ
  -> DISCIPLINE / ACQ
  -> FLCK
  -> PLCK
```

If GPS is still being acquired when warm-up finishes, the firmware inserts the required GPS/PPS waiting states automatically.

If the OCXO is already above the warm threshold, warm-up completes almost immediately.

Saved CT and LC calibration are reused and are not repeated on every boot.

## 17. Troubleshooting

### 17.1 Waiting for GPS fix

```text
Control: waiting for GPS fix
```

Check:

- GPS antenna
- antenna sky view
- receiver power
- receiver serial wiring
- startup `LOG1 [GPS]` messages

### 17.2 Waiting for PPS

```text
Control: waiting for PPS
```

The receiver has usable GPS data but no recent valid PPS has been accepted.

Check:

- PPS wiring
- receiver timepulse configuration
- GPS timing diagnostics

### 17.3 Waiting for frequency average

```text
Control: waiting for frequency average (100s)
```

This is normal after:

- warm-up
- calibration
- a frequency-history flush
- reference recovery

The firmware intentionally requires a fresh 100-second frequency average.

If the countdown does not progress, check the PPS/frequency measurement path.

### 17.4 CT fails

CT needs:

- stable GPS/PPS
- a working PWM/DAC control path
- a measurable Vctl response
- an OCXO EFC input with a plausible tuning range

Read the `LOG1 [CAL]` error message before changing anything.

Do not use phase algorithms until CT is valid.

### 17.5 LC fails

Check:

- valid CT calibration
- picDIV operation
- PPS timing
- LTIC detector wiring
- Vphase range
- detector RC behavior
- sawtooth/TIM-TP behavior

Algorithms 11-13 require valid LC calibration.

If no valid LC exists, algorithm 0 is the safe frequency-only fallback.

### 17.6 Phase lock is lost

A transition:

```text
PLCK -> FLCK
```

means frequency remains qualified but the phase criterion was not satisfied.

This can happen temporarily and does not necessarily indicate a hardware fault.

A transition back to:

```text
ACQ
```

means the frequency criterion was also lost.

### 17.7 Holdover

```text
Control: holdover
```

means a previously valid reference was lost.

Check the GPS antenna, receiver, PPS path and related log messages.

The unit requalifies automatically when the reference returns.


## 18. Expected automatic behavior

For normal operation, normal automatic operation is:

```text
power on
-> hardware and GPS checks
-> OCXO warm-up
-> acquire GPS/PPS if needed
-> CT automatically if missing
-> LC automatically if missing
-> build fresh 100-second frequency average
-> enter DISCIPLINE
-> acquire frequency lock
-> acquire phase lock
```

Manual commands are primarily for diagnostics, development and hardware service.

A correctly assembled and calibrated GPSDO operates without routine operator intervention.

## 19. PC tuner

The PC tuner is an optional desktop interface for monitoring and servicing the GPSDO. Normal automatic operation does not require it.

### 19.1 Starting the tuner

On Linux, a Python virtual environment is recommended:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install --upgrade pip
python -m pip install pyserial pyqtgraph PySide6
python3 tools/gpsdo_tuner.py
```

After the packages have been installed once, later sessions normally require only activation of the virtual environment and starting `tools/gpsdo_tuner.py`.

### 19.2 Connection modes

The connection selector provides two choices.

**Serial** connects to a local serial device. Select the device and baud rate, then press **Connect**.

**ser2net** connects through a raw TCP serial bridge. Enter the gateway host/IP address and TCP listening port, then press **Connect**.

The tuner initially shows TCP port `8888`, but the correct value is whatever port the gateway has been configured to listen on.

In `ser2net` mode, the gateway owns the physical UART configuration. Set the gateway's serial baud rate and framing to match the GPSDO port; the tuner supplies only the TCP host and port.

The TCP mode is generic and works with transparent raw TCP-to-serial gateways. It is not tied to a specific gateway vendor.

### 19.3 What the tuner shows

The tuner provides:

- live plots and telemetry;
- raw serial monitoring and manual command entry;
- logging;
- CT/LC calibration controls and the CT-derived OCXO plant gain `K`;
- Algorithm 11 controls;
- Algorithm 12 controls;
- Algorithm 13 Kalman controls and state listing.

The top status area deliberately separates:

- **Discipline** — the unit-wide state, shown as `Acquiring`, `Frequency locked` or `Phase locked`;
- **Algorithm internal state** — the private working state reported by the active algorithm.

These are different indicators and should not be interpreted as interchangeable lock states.

When Algorithm 13 is active, the phase plot can show both the measured phase and the Kalman-estimated phase. The measured trace remains visible on top of the thicker estimate trace.

The raw monitor and saved logs show the actual firmware output. If a tuner field is missing or looks wrong, check the raw output before assuming the firmware stopped reporting the value.

The tuner and firmware should be kept reasonably close in version because the tuner depends on the firmware's current telemetry fields and command set.

