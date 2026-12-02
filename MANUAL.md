# GPSDO FreeRTOS — User Manual

## Table of contents

- [1. Project overview](#1-project-overview)
- [Terminology](#terminology)
- [2. Building and flashing](#2-building-and-flashing)
- [3. First startup](#3-first-startup)
- [4. Calibration](#4-calibration)
- [5. Control states in normal operation](#5-control-states-in-normal-operation)
- [6. Lock states](#6-lock-states)
- [7. Supported algorithms](#7-supported-algorithms)
- [8. Telemetry](#8-telemetry)
- [9. Operator indicators](#9-operator-indicators)
- [10. Phase measurements](#10-phase-measurements)
- [11. Reference loss and holdover](#11-reference-loss-and-holdover)
- [12. GPS receiver behavior](#12-gps-receiver-behavior)
- [13. Persistence](#13-persistence)
- [14. Factory reset](#14-factory-reset)
- [15. Useful commands](#15-useful-commands)
- [16. Normal daily operation](#16-normal-daily-operation)
- [17. Troubleshooting](#17-troubleshooting)
- [18. Expected automatic behavior](#18-expected-automatic-behavior)
- [19. PC tuner](#19-pc-tuner)

## 1. Project overview

A GPS-disciplined oscillator (GPSDO) is a precision 10 MHz frequency source in which an oven-controlled crystal oscillator (OCXO) provides the short-term frequency stability while GPS provides the long-term frequency and time reference.

This firmware runs on an STM32F411 BlackPill and disciplines the OCXO using frequency measurements referenced to GPSPPS together with phase measurements from the LTIC detector.

The GPS receiver generates `GPSPPS`. picDIV divides the OCXO's 10 MHz output to produce `PICPPS`, which is initially synchronized to GPSPPS and then runs from the OCXO without following each GPSPPS edge. The LTIC compares GPSPPS and PICPPS. The output gate passes PICPPS to the front-panel BNC as `UTCPPS`. This name describes its intended use, not verified absolute UTC alignment; see [Phase measurements](#10-phase-measurements). PICPPS continues even if the GPS reference is lost.

Once calibrated, the GPSDO is designed to operate largely automatically. Startup progress, control state, lock state and faults are reported through the serial interface and OLED display.


## Terminology

| Term | Meaning |
|---|---|
| `CT` | OCXO control calibration; centres PWM and measures plant gain `K` |
| `LC` | LTIC detector calibration; retains an existing calibrated anchor |
| `LC R` | LTIC detector calibration; explicitly determines a new anchor |
| `LTIC` | phase/time-interval detector path |
| `PWM` | digital control value used to tune the OCXO |
| `Vctl` | measured OCXO control voltage |
| `Vphase` | LTIC detector voltage |
| `GPSPPS` | Physical 1 PPS from the GPS receiver |
| `PICPPS` | OCXO-derived 1 PPS from picDIV, before the output gate; used by LTIC |
| `UTCPPS` | PICPPS after the output gate, at the front-panel BNC; intended UTC timing output |
| `UTCPPS_EN` | Active-high output gate enable on PC13; independent of TIM3 |
| `qErr` | GPSPPS quantization/sawtooth correction |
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

ST-Link is the configured default. The STM32F411 also provides a built-in USB DFU bootloader as an alternative programming method; USB DFU has not yet been tested on this fork.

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

`CT` is required by all supported discipline algorithms. `LC` is additionally required by LTIC phase algorithms 11-13. If automatic PPS compensation is enabled (default), a compatible receiver and enabled digital capture also cause LC to run when the saved UTCPPS delay is missing, including after an upgrade from an older calibration record.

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

**Do not use the front-panel `UTCPPS` BNC as a precision UTC timing output while CT or LC is running.** Both calibration procedures deliberately move the OCXO away from its normal operating point: CT steps the OCXO tuning control to measure gain, while LC applies a controlled frequency offset to sweep phase through the LTIC detector range. Because PICPPS and UTCPPS are derived from that OCXO, their timing is deliberately disturbed during calibration.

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

For Algorithms 11-13, the normal lock-state progression is:

```text
DISCIPLINE / ACQ
        |
        v
       FLCK
        |
        v
       PLCK
```

Algorithm 0 is frequency-only and stops at `FLCK`. The exact qualification thresholds and transitions are described in [Lock states](#6-lock-states).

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
5. checks how quickly the phase changed using the frequency-counter readings;
6. uses fresh detector readings, corrects known GPS timing errors when this helps, and checks whether additional readings can safely be used;
7. calculates detector sensitivity, reference voltage, range and polarity, and checks that enough suitable readings cover the operating point;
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

A passing calibration produces result messages similar to this hardware test:

```text
LOG1 ... lvl=INFO [CAL] LTIC sweep rate: -6.6159 ns/s over 300 PPS (counter regression).
LOG1 ... lvl=INFO [CAL] LTIC transit collected 211 fit samples; skipped 51 held, 3 invalid and 0 repeated readings.
LOG1 ... lvl=INFO [CAL] LTIC sawtooth correction applied to 211 samples (RMS 7.31 to 4.34 mV).
LOG1 ... lvl=INFO [CAL] LTIC expanded fit: 211 accepted and 54 recovered bend-rejected samples.
LOG1 ... lvl=INFO [CAL] LTIC voltage fit RMS: 4.10 mV; 57 local slope samples.
LOG1 ... lvl=INFO [CAL] LTIC detector model: Vsat 3.071 V, anchor 1.9343 V (retained).
LOG1 ... lvl=INFO [CAL] LTIC transit: 15 s to 238 s at -6.62 ns/s.
LOG1 ... lvl=INFO [CAL] LTIC result: 1037.303 ns/V, reference 1.9343 V, span 1.682 V, range 1844.2 ns (local anchor slope).
LOG1 ... lvl=INFO [CAL] LTIC detector polarity: -1.
LOG1 ... lvl=INFO [CAL] LTIC calibration passed and was saved.
```

The `reference` value is the LTIC Reference Voltage (`LRV`), the calibrated voltage around which phase deviations are measured. It defines zero raw phase error, not coincident PPS edges. The LTIC also measures deviations on either side of this reference. The first successful calibration determines the anchor automatically. Ordinary LC keeps it fixed while recalculating the sensitivity and range. This avoids moving the phase-lock target simply because another calibration was run.

A successful LC result need not have identical sensitivity or range to a previous run. Small differences are normal because the measurements contain noise and the conditions during each calibration vary. The `RMS` value in the calibration log tells you how closely the measured voltages follow the calculated calibration curve, in millivolts (mV). A smaller value means less scatter, but it does not by itself establish the absolute timing accuracy of UTCPPS.

After reboot, the `[CONFIG] LTIC calibration` message shows the restored sensitivity, reference voltage, range and polarity. The reference voltage is printed to three decimal places at boot (for example `1.934 V` for `1.9343 V` in LC).

### 4.4 Manual calibration

The commands remain available for service and troubleshooting:

```text
CT
LC
LC R
LL
PPL
LRV [V]
```

`LL` lists LTIC calibration and its RC timing model. `PPL` lists digital PPS timing calibration at LRV. `LRV` reads the reference voltage; `LRV <volts>` changes it in RAM and invalidates both timing models if the value changes. Prefer LC over manual edits. The former `LZO` command is accepted as a compatibility alias.

Use `LC` for routine service recalibration; it retains the existing anchor. Use `LC R` when deliberately establishing a new operating point, for example after detector hardware changes. Both require valid calibration measurements before saving. An unsuccessful attempt to choose a new anchor also leaves the previous valid calibration untouched.

When digital PPS capture is available, `LC` and `LC R` use one sweep for both LTIC and digital TIC calibration. The two measurement paths, calibration models and readout commands remain separate. Passing PICPPS and UTCPPS delays at LRV are saved automatically and restored on reboot. Each digital result is checked independently; a failed or missing result does not invalidate a passing analog calibration.

A successful LC replaces the digital results, marking a failed or missing fit unavailable instead of keeping an older delay. A failed analog LC keeps the previous valid calibration, including its associated digital delays. Manual changes to LNV, LRV, LRN or LPOL invalidate digital calibration in RAM until LC is run again. LNV/LRV changes are RAM-only until a later hardware-calibration save; LRN/LPOL request a save. Manual writes to `LNV`, `LRV` (including `LZO`), `LRN` and `LPOL` are rejected while CT or LC is pending or running, including result saving and failure recovery. Read-only queries remain available.

If upgrading from firmware without a saved UTCPPS delay measurement, LC starts automatically when the measurement is needed for automatic compensation. If the digital fit fails, a valid analog calibration still permits normal discipline without automatic compensation. The firmware does not repeat failed automatic LC attempts indefinitely.

Allow the OCXO to warm up and ensure the GPS/PPS reference is stable before manually starting calibration. Calibration interrupts normal discipline and disturbs PICPPS and UTCPPS timing.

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

An unverified sweep rate or insufficient usable samples around the anchor causes LC to fail rather than save a preliminary sweep-rate estimate or a whole-ramp fallback slope.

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

After a previously working reference is lost, PPS presence uses hysteresis so a brief interruption does not immediately change the control state:

- PPS must be absent continuously for about **10 seconds** before it is declared lost;
- PPS must then be present continuously for about **10 seconds** before it is declared usable again.

Because the reference is nominally 1 PPS, this corresponds to roughly ten missing or ten good pulses, but the qualification is based on continuous elapsed time.

During reference recovery, accepted frequency samples collected while the returning PPS is being qualified already contribute to the fresh 100-second frequency average. The first valid PPS during initial startup does not require the 10-second recovery qualification.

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

For phase-capable Algorithms 11-13, the existing `PICPPS` alignment is preserved across the outage. GPS recovery does not immediately re-arm picDIV; the phase loop resumes from the preserved phase relationship and steers it back toward the restored reference.

Algorithm 0 is frequency-only and cannot repair phase itself. After recovery it performs one delayed picDIV re-arm only after a fresh 100-second frequency average is valid and the absolute frequency error has remained within **0.02 Hz for 30 continuous seconds**.

After returning to `DISCIPLINE`, the lock state is acquired again according to the thresholds in [Lock states](#6-lock-states). Algorithms 11-13 can progress through `ACQ -> FLCK -> PLCK`; Algorithm 0 stops at `FLCK`.

A typical recovery for Algorithms 11-13 is:

```text
HOLDOVER
   |
   v
WAIT_FREQ
   |
   v
DISCIPLINE / ACQ
   |
   v
FLCK -> PLCK
```

Short labels: `MHOLD` for manual holdover, `AHOLD` for automatic holdover

## 6. Lock states

Inside `DISCIPLINE`, lock state is reported separately from the control state. It qualifies the measured frequency and, for phase algorithms, the measured phase relative to the calibrated LTIC target. It is not an independent test of absolute output timing. The lock state is evaluated once per display-task cycle even when reports are paused; the OLED and serial reports use the same result.

The lock-state names are `ACQ`, `FLCK`, and `PLCK`. While the unit is in `DISCIPLINE`, their short display labels use a `D-` prefix so they are visually distinct from top-level control states:

| Lock state | Meaning | Short display label |
|---|---|---|
| Acquire | steering is active but lock is not yet qualified | `D-ACQ` |
| Frequency lock | frequency criterion is qualified | `D-FLCK` |
| Phase lock | frequency and phase criteria are qualified | `D-PLCK` |

The capabilities and highest possible lock state depend on the selected algorithm:

| Algorithm | Frequency discipline | Initial PPS alignment by arming | Continuous phase discipline | Highest lock state |
|---|:---:|:---:|:---:|:---:|
| 0 — frequency-only | Yes | Yes | No | `FLCK` |
| 11 — LTIC-Lars | Yes | Yes | Yes | `PLCK` |
| 12 — multi-level accumulator | Yes | Yes | Yes | `PLCK` |
| 13 — Kalman | Yes | Yes | Yes | `PLCK` |

Initial PPS alignment is provided by picDIV, not by the discipline algorithm (see [Phase measurements](#10-phase-measurements)). Algorithm 0 does not use phase for steering, so `D-PLCK` is never shown while Algorithm 0 is selected.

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

For Algorithms 11-13, the unit enters phase lock from frequency lock when the **absolute measured LTIC phase error (`dph`)** remains within approximately:

```text
±100 ns
```

for 30 continuous seconds.

The displayed state becomes:

```text
Control: discipline  Phase lock
```

Phase lock falls back to frequency lock if the **absolute measured LTIC phase error (`dph`)** exceeds approximately:

```text
±150 ns
```

or valid corrected phase becomes unavailable for 5 continuous seconds.

A sustained frequency failure has priority and returns the lock state to `ACQ`. Phase lock means PICPPS is being held close to the calibrated LTIC target. The ±100 ns entry threshold is relative to that target, not to absolute UTC. See [What UTCPPS means in practice](#what-utcpps-means-in-practice) for an example.

The qualification timers are reset when the GPSDO is outside `DISCIPLINE`.

## 7. Supported algorithms

The current fork intentionally exposes only algorithms 0, 11, 12 and 13. They all use the same calibrated OCXO hardware path, but differ in how they turn frequency and phase measurements into control corrections.

For normal LTIC-equipped operation, algorithm 11 is the default. Algorithm 0 remains the frequency-only fallback when a valid LTIC calibration is unavailable.

### 7.1 Algorithm 0 — frequency-only controller

```text
LA 0
```

Algorithm 0 disciplines the OCXO from GPS-referenced frequency measurements only.

It does not use LTIC phase for control, so it can operate without LC calibration. It still requires valid CT calibration because the firmware must know the OCXO tuning gain and centered control point.

Algorithm 0 is useful as:

- the fallback when LTIC calibration is unavailable;
- a diagnostic mode when checking whether a problem belongs to the frequency path or phase path;
- the normal controller on hardware without an LTIC detector.

Algorithm 0 maintains frequency accuracy. Initial `PICPPS` alignment is established by picDIV arming, but subsequent phase drift is not actively corrected. Algorithms 11-13 maintain both frequency accuracy and phase alignment to the calibrated target.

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

After a successful survey-in, a timing-capable receiver can operate in **fixed-position timing mode**. The receiver then uses the surveyed fixed position for timing instead of continuously solving a moving navigation position, so normal navigation HDOP is no longer a useful operator indicator. In that case the human-readable report shows:

```text
HDOP:TIME
```

instead of displaying the receiver's deliberately large HDOP value. `TIME` therefore means the receiver is operating in fixed-position timing mode; it is a mode indication, not a renamed HDOP value.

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

The OLED alternates between a GPS page and a sensor page. Both pages keep the most useful operating information in fixed places:

- the top row shows local time;
- the second row shows the best available frequency, or warm-up/calibration/survey progress when one of those activities is active;
- the bottom row shows the **signed stable algorithm phase** (`Ph`) together with the current short control/lock-state label.

Typical bottom rows are:

```text
Ph:-1.2ns D-PLCK
Ph:+123ns D-FLCK
Ph:+1.2us D-ACQ
Ph:---ns  WGPS
```

`Ph` is the stable phase estimate used by the active phase algorithm, not the instantaneous one-second `dph` sample. Algorithm 11 shows its filtered PI-loop phase, Algorithm 12 shows the mean of its current accumulator phase history, and Algorithm 13 shows its Kalman phase estimate. Algorithm 0 has no phase value and therefore shows `Ph:---ns`.

The sign describes timing offset, not oscillator speed:

- positive `Ph` means `PICPPS` is later than the calibrated phase target;
- negative `Ph` means `PICPPS` is earlier than the calibrated phase target;
- zero means PICPPS is aligned with the calibrated phase target.

A negative phase value by itself does not mean that the OCXO is slow. Frequency error is indicated by how phase changes over time.

Small values are shown in nanoseconds. At about 1000 ns the display switches to `us` so the state field can remain fixed in position.

`Ph:---ns` means no stable phase estimate is currently available.

The GPS page is useful for checking position, satellite count, uptime and UTC date. The sensor page is useful for checking enclosure conditions, OCXO temperature/supply/current, satellite count and HDOP.

When the receiver is in **fixed-position timing mode**, the sensor page shows:

```text
HDOP:TIME
```

instead of a numeric HDOP value.

The bottom-row state label tells the operator what the unit is doing:

| Label | Meaning |
|---|---|
| `WARMUP` | OCXO is warming up |
| `CALIB` | hardware calibration is running |
| `WGPS` | waiting for a usable GPS fix |
| `WPPS` | waiting for a usable PPS reference |
| `WFREQ` | building the fresh 100-second frequency average |
| `D-ACQ` | discipline is active and lock is being acquired |
| `D-FLCK` | frequency lock is qualified |
| `D-PLCK` | phase lock is qualified |
| `MHOLD` | manual holdover |
| `AHOLD` | automatic holdover after reference loss |

The `D-` labels are used only while the unit is in `DISCIPLINE`. They describe the unit-wide lock state, not the active algorithm's private internal state.

The detailed qualification rules and transitions are described in the control- and lock-state sections of this manual.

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
| `qErr` | receiver-reported timing error of the GPSPPS edge |
| `dph` | measured phase offset from the calibrated LTIC reference, with qErr correction when available and enabled |
| `phase` | the selected algorithm's filtered or estimated phase used for control |
| `PWM` | digital OCXO steering command |
| `Vctl` | filtered analog control voltage applied to the OCXO EFC input |

`dph` can move noticeably from one second to the next because it is an instantaneous measurement. `phase` is the discipline algorithm's filtered or estimated view and normally changes more smoothly. The exact relationship depends on the selected algorithm.

picDIV divides the OCXO's 10 MHz output to produce PICPPS. Arming temporarily stops this output. The firmware holds the ARM input active for slightly more than one second, then releases it so picDIV can synchronize to the next GPSPPS rising edge.

After successful arming, the two PPS edges should be closely aligned. This initial alignment is available with all four algorithms, including Algorithm 0. Only Algorithms 11-13 actively correct subsequent phase drift.

With valid LC calibration, `dph` is also available in Algorithm 0 as a diagnostic measurement; it is not used for steering. The calibrated LTIC anchor represents a nonzero detector charging interval, so a fresh `dph` reading after arming need not be near zero.

#### What UTCPPS means in practice

A GPSDO can produce a very stable 10 MHz frequency and a stable one-pulse-per-second output without the UTCPPS rising edge occurring exactly at the UTC second. In the current firmware, Algorithms 11-13 steer the OCXO to keep PICPPS close to the calibrated LTIC operating point, not to make GPSPPS and PICPPS coincide.

For example, on the tested board, the UTCPPS rising edge at the BNC was observed about **1.2 µs (1200 ns) later** than GPSPPS while Algorithm 11 was phase-locked and `dph` was close to zero. Neglecting the small delay between PICPPS and UTCPPS, a simplified view is:

```text
GPSPPS:            rising edge at       0 ns  (reference)
PICPPS:            rising edge at   +1200 ns
Reported dph:                       about 0 ns
Lock status:                       Phase lock
```

This is not a contradiction: `dph` measures the error relative to the calibrated target, and that target itself corresponds to a delay. The ±100 ns phase-lock entry threshold therefore does not mean that UTCPPS is within 100 ns of UTC.

UTCPPS at the front-panel BNC is intended to represent the UTC second. It is not yet a calibrated absolute UTC timing output. The example is specific to the tested hardware; it is not a guaranteed delay or a correction value for every board. Receiver timing errors and signal-path delays must also be considered. If an application requires accurate absolute UTC timing, measure and verify UTCPPS against an independent timing reference. Without compensation, UTCPPS on the tested hardware is typically about 1.2 µs late relative to GPSPPS (and approximately that late relative to UTC if GPSPPS itself is UTC-aligned). Automatic compensation is enabled by default on compatible receivers and uses the measured UTCPPS delay at LRV, not a fixed 1.2 µs correction.

Use `AP` to request manual synchronization when GPSPPS is available. This interrupts PICPPS and UTCPPS temporarily. Allow several PPS periods for synchronization and a fresh detector reading; `LTIC:held` indicates a reused reading and `dph:ovf` indicates an out-of-range or invalid measurement. Neither confirms the new phase alignment.

The LTIC measures GPSPPS against PICPPS. UTCPPS is a gated copy of PICPPS, not a separately generated PPS. The output gate adds propagation delay.

If GPSPPS is lost, PICPPS continues from the OCXO using the last established synchronization. UTCPPS continues as long as the output gate is enabled.

When GPSPPS returns and passes the normal recovery qualification, Algorithms 11-13 preserve that running `PICPPS` instead of immediately re-arming picDIV. Their phase loops resume from the preserved phase relationship. Algorithm 0 cannot steer phase, so it performs one delayed re-arm only after a fresh 100-second frequency average is valid and the absolute frequency error has remained within **0.02 Hz for 30 continuous seconds**.

During CT or LC calibration, however, the OCXO is deliberately steered away from normal operation. `PICPPS` therefore also moves in frequency and/or phase during calibration. The gate currently remains enabled during calibration, so UTCPPS must not be used as a UTC timing reference while calibration is active.

The complete closed-loop signal path — **OCXO → picDIV → LTIC → LC conversion → qErr correction → discipline algorithm → PWM → RC filter → Vctl → OCXO** — is documented in [REFERENCE.md — Hardware signal path](REFERENCE.md#2-hardware-signal-path).

For implementation details of the detector measurement and Vphase acquisition methods, see [REFERENCE.md — LTIC phase measurement](REFERENCE.md#6-ltic-phase-measurement). For the picDIV output and synchronization path, see [REFERENCE.md — picDIV and the UTCPPS output](REFERENCE.md#8-picdiv-and-the-utcpps-output). For receiver sawtooth correction and the exact `dph` relationship, see [REFERENCE.md — UBX-TIM-TP sawtooth correction](REFERENCE.md#9-ubx-tim-tp-sawtooth-correction).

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

For Algorithms 11-13, the previous `PICPPS` alignment is preserved throughout recovery and the phase loop resumes from that preserved state. Algorithm 0 instead waits for a valid fresh 100-second average and an absolute frequency error within **0.02 Hz for 30 continuous seconds**, then performs one delayed picDIV re-arm because it cannot correct phase itself.

`LOG1` distinguishes the three recovery events, even when periodic reports are paused:

```text
WARN [GPS] GPS reference lost; automatic holdover engaged.
INFO [GPS] GPS reference restored; rebuilding frequency average.
INFO [GPS] Reference recovered; frequency +0.000 Hz, Algorithm 11 Ph +2 ns; returning control.
```

The restoration message appears when the returning reference qualifies. If the frequency average is already ready, it instead says `GPS reference restored; frequency average available.` The later recovery message marks return to active control and reports the fresh frequency error and, for Algorithms 11-13, signed stable phase when available. The phase value is relative to the calibrated anchor.

A typical recovery with Algorithms 11-13 is:

```text
HOLDOVER
   |
   v
WAIT_FREQ
   |
   v
DISCIPLINE
   |
   v
ACQ -> FLCK -> PLCK
```

With Algorithm 0, the final lock progression stops at `FLCK`.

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

Passing CT and LC results are saved automatically. LC stores LTIC calibration and available digital PPS timing calibration together so their LRV remains consistent across reboots. `LL` and `PPL` read the separate models. Existing CT/LTIC calibration is preserved when upgrading from the previous version 3 hardware-calibration record. After a new save, older firmware may no longer be able to restore the version 4 record. PPT preferences are stored in common settings version 107; version 106 is accepted with AUTO enabled and manual offset zero, preserving other settings.

## 14. Factory reset

The factory-reset command is:

```text
CR YES
```

A factory reset removes saved settings and calibration so the next startup behaves like a fresh board.

After factory reset, expect:

1. built-in defaults;
2. no valid CT calibration;
3. no valid LTIC or digital PPS timing calibration;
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
V           Firmware version, compile timestamp, image CRC32 and authors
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
LC          Run LC; retain existing anchor
LC R        Run LC; determine a new anchor
LL          List LTIC calibration and RC timing model
PPL         List digital PPS timing calibration at LRV
```

These are service commands; missing required calibration is handled automatically. Digital timing calibration is optional for normal discipline, but required for automatic UTC compensation.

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
AP          Request picDIV synchronization (temporarily interrupts PICPPS and UTCPPS)
PPT [ns]    Show timing offsets or set manual offset (-5000..5000 ns)
PPT AUTO [0|1]  Automatic compensation (1=default)
PPD         Show PICPPS and UTCPPS delays (optional hardware)
TLM [PPD [0|1]]  List or configure PPS telemetry
F           Flush frequency averaging data
SP <n>      Set PWM directly
up1 / up10  Increase PWM
dp1 / dp10  Decrease PWM
```

These commands are for service and manual adjustment, not required for normal operation.

**PPT — PPS timing adjustment**

Automatic compensation is enabled by default. With a compatible receiver and LTIC phase discipline, the firmware advances GPSPPS by the measured UTCPPS delay at LRV. It automatically measures that delay through LC if it is missing and digital capture is fitted. Simply power on and wait for phase lock; no timing command is required. If the receiver cannot apply the offset or a digital fit fails, normal discipline remains available, but UTCPPS is not automatically aligned to UTC. An incompatible receiver produces a startup warning and disables automatic compensation for the current session, without changing the saved AUTO preference. Neither automatic nor manual timing changes are sent to that receiver, and missing digital calibration alone does not trigger LC.

```text
PPT         Show timing offsets and actual receiver userConfigDelay
PPT AUTO    Query automatic compensation (same detailed report)
PPT AUTO 1  Enable automatic compensation (default)
PPT AUTO 0  Disable only automatic compensation
PPT -50     Set independent manual offset to -50 ns (earlier GPSPPS)
PPT 0       Clear only the manual offset
```

A negative offset advances GPSPPS; a positive offset delays it. The automatic offset is the negative of the measured UTCPPS delay, rounded to integer ns. The manual offset (-5000 to +5000 ns) is added independently. Both settings are automatically saved to STM32 flash; the receiver is configured with an absolute runtime value and is not saved to receiver nonvolatile memory. An MCU-only reboot cannot accumulate the adjustment. For the tested M8 receivers, `userConfigDelay` has the opposite sign from the physical offset. Other receiver profiles require sign verification before use.

PPT displays the effective automatic compensation state, the measured UTCPPS delay to one decimal place, applied/requested offsets and actual receiver readback in integer ns (or `unknown` if readback fails). A verified configuration does not prove absolute UTC timing. Changing timing pauses discipline and discards transitional frequency counts, then rebuilds the frequency average and reacquires phase. Manual holdover remains manual; the user may return to discipline with `MD`. Settings writes are deferred or refused while calibration or an incompatible receiver operation is in progress. Read-only queries remain available. Automatic compensation is not available in frequency-only Algorithm 0, which does not hold the LTIC phase reference. The output gate is not yet automatically controlled, so UTCPPS must not be treated as aligned until phase lock is re-established.

#### PPS delay measurement (PPD)

`PPD` shows two independent raw delays relative to GPSPPS: PICPPS (before the output gate) and UTCPPS (after it). The CLI labels these `PICPPS - GPSPPS` and `UTCPPS - GPSPPS`, respectively. Positive means PICPPS or UTCPPS arrives later than GPSPPS. Each path reports its own measurement age and capture counters; missing or out-of-range pulses (outside ±100 µs) do not produce a fresh pair. Resolution is approximately 10.42 ns at 96 MHz, not a guarantee of absolute accuracy.

Digital PPS measurement requires the `GPSDO_PPS_CAPTURE` compile-time option and the following hardware connections:

| Signal | STM32 input |
|---|---|
| GPSPPS | PA6 (TIM3 CH1) |
| UTCPPS, after output gate | PA7 (TIM3 CH2) |
| PICPPS, before output gate | PB0 (TIM3 CH3) |

PA6 may share the existing GPSPPS connection at PB10 after its 100 Ω resistor. Use short wires, verify input voltage limits and common ground, and leave PA1 (LTIC) unchanged. Do not drive the inputs while the MCU is unpowered. Series resistors do not provide voltage protection.

PC13 (`PIN_UTCPPS_EN` in firmware) is the active-high UTCPPS output gate enable. Firmware drives it high at startup, even when digital capture is disabled. The blue LED is active-low: off means the gate is enabled, on means it is inhibited. The previous heartbeat and fault blink are removed. Automatic output gating is not implemented yet; the existing picDIV startup sequence is unchanged.

Running `PPD` does not change `LC`, `PPT` or the discipline loop. It measures the relative board delay, not absolute UTC alignment. The reported digital delays are raw; qErr is not subtracted.

`PPL` is the separate read-only calibration command. Unlike `PPD`, it shows the calibrated delays at LRV, not the current PPS interval. The results are available even if reports are paused or GPSPPS is temporarily absent. For example:

```text
Digital PPS timing calibration at LRV 1.9343 V (saved)
  PICPPS - GPSPPS: +1145.8 ns
  UTCPPS - GPSPPS: +1147.4 ns
```

A failed save is reported as `RAM only`; reboot may restore the earlier matching calibration. A missing result is shown as unavailable. Neither `LL` nor `PPL` adjusts signal timing.

The digital TIC measures PPS delays continuously, independently of LTIC. When both features are enabled, fresh LTIC readings and the receiver's latched qErr are also matched to the digital measurements from the same PPS event. LC also uses these synchronized measurements to estimate the PICPPS and UTCPPS delays relative to GPSPPS at LRV. Digital capture remains independent of LTIC for diagnostics and possible future discipline modes.

Use `TLM` to configure optional human-readable telemetry sections:

```text
TLM         List optional telemetry sections and their status
TLM PPD     Show synchronized PPS reporting status
TLM PPD 1   Enable synchronized PPS reporting
TLM PPD 0   Disable synchronized PPS reporting
```

Reporting is off after every reboot and does not change measurement or calibration. Use `RH` and `RR` if reports are tab-delimited or paused. When enabled, the additional line looks like:

```text
PPSsync: seq=573 V=1.9710V qErr=4.4ns PICPPS=1177.1ns UTCPPS=1177.1ns
```

`seq` identifies the LTIC acquisition (deduplicate repeated sequence numbers within a boot). `V` is the accepted LTIC voltage, `qErr` is its latched receiver correction, and `PICPPS` and `UTCPPS` are the raw PICPPS and UTCPPS delays relative to the same GPSPPS pulse. `---` means the corresponding value was unavailable or could not be matched. Held or invalid voltages are not reported as new measurements. Tab-delimited telemetry is unchanged.

### 15.6 Holdover

```text
MH          Enter manual holdover
MD          Return to disciplined operation
```

## 16. Normal daily operation

Required calibration is started automatically, and successful CT and LC results are saved automatically. Normal startup requires no operator intervention.

A typical warm start with Algorithms 11-13 is:

```text
WARMUP
  -> WAIT_FREQ
  -> DISCIPLINE / ACQ
  -> FLCK
  -> PLCK
```

With Algorithm 0, the lock-state progression stops at `FLCK`.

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
- a working PWM control path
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

The normal automatic sequence is:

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
-> acquire phase lock (Algorithms 11-13 only)
```

Manual commands are primarily for diagnostics, development and hardware service.

A correctly assembled and calibrated GPSDO operates without routine operator intervention.

## 19. PC tuner

The optional PC tuner provides a graphical interface for monitoring, plotting, calibration, logging and algorithm tuning. Normal GPSDO operation does not require it.

See [TUNER.md](TUNER.md) for installation, connection and operating instructions.
