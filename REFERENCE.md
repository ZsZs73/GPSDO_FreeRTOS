# GPSDO FreeRTOS — Technical Reference

This document is the technical reference for the **ZsZs73 GPSDO_FreeRTOS fork**.

It complements:

- `README.md` — project overview and quick start
- `MANUAL.md` — operator-facing setup, calibration, states, telemetry and troubleshooting
- [TUNER.md](TUNER.md) — PC tuner installation and operation

`REFERENCE.md` is intentionally implementation-oriented. It explains the signal path, measurement model, calibration model, control states, retained algorithms, persistence architecture and serial interfaces in enough detail to understand how the firmware works and to compare future upstream changes against the fork.

The fork is selective rather than a wholesale mirror of upstream. Scientific, measurement, calibration and control-loop logic adopted from upstream is kept as close to upstream as practical, while features not used by this hardware are omitted.

## Table of contents

- [1. Scope](#1-scope)
- [2. Hardware signal path](#2-hardware-signal-path)
- [3. Firmware architecture](#3-firmware-architecture)
- [4. Frequency measurement](#4-frequency-measurement)
- [5. PPS and reference qualification](#5-pps-and-reference-qualification)
- [6. LTIC phase measurement](#6-ltic-phase-measurement)
- [7. Vphase acquisition methods](#7-vphase-acquisition-methods)
- [8. picDIV and the `UTCPPS` output](#8-picdiv-and-the-utcpps-output)
- [9. UBX-TIM-TP sawtooth correction](#9-ubx-tim-tp-sawtooth-correction)
- [10. Hardware calibration](#10-hardware-calibration)
- [11. Control states](#11-control-states)
- [12. Control-state flows](#12-control-state-flows)
- [13. Lock states](#13-lock-states)
- [14. Discipline algorithms](#14-discipline-algorithms)
- [15. Control-output path](#15-control-output-path)
- [16. Flash storage](#16-flash-storage)
- [17. Factory reset](#17-factory-reset)
- [18. LOG1 event logging](#18-log1-event-logging)
- [19. Human-readable telemetry](#19-human-readable-telemetry)
- [20. Machine-readable telemetry](#20-machine-readable-telemetry)
- [21. Serial interfaces](#21-serial-interfaces)
- [22. Firmware identification](#22-firmware-identification)
- [23. OLED and alarm LED](#23-oled-and-alarm-led)
- [24. Receiver compatibility](#24-receiver-compatibility)
- [25. Compile-time feature policy](#25-compile-time-feature-policy)
- [26. How upstream changes are adopted](#26-how-upstream-changes-are-adopted)
- [27. Relationship to upstream documentation](#27-relationship-to-upstream-documentation)
- [28. Source-of-truth rule](#28-source-of-truth-rule)

## 1. Scope

The current fork documents and supports these discipline algorithms:

- **Algorithm 0** — frequency-only controller and safe fallback
- **Algorithm 11** — LTIC-Lars continuous PI controller
- **Algorithm 12** — LTIC multi-level accumulator
- **Algorithm 13** — LTIC/Kalman controller

The documented operator surface is limited to these supported algorithm numbers; other algorithm numbers are not exposed by the current firmware.

The following upstream subsystems are intentionally outside the scope of this fork and therefore outside this reference:

- TFT displays
- LCD displays
- TM1637 displays
- external DAC hardware
- SPAN hardware support

The following upstream-derived areas remain relevant and are retained:

- LTIC phase measurement
- robust edge-line fitting
- periodic-third rejection
- bend/curvature rejection and bend tracking
- picDIV phase capture
- UBX-TIM-TP sawtooth correction
- Algorithms 11, 12 and 13
- PC tuner support
- the second hardware serial port used by the upstream Bluetooth path, although this fork does not use Bluetooth

## 2. Hardware signal path

The GPSDO is a closed feedback loop. GPS provides the long-term timing reference, the OCXO provides the 10 MHz output, picDIV derives `PICPPS` from the OCXO, the LTIC measures phase between `GPSPPS` and `PICPPS`, and the selected discipline algorithm steers the OCXO through the PWM/Vctl path.

In parallel, the digital TIC measures the delays of `PICPPS` and `UTCPPS` relative to `GPSPPS`. It provides independent timing measurements and calibration diagnostics, but does not yet participate in the feedback loop.

### 2.1 Complete feedback loop — LTIC path

```text
                              +----------+  10MHz clock  +------------+
                              | PICdiv   |<--------------|    OCXO    |
                              | hardware | (square wave) | (hardware) |
                              +----------+               +------------+
                              PICPPS  |                            ^
                          (dig.pulse) |                            |
                                      v                            |
 +--------------+                 +---------------+                |
 | GPS RECEIVER | GPSPPS (pulse)   | LTIC hardware |                |
 | (hardware)   |---------------->| compares the  |                |
 +--------------+                 | two PPS edges |                |
             |                    +---------------+                |
             |                       |                             |
             |                       | Vphase (analog voltage)     |
             |                       v                             |
             |               +----------------+                    |
             |               | GPSDO firmware |                    |
             |               |                |<-- LC calibration  |
             |               | V -> raw phase |    values          |
             |               +----------------+                    |
             |                      |                              |
             |                      | raw LTIC phase (ns)          |
             | qErr (ns)            |                              |
             +------+        +------+                              |
                    |        |                                     |
                    v        v                                     |
                +---------------------+                            |
                |   GPSDO firmware    |                            |
                | sawtooth correction |                            |
                | if SAW is enabled   |                            |
                +---------------------+                            |
                        |                                          |
                        | dph corrected phase offset               |
                        | (ns)                                     |
                        v                                          |
               +-----------------------+                           |
               |     GPSDO firmware    |                           |
               |   selected algorithm  |                           |
               |filters/estimates phase|                           |
               +-----------------------+                           |
                        |                                          |
                        | phase (ns)                               |
                        v                                          |
                +---------------------+                            |
                |     GPSDO firmware  |                            |
                | control calculation |                            |
                +---------------------+                            |
                        |                                          |
                        | PWM (pulse width modulated digital)      |
                        v                                          |
                +----------------+    Vctl (analog voltage)        |
                |     RC filter  |---------------------------------+
                +----------------+
```

This diagram is the canonical overview of the phase-control loop as implemented by this fork. The underlying signal path is derived from upstream GPSDO_FreeRTOS; this diagram reflects the subset and hardware configuration retained by this fork. The frequency-measurement path also counts the OCXO 10 MHz against GPSPPS, as described in [Frequency measurement](#4-frequency-measurement).

Telemetry-visible values in this path include `Vphase`, `qErr`, `dph`, `phase`, `PWM` and `Vctl`.

### 2.2 Digital TIC measurement path

The digital TIC uses the three rising-edge capture channels of TIM3 to measure
PICPPS and UTCPPS independently against GPSPPS. Unlike the LTIC path, it does
not require an analog voltage conversion or an existing LTIC calibration to
measure these delays.

```text
+--------------+       +----------+  10MHz clock  +------------+
| GPS RECEIVER |       | PICdiv   |<--------------|    OCXO    |
| (hardware)   |       | hardware | (square wave) | (hardware) |
+--------------+       +----------+               +------------+
      |                      |
      |                   PICPPS ----+----> LTIC
      |                      v       |
      |               +-----------+  |
      |               |Output gate|<-|--------
      |               | hardware  |  |  PC13 / UTCPPS_EN (firmware GPIO)
      |               +-----------+  |
      |                      |       |
      |                   UTCPPS     |
      |       BNC <----------+       |
      |                      |       |
   GPSPPS                    |       |
      |                      |       |
  PA6 |                  PA7 |   PB0 |
  CH1 v                  CH2 v   CH3 v
 +----------------------------------------+
 | TIM3: free-running 96 MHz counter      |
 | Rising-edge hardware capture           |
 +----------------------------------------+
                      |
                      | capture timestamps (ticks)
                      v
 +----------------------------------------+
 | Pair and validate each PPS delay       |
 | Convert signed tick differences to ns  |
 +----------------------------------------+
                      |
                      | PICPPS - GPSPPS (ns)
                      | UTCPPS - GPSPPS (ns)
                      |
                      +------------------------> PPD
                      |
                      v
 +----------------------------------------+
 | Match digital pairs to LTIC sample     |<-- GPSPPS epoch (TIM2)
 | Reject stale or mismatched samples     |<-- accepted Vphase
 +----------------------------------------+<-- paired qErr (if valid)
                      |
                      | synchronized sample
                      +------------------------> PPSsync telemetry
                      |
                      v
 +----------------------------------------+
 | LC: collect samples during sweep       |
 | Fit after analog LC passes             |<-- LRV, LNV, polarity
 +----------------------------------------+
                      |
                      v
          PICPPS delay at LRV (ns)
          UTCPPS delay at LRV (ns)
          Fit sensitivity and quality diagnostics
                      |
                      v
          Valid delays saved with LRV --> PPL
```

GPSPPS also feeds picDIV synchronization, the LTIC detector and the existing
TIM2 frequency-measurement input on PB10. The output gate is controlled by
PC13 (`PIN_UTCPPS_EN` in firmware); it is held enabled in the current
implementation. UTCPPS is the gated copy of PICPPS, not an independently
generated PPS.

At 96 MHz, the digital TIC has a nominal resolution of 10.42 ns per tick and
accepts signed delays within ±100 µs. Positive delay means that PICPPS or
UTCPPS arrives after GPSPPS. Missing UTCPPS does not prevent PICPPS measurement.

`PPD` reports the latest valid raw delays independently of LTIC. When both
measurement paths are enabled, the firmware also matches the digital captures
to the same GPSPPS event as the accepted LTIC voltage. The optional `PPSsync`
telemetry reports this synchronized sample, including qErr when available.
LC collects fresh synchronized samples during its sweep. After analog LC
passes, it estimates the physical delay of each PPS signal at LRV. It fits raw voltage against raw
physical delay; qErr is not subtracted from either measurement in this fit.

The two calibration models share one LC sweep, but their calculations,
validity and readouts are separate (`LL` for LTIC and `PPL` for digital TIC).
Passing digital delays are saved with their associated LRV. They are not yet
used to steer the OCXO, adjust GPSPPS timing automatically, or control the
output gate. For implementation details, see
[Digital PPS delay measurement](#digital-pps-delay-measurement-ppd),
[Synchronized LTIC and digital PPS samples](#synchronized-ltic-and-digital-pps-samples),
and [LC calibration](#102-lc--ltic-detector-calibration).

### 2.3 Signals and values

| Signal / value | Produced by | Consumed by | Meaning |
|---|---|---|---|
| `GPSPPS` | GPS receiver hardware | picDIV, LTIC, TIM2 (PB10) and TIM3 CH1 (PA6) | Physical 1 PPS emitted by the receiver; includes receiver timing error |
| `qErr` | GPS receiver timing engine | GPSDO firmware | how far the GPSPPS rising edge was from the receiver's internally calculated ideal PPS rising edge |
| 10 MHz clock | OCXO hardware | picDIV hardware and STM32 frequency counter | the disciplined output clock |
| `PICPPS` | picDIV hardware | LTIC, TIM3 CH3 (PB0) and output gate | OCXO-derived 1 PPS before the output gate; initially synchronized to GPSPPS, then continues from the OCXO |
| `UTCPPS` | Output gate | Front-panel BNC and TIM3 CH2 (PA7) | Gated copy of PICPPS, intended for UTC timing; absolute alignment is not yet verified |
| `UTCPPS_EN` | GPSDO firmware (PC13, `PIN_UTCPPS_EN`) | Output gate | Active-high gate enable, held high at startup; independent of TIM3 |
| `Vphase` | LTIC hardware | GPSDO firmware | analog representation of the time offset between GPSPPS and `PICPPS` |
| LC calibration values | saved calibration | GPSDO firmware | parameters used to convert `Vphase` into raw phase in nanoseconds |
| raw LTIC phase | GPSDO firmware | sawtooth-correction stage | phase derived from `Vphase`, before applying `qErr` |
| `dph` | GPSDO firmware | selected algorithm and telemetry | corrected instantaneous phase offset for the current second |
| `phase` | selected algorithm | control calculation and telemetry | filtered or estimated phase used by the control loop |
| `PWM` | GPSDO firmware | RC filter | digital control signal sent to the filter |
| `Vctl` | RC filter | OCXO EFC input | analog control voltage that steers the oscillator |
| PICPPS − GPSPPS | TIM3 CH3 and CH1 | `PPD`, synchronized sample and LC | Raw signed PICPPS delay in ns (`PICPPS` in `PPSsync`) |
| UTCPPS − GPSPPS | TIM3 CH2 and CH1 | `PPD`, synchronized sample and LC | Raw signed UTCPPS delay in ns (`UTCPPS` in `PPSsync`) |
| Synchronized PPS sample | GPSDO firmware | `PPSsync` telemetry and LC | Accepted Vphase, acquisition sequence, available raw digital delays and paired qErr when valid |
| Digital LC delays at LRV | LC digital fits | Calibration log, saved hardware calibration and `PPL` | Independently estimated physical PICPPS and UTCPPS delays relative to GPSPPS at LRV |

### 2.4 LTIC feedback loop sequence

The closed loop works as follows:

1. The **GPS receiver** emits GPSPPS once per second.
2. The **OCXO** produces the 10 MHz output. The STM32 counts it for frequency measurement, and **picDIV** divides it to `PICPPS` for phase comparison.
3. The **LTIC hardware** compares the rising edge of GPSPPS with the rising edge of `PICPPS` and produces `Vphase`, an analog voltage representing their time offset.
4. The **GPSDO firmware** uses the saved **LC calibration** values to convert `Vphase` into raw LTIC phase in nanoseconds.
5. If sawtooth correction is enabled and a correctly paired receiver correction is available, the firmware applies `qErr` and produces `dph`, the corrected phase offset for that second.
6. The selected discipline algorithm filters or estimates the phase and maintains its internal `phase` value.
7. The control calculation produces `PWM`; the RC filter converts this into `Vctl`, which drives the OCXO EFC input.
8. The changed OCXO frequency and phase feed back into both the STM32 frequency measurement and the next picDIV/LTIC phase comparison, closing the loop.

The sections that follow describe each part of this loop in more detail.

## 3. Firmware architecture

The firmware runs under FreeRTOS and separates time-critical measurement from slower control, GPS, telemetry and sensor work.

The important responsibilities are:

| Area | Responsibility |
|---|---|
| Frequency relay path | PPS-triggered frequency measurement and averaging |
| Control task | Warm-up, calibration, state gating, algorithm execution and OCXO steering |
| GPS task | NMEA/UBX parsing, receiver configuration and TIM-TP handling |
| Display/report task | OLED, human telemetry, tab telemetry and alarm LED |
| Sensor task | Environmental and supply monitoring |
| CLI task | Command parser and service interface |
| Uptime path | PPS-driven uptime during normal operation and local continuation during holdover |

Shared state is protected by FreeRTOS mutexes. Measurement paths that must stay tightly aligned to PPS are kept out of slow display or CLI code.

### 3.1 Control-state terminology

The firmware uses explicit **control states** to describe which stage of operation is active:

```text
WARMUP
CALIBRATION
WAIT_GPS
WAIT_PPS
WAIT_FREQ
DISCIPLINE
HOLDOVER
```

These names are used throughout this reference. `DISCIPLINE` means the selected discipline algorithm is allowed to steer the OCXO; it does not by itself mean the oscillator is locked.

Lock state while in `DISCIPLINE` is reported separately as the **lock states** `ACQ`, `FLCK` and `PLCK`.

All control states, including `DISCIPLINE`, are described in [Control states](#11-control-states). Their normal startup and recovery relationships are shown in [Control-state flows](#12-control-state-flows), and `ACQ`/`FLCK`/`PLCK` are described separately in [Lock states](#13-lock-states).

## 4. Frequency measurement

The STM32 counts OCXO cycles continuously. A GPSPPS event captures the counter, so the difference between consecutive captures gives the number of OCXO cycles in one reference second.

For a nominal 10 MHz oscillator:

```text
frequency error = captured_cycles - 10,000,000
```

The firmware maintains progressively longer frequency averages. Entering `DISCIPLINE` requires a **fresh 100-second frequency average**.

### 4.1 Fresh 100-second frequency average

The frequency-capture path continues running while the firmware is in the `WARMUP` control state. This is because the high-priority PPS/frequency task continues to process valid PPS events independently of the higher-level control state; warm-up does not stop or restart that timing path.

Those warm-up frequency samples are deliberately excluded from the **fresh 100-second frequency average**, because the OCXO is still moving thermally.

When `WARMUP` completes, the firmware explicitly discards that history:

- the published frequency snapshot is invalidated immediately, so stale `full10`, `full100` or longer-average flags cannot qualify the unit;
- the frequency task is told to flush its ring buffer and cumulative averages;
- the fresh 100-second frequency average then starts again from measurements taken after the oscillator is warm.

For an already calibrated unit whose GPS/PPS prerequisites are ready, this produces the control-state sequence:

```text
WARMUP
   |
   v
WAIT_FREQ
   |
   | fresh 100-second frequency average complete
   v
DISCIPLINE
```

If GPS/PPS or calibration is not yet ready, the corresponding control states occur before `WAIT_FREQ`.

The same fresh 100-second frequency average is rebuilt after calibration and reference recovery.

## 5. PPS and reference qualification

PPS qualification uses hysteresis in **both directions** once normal control has been established. A single missing pulse does not immediately force `HOLDOVER`, and a single returning pulse does not immediately end it.

### 5.1 Loss qualification

A previously usable physical PPS reference must be absent continuously for approximately **10 seconds** before it is declared lost.

If the unit had already reached the `DISCIPLINE` control state, qualified reference loss moves it to the automatic `HOLDOVER` control state.

If `DISCIPLINE` has **not** yet been reached, the firmware does not enter holdover. It remains in or returns to the appropriate startup/waiting control state, normally `WAIT_GPS` or `WAIT_PPS`.

So the loss side of the hysteresis is:

```text
usable PPS
   |
   | no fresh PPS for about 10 s
   v
reference lost
```

### 5.2 Recovery qualification

Recovery from automatic `HOLDOVER` is also qualified over time.

Recovery requires approximately **10 seconds of uninterrupted returning PPS**, matching the approximately 10-second loss qualification in the other direction.

The firmware does **not** simply count ten pulses. The first returning physical PPS edge starts the 10-second recovery interval. Because PPS is nominally 1 Hz, each following edge is expected about one second later. A separate **1.5-second freshness limit** is used only to decide whether that returning sequence is still continuous. If the gap between two PPS edges exceeds approximately 1.5 seconds, the sequence is considered broken and the 10-second recovery interval starts over.

Recovery completes only when:

- the GPS position/reference state is usable;
- returning PPS edges have remained uninterrupted;
- the elapsed time from the first edge of that uninterrupted sequence to the latest edge is at least approximately **10 seconds**.

At exactly 1 PPS this normally means **11 consecutive PPS edges spanning 10 one-second intervals**, not a literal ten-edge counter.

So the two constants serve different purposes:

```text
10.0 s   total qualification time for loss or recovery
1.5 s    maximum gap between returning PPS edges before recovery restarts
```

The recovery side of the hysteresis is therefore:

```text
HOLDOVER
   |
   | continuous returning PPS for about 10 s
   | no inter-pulse gap > about 1.5 s
   v
PPS recovery qualified
```

The first valid PPS during initial startup is different: initial acquisition does not use this 10-second recovery delay. The delay applies when recovering from an already-established reference that was lost.

Taken together, the two directions are intentionally symmetrical in time:

```text
DISCIPLINE -> HOLDOVER   about 10 s of PPS absence
HOLDOVER   -> recovery   about 10 s of continuous PPS presence
```

### 5.3 Fresh 100-second frequency average after recovery

PPS recovery and the fresh 100-second frequency average are separate requirements.

When the PPS recovery test completes, automatic `HOLDOVER` is cleared. That means the returning GPS/PPS reference has been accepted as continuously usable again; it does **not** yet mean that the unit can immediately return to `DISCIPLINE`.

The firmware then switches to the `WAIT_FREQ` control state if the required fresh 100-second frequency average is not yet complete. At qualified restoration it logs `GPS reference restored; rebuilding frequency average.` or, if already ready, `GPS reference restored; frequency average available.` This event is separate from the later control handoff, and is emitted even when periodic reports are paused.

Frequency samples collected during the approximately 10-second PPS recovery interval already contribute to the fresh 100-second frequency average. Therefore `WAIT_FREQ` normally begins with less than the full 100 seconds remaining.

### 5.4 PICPPS handling after recovery

The existing `PICPPS` alignment is not handled the same way by all algorithms after reference recovery.

For **Algorithms 11-13**, the running `PICPPS` is preserved. Recovery does not immediately re-arm picDIV. These algorithms have a phase loop, so after the fresh frequency average is available they resume from the preserved phase relationship and steer it back toward the restored GPS reference.

**Algorithm 0** is frequency-only and cannot correct PPS phase. It therefore queues one delayed picDIV re-arm after recovery. That re-arm occurs only after:

- a fresh 100-second frequency average is valid; and
- the absolute 100-second frequency error remains at or below **0.02 Hz continuously for 30 seconds**.

This avoids throwing away useful phase continuity for Algorithms 11-13 while still allowing Algorithm 0 to re-establish UTC phase alignment after its frequency has recovered.

When normal control resumes after reference recovery, the firmware logs the fresh 100-second frequency error. Algorithms 11-13 also report the signed stable phase value from the active algorithm when available; Algorithm 0 reports frequency only.

## 6. LTIC phase measurement

The LTIC receives two signals: `GPSPPS` from the receiver and `PICPPS` from picDIV.

The LTIC measures the **time difference between the rising edges of those two PPS pulses** and converts that interval into an analog ramp voltage, `Vphase`.

`Vphase` is the detector measurement. It is distinct from `Vctl`, which is the analog control voltage applied to the OCXO EFC input.

The MCU must acquire `Vphase` once per PPS and turn that analog value into a trustworthy detector reading before LC calibration can convert it to phase.

Conceptually:

```text
LTIC hardware
    |
    | Vphase on PA1
    v
Vphase acquisition method
    |
    | accepted detector level
    v
LC conversion
    |
    | raw phase in ns
    v
qErr correction, if enabled and available
    |
    v
dph
```

The LC conversion is conceptually:

```text
raw_phase_ns = (Vphase - reference_voltage_v) * ns_per_volt
```

This is a linear approximation to the detector's exponential response around the calibrated operating point; it is not an exact conversion across the entire voltage ramp. The stored detector polarity is used by the control algorithms to choose the steering direction.

The raw LTIC phase is an estimate of the timing relationship to the GPSPPS edge, expressed relative to `reference_voltage_v`. The receiver's `qErr` correction, when available and enabled, compensates for the GPSPPS edge's quantization error relative to the calculated ideal PPS epoch. It does not remove an error in the LTIC reference voltage itself. See [UBX-TIM-TP sawtooth correction](#9-ubx-tim-tp-sawtooth-correction) and [reference_voltage_v](#1022-reference_voltage_v).

## 7. Vphase acquisition methods

The current firmware retains **two runtime-selectable ways to acquire `Vphase`** from PA1.

```text
LRM 0   legacy median-sample method
LRM 1   edge-synchronised line-fit method (default)
```

Both methods read the same LTIC hardware and both ultimately publish one accepted `Vphase` value for the phase-control path. They differ only in how the analog detector output is sampled and validated.

`LRM` is primarily a diagnostic/A-B comparison control. The default is the newer edge-fit method.

### 7.1 Legacy median-sample method — `LRM 0`

The legacy method is the simpler acquisition path used before the edge-fit method was adopted.

After GPSPPS wakes the high-priority frequency task, the LTIC reader:

1. waits approximately **50 microseconds** after the GPSPPS edge;
2. takes **15 settled `analogRead()` samples** from PA1;
3. sorts those samples;
4. selects the median sample;
5. uses that median as the detector-level estimate.

In simplified form:

```text
GPSPPS edge
   |
   | ~50 us
   v
15 ADC samples
   |
   v
median
   |
   v
Vphase estimate
```

The median makes this method resistant to an isolated bad ADC sample and it is useful as a simple reference path for diagnostics.

Its limitation is timing: all samples are taken **after** the GPSPPS edge, and their individual conversion times are not used to reconstruct the detector value at the edge itself. The result is therefore a robust sample of the detector shortly after the edge, rather than an estimate explicitly referred back to the edge time.


### 7.2 Edge-synchronised line-fit method — `LRM 1`

The default method measures a short burst of direct ADC1 conversions around the GPSPPS event and records the TIM2 time associated with every conversion.

The current burst contains up to **64 conversions**.

Instead of choosing one conversion, the firmware fits detector code as a function of time:

```text
ADC code
   ^
   |       .  . .
   |    . .
   |  .
   +-----------------> time from GPSPPS edge
```

The fitted line is then evaluated at the GPSPPS reference time. In other words, the method asks:

> Given how the detector voltage was changing during this short burst, what was its level at the timing edge?

This removes much of the arbitrariness of choosing one ADC conversion a fixed number of microseconds after GPSPPS. It also provides enough internal information to detect abnormal bursts that a simple median cannot distinguish.

#### 7.2.1 Software components in the edge-fit path

The edge-fit acquisition is split across the PPS interrupt path and the highest-priority frequency task.

| Software component | Role |
|---|---|
| PPS capture ISR in `gpsdo_isr.cpp` | captures the PPS timing event and wakes the frequency-processing path |
| `vFreqRelayTask` in `gpsdo_freq.cpp` | owns per-PPS frequency processing and invokes the LTIC edge-acquisition path |
| `ltic_edge_sync()` in `gpsdo_tasks.cpp` | predicts the next GPSPPS edge, prepares ADC1, catches the edge and records the timed ADC burst |
| `ltic_read_fast()` in `gpsdo_tasks.cpp` | processes the `LRM 1` burst and passes its timed samples to the fit stage |
| `ltic_fit()` in `gpsdo_tasks.cpp` | performs the robust line fit and the structural validation used only by `LRM 1` |

This is why the edge-fit code lives close to the frequency/PPS task even though the resulting value is later consumed by the discipline algorithms: precise timing belongs in the PPS path, not in a slower display or sensor task.

#### 7.2.2 Edge-fit acquisition sequence

For `LRM 1`, the software sequence is:

1. `vFreqRelayTask` calls `ltic_edge_sync()` while waiting for the next PPS.
2. `ltic_edge_sync()` predicts the next GPSPPS time from the previous valid capture interval.
3. It brings ADC1 up shortly before that expected edge and performs a precharge/reference conversion.
4. Close to the predicted GPSPPS, it temporarily masks scheduling/interrupt activity tightly enough to identify the actual capture edge.
5. Immediately after the edge it collects a burst of direct ADC conversions.
6. For every conversion it records:
   - ADC code;
   - elapsed TIM2 ticks from the edge;
   - conversion duration.
7. After the GPSPPS event wakes `vFreqRelayTask`, `ltic_read_fast()` passes the timed burst to `ltic_fit()`.
8. If the fit and validation tests pass, the fitted edge level becomes the `LRM 1` candidate Vphase estimate.

That candidate then enters the common acceptance path described in [Common Vphase acceptance and qErr pairing](#73-common-vphase-acceptance-and-qerr-pairing).

#### 7.2.3 What “robust line fit” means

A normal least-squares line can be badly distorted by even one corrupt ADC conversion. The LTIC fit therefore does not blindly fit all 64 samples once and trust the result.

Instead it repeatedly asks whether the samples are consistent with one straight detector ramp over this very short interval.

The main stages are:

##### 7.2.3.1 Conversion-duration screening

Every direct ADC conversion has a measured duration.

The fit first finds the shortest normal conversion duration and uses only conversions whose duration is close to it. A conversion that took unexpectedly long may have been disturbed by timing interference and is not automatically trusted as equivalent to the others.

##### 7.2.3.2 Initial line fit

For the currently accepted sample set, the firmware fits:

```text
ADC_code = level + slope * time
```

The fitted intercept `level` is the estimate of detector code at the reference edge. `slope` describes how the detector output was moving during the burst.

For each conversion the firmware then calculates a **residual**:

```text
residual = measured ADC code - value predicted by fitted line
```

If the burst really follows a clean line, those residuals should be small and mostly random around zero.

##### 7.2.3.3 Measuring normal scatter

The residuals are summarized using their median and median absolute deviation rather than an ordinary mean/standard deviation that could itself be dominated by a bad point.

That gives the fit a robust estimate of how much ordinary sample-to-sample scatter exists in this burst.

##### 7.2.3.4 Periodic-third pattern removal

Before treating a large residual as an isolated glitch, the firmware checks for a repeating **three-sample pattern**.

It separates residuals into three interleaved groups:

```text
samples:  0 1 2 3 4 5 6 7 8 ...
group:    A B C A B C A B C ...
```

If one of those three groups is consistently displaced while the other two agree, the problem is structured rather than a single random spike.

The firmware then removes that affected interleaved group from the fit and starts the fit again with the remaining samples.

Current thresholds require the group offset to be both:

```text
at least 6 ADC codes
```

and significant relative to the measured burst noise:

```text
at least 3 sigma
```

So “periodic-third rejection” means **rejecting the bad third of the samples from this fit**, not automatically rejecting the entire Vphase burst.

##### 7.2.3.5 Isolated outlier removal

After the periodic structure test, the fit examines the worst remaining residual.

If that point differs from the line by more than the larger of:

```text
6 ADC codes
```

or:

```text
4 x the robust residual scatter
```

the point is removed and the line is fitted again.

This can repeat for isolated glitches, up to the configured maximum of:

```text
LTIC_FIT_DROPS = 20
```

The fit must still retain at least:

```text
LTIC_FIT_MIN = 16
```

usable conversions. If too few trustworthy conversions remain, the burst is refused instead of manufacturing a phase value from weak data.

#### 7.2.4 Bend / curvature test

A burst can have small individual residuals and still be **systematically curved** rather than truly linear.

To detect that case, the accepted residuals are divided into early, middle and late portions. The firmware compares the middle portion with the two outer portions to estimate a bend/curvature value.

A conceptual example is:

```text
straight burst:       curved burst:

.                     .
  .                     .
    .                     .
      .                    .
        .                    ..
```

The important point is that some non-zero bend is normal for a real detector and ADC path. The firmware therefore does not compare bend with zero.

Instead it maintains a slowly changing **bend reference** representing what is normal for this particular board.

A burst is rejected for bend only when its curvature is both:

- sufficiently far from that board-specific reference; and
- statistically significant compared with the noise measured in the same burst.

The current main threshold is:

```text
LTIC_BEND_MAX = 5 ADC codes
```

and the statistical gate also requires approximately:

```text
5 sigma
```

of significance.

The normal bend reference tracks slowly:

```text
LTIC_BEND_TRACK = 32 bursts
LTIC_BEND_CLIP  = 1 ADC code per update
```

Only measurements within the usable detector band can train that reference.

A separate 15-burst median window allows the reference to move when many consecutive bursts show that the detector's normal bend level has genuinely shifted:

```text
LTIC_BEND_WIN = 15
```

This prevents one abnormal burst from teaching the detector that the abnormality is normal, while still allowing the reference to follow a sustained real change in the hardware.

The fork deliberately keeps this bend logic close to upstream.

#### 7.2.5 Failed-fit fallback and short hold

If the `LRM 1` fit is not usable, the edge-fit path does not immediately substitute an arbitrary new phase value.

When the burst timing is still known and a previous valid line slope exists, the firmware can carry the burst median back toward the GPSPPS edge using that previous slope. This provides a bounded fallback estimate when the current robust fit itself was refused.

The edge-fit path can also request a short reuse of the previously accepted Vphase value. This is bounded by:

```text
LTIC_HOLD_MAX = 3
```

so a run of failed or unsynchronised edge fits cannot masquerade indefinitely as fresh phase data.

These are `LRM 1` fallback mechanisms. The final decision to publish a new Vphase value, including confirmation of unusually large jumps, is common to both acquisition methods and is described next.

Fit-specific diagnostic counters distinguish outcomes such as:

- edge not available;
- too few usable conversions;
- successful line fit;
- periodic-third removal;
- bend rejection;
- other fit failure.

These counters are engineering diagnostics for the acquisition path. They are not control states or lock states.

### 7.3 Common Vphase acceptance and qErr pairing

After either acquisition method has produced a candidate detector value, both `LRM 0` and `LRM 1` pass through the same final acceptance path in `ltic_read_fast()`.

The common path guards against an implausibly large one-sample jump in Vphase. A candidate close enough to the last accepted value is published immediately. A large jump is held as a pending candidate and must be corroborated by a later similar reading before it replaces the previous accepted value.

Conceptually:

```text
LRM 0 median candidate --------+
                               |
                               v
                         common acceptance
                               |
                               v
LRM 1 edge-fit candidate ------+
                               |
                  accept / confirm large jump
                               |
                               v
                       published Vphase
```

If the `LRM 1` path has requested its short failed-fit hold, the common path reuses the previous accepted Vphase instead of publishing the current candidate.

The accepted value is then published as `g_ltic_voltage`.

The qErr pairing is part of this same final publication step:

- when a **new** Vphase reading is accepted, the firmware latches the qErr belonging to the current GPSPPS pulse;
- when the **previous** Vphase reading is reused, the firmware keeps the qErr that already belonged to that older reading.

This prevents an old Vphase measurement from being combined with a newer pulse's qErr.

The `kept` diagnostic count therefore belongs to this common acceptance layer, not specifically to the robust line fit.

## 8. picDIV and the `UTCPPS` output

picDIV divides the disciplined OCXO's **10 MHz output down to 1 PPS**, named `PICPPS`. Arming establishes its initial timing relative to `GPSPPS`. Subsequent phase discipline uses the calibrated LTIC reference voltage (LRV).

`UTCPPS` is the signal at the front-panel BNC after the output gate. Its name describes its intended purpose, not verified absolute UTC alignment. The two signals are derived from the same OCXO; UTCPPS is not generated by a second divider.

```text
GPSPPS --------------------+--> LTIC (GPSPPS input)
                           +--> TIM3 CH1 (PA6)
                           +--> picDIV synchronization

OCXO 10 MHz --> picDIV --> PICPPS --+--> LTIC (PICPPS input)
                                   +--> TIM3 CH3 (PB0)
                                   +--> output gate --> UTCPPS --+--> BNC
                                                                 +--> TIM3 CH2 (PA7)
```

The output gate adds propagation delay and can inhibit UTCPPS without stopping PICPPS. Automatic gating is not yet implemented; the gate is enabled at startup. TIM3 capture connections are optional.

### 8.1 Synchronization and arming

The **firmware** controls the picDIV ARM input.

When synchronization is requested, the firmware asserts ARM for:

```text
PICDIV_ARM_MS = 1001 ms
```

The active-low ARM input is held longer than one nominal PPS period. With the normal 200 ms control-task polling interval, the actual LOW duration is approximately 1.0–1.2 s. The output is stopped during arming; after ARM is released, picDIV synchronizes to the next GPSPPS rising edge and resumes generating `PICPPS` from the OCXO-derived 10 MHz clock.

This establishes initial alignment independently of the discipline algorithm. The LC implementation assumes an initial landing within approximately ±100 ns of the GPSPPS edge (one 10 MHz clock period), on either side of it. This is a design assumption, not an independently verified absolute timing specification for this hardware. The first valid LTIC measurement after synchronization cannot establish that accuracy: LC calibrates around a detector operating point that does not represent physical PPS edge coincidence.

`AP` requests this same arm sequence manually. It causes an output interruption, and held or invalid LTIC readings during the transition must not be interpreted as a new phase measurement.

Arming is requested only when the firmware has a usable, recent GPSPPS reference. The firmware does not try to re-synchronize picDIV from an absent or unqualified reference.

### 8.2 Role in the phase-control loop

The LTIC compares two physical PPS edges:

```text
GPSPPS  <---->  PICPPS from picDIV
```

The resulting phase estimate tells the controller how far the OCXO-derived `PICPPS` edge has moved relative to the calibrated target. Algorithms 11-13 use this estimate for phase discipline; Algorithm 0 uses frequency measurements only.

The front-panel BNC carries UTCPPS, a gated copy of PICPPS, not a separately corrected PPS. Gate and signal-path delays contribute to UTCPPS timing.

#### Example: phase lock versus absolute PPS timing

Phase lock is relative to the calibrated LTIC operating point; it does not certify absolute UTC alignment of UTCPPS. The LC conversion defines zero at `reference_voltage_v`, which corresponds to a nonzero detector charging interval (see [reference_voltage_v](#1022-reference_voltage_v)). Sawtooth correction compensates for the receiver's reported PPS quantization error; it does not remove that detector offset.

On the tested board, UTCPPS at the BNC was observed approximately **+1.2 µs** later than GPSPPS during Algorithm 11 phase lock, even though `dph` was close to zero. As an illustrative approximation, neglecting the receiver's instantaneous PPS error and the difference between PICPPS and UTCPPS:

```text
GPSPPS rising edge:               t = 0 ns
Calibrated LTIC phase target:      t = +1200 ns
PICPPS at the target:              t = +1200 ns
Reported phase error (dph):            0 ns
```

In this example, a further 10 ns of PICPPS delay would produce approximately `dph = +10 ns`, not `+1210 ns`. The controller measures the small error around its operating point. The stable offset relative to GPSPPS is separate from that error and does not by itself imply a frequency error.

The 1.2 µs value is a board-specific observation, not an absolute UTC measurement or a universal compensation constant. Absolute timing at the BNC additionally depends on the receiver's timing accuracy and signal-path delays. Automatic compensation uses the measured UTCPPS delay at LRV when enabled and supported. Without it, the tested hardware is typically about 1.2 µs late relative to GPSPPS; this is also approximately the UTC offset if GPSPPS is UTC-aligned. Absolute UTC alignment still requires verification against an independent timing reference.

**GPSPPS timing offset (`PPT`).** Automatic compensation is enabled by default. Define `D` as the signed measured UTCPPS minus GPSPPS delay at LRV (from `PPL`). With valid digital calibration, phase discipline and a compatible receiver, the automatic physical GPSPPS offset is `-round(D)`. Otherwise its contribution is zero. The independent manual offset is set by `PPT [ns]` (-5000 to +5000 ns), with negative meaning earlier and positive meaning later. `PPT AUTO [0|1]` queries/sets the automatic preference independently; `PPT 0` clears only the manual offset. The total physical offset is the sum of both contributions. With the verified M8 sign, the receiver's absolute `userConfigDelay` is the negative of this total, **not** an increment to the value read at startup. Other TP5 fields (including antenna and RF group delays) are preserved. No receiver configuration save is issued. Both preferences are auto-saved in STM32 common settings, not the measured-delay record; an MCU-only reboot re-applies the same absolute value rather than accumulating it.

At startup the two hardware-tested M8 profiles (hardware `00080000`, protocols `15.00` and `22.00`) are eligible for the existing TP5 write/readback probe. A configuration ACK alone does not establish the physical sign on a different receiver generation. Unknown profiles are not written. A startup warning reports that automatic UTCPPS delay compensation is disabled due to the incompatible receiver; the stored AUTO and manual preferences are retained for compatible hardware. Missing digital calibration alone does not trigger LC in this case. If supported, startup applies the planned absolute offset before normal synchronization; a missing UTCPPS measurement causes one automatic LC when phase discipline and digital capture are available, even if analog calibration was already valid. A passing LC updates the offset from its new digital result; failed analog LC preserves the previous result. A missing digital fit or manual calibration invalidation withdraws the automatic contribution; the manual contribution remains. A later manual LTIC edit does not force another automatic LC after the boot check; the user can run LC, re-enable AUTO or reboot. Automatic digital calibration attempts are bounded; a failed digital fit does not stop analog discipline. Algorithm 0 has no automatic UTCPPS compensation because it does not hold LRV. `PPT` reports measured delay, automatic and manual offsets, total requested physical offset and actual signed `userConfigDelay` read from the receiver. On an incompatible profile, `PPT` reports automatic compensation as `disabled (incompatible receiver)`; any manual offset shown remains a request, not an applied change. A successful read-only TP5 poll may still report the receiver delay; failed readback is shown as `unknown`. A supported receiver with mismatched or failed readback receives a separate warning. Repeating an unchanged PPT setting does not announce an application unless a write or retry is needed.

Hardware tests on an unidentified M8-compatible receiver (SW 2.01, protocol 15.00) and a genuine NEO-M8T-0 (TIM 1.10, protocol 22.00) verified that positive `userConfigDelay` advances GPSPPS and negative values retard it. With the OCXO held fixed using MH, a +500 ns receiver setting increased the measured PICPPS and UTCPPS separation from GPSPPS by approximately 500 ns; -500 ns had the opposite effect. This sign convention is verified for these two receivers, not assumed for other generations. The receiver configuration readback can precede the physical timing change by several PPS intervals. The transition interval can also bias the GPSPPS-gated frequency count (a 500 ns step corresponds to about five 10 MHz cycles); LTIC may temporarily reject samples. Stable-offset measurements were consistent with the existing qErr sign, but pulse association during transitions and absolute UTC accuracy were not independently verified.

Changing GPSPPS shifts the reference, not the LTIC anchor. ControlTask owns the transition; GPS task performs the absolute TP5 transaction, verifies configuration and attempts rollback on failure. Before the write, ControlTask pauses discipline and calibration, and FreqRelayTask clears frequency averages and discards transitional counts while retaining raw counter continuity and PPS uptime. After the transaction, five consecutive usable PPS intervals (each 0.5–1.5 s, with a fresh GPS fix) are required before restarting frequency averaging and re-seeding the existing control algorithm. Loss of reference restarts the settling qualification. This conservative guard covers the observed M8 response, not an arbitrary unverified receiver delay. No change is made to qErr mathematics. Manual holdover is preserved. Settings are persisted before applying the receiver change; if the change fails, the previous receiver configuration is restored when possible, and the configured preference remains available for an explicit retry or reboot. A rollback failure disables further writes for that boot and warns that UTC alignment is not assured. Writes are not started during warmup, CT/LC, divider arming or the GPS tunnel. See [Useful commands](MANUAL.md#15-useful-commands).

#### Digital PPS delay measurement (`PPD`)

With `GPSDO_PPS_CAPTURE` enabled, TIM3 captures rising edges on PA6 (GPSPPS, CH1), PA7 (UTCPPS, CH2) and PB0 (PICPPS, CH3) against one free-running counter. The clock frequency is derived from the APB1 clock and timer multiplier, with no counter prescaler, input prescaler or digital filter. At 96 MHz one tick is approximately 10.42 ns. Each output is paired independently with GPSPPS using signed differences of hardware capture timestamps, not interrupt arrival times. Positive delay means the output edge is later. A missing UTCPPS edge does not prevent PICPPS measurements. No change is made to TIM2 or the existing GPSPPS capture on PB10.

The 16-bit TIM3 counter wraps every 682.67 µs at 96 MHz (10.42 ns/tick). No rollover interrupts are used; only the three rising-edge captures generate callbacks. The CPU cycle counter checks the capture epoch, while a short millisecond timeout prevents reuse of stale edges. Only pairs within ±100 µs are accepted. Overcaptures and excessive apparent service latency are rejected. The epoch check assumes the capture is serviced within one timer period; a longer interrupt blockage can alias a capture by whole wraps. Each result becomes stale after 1.5 s without a valid pair. `PPD` reports PICPPS minus GPSPPS and UTCPPS minus GPSPPS (labelled `PICPPS - GPSPPS` and `UTCPPS - GPSPPS`), their separate ages and pairing counters, and shared overcapture and timing-fault counters. The difference between the two displayed delays is not a calibrated gate propagation-delay measurement. Capture servicing and interaction with LTIC sampling must be validated on hardware. Digital PPS measurement uses TIM3 exclusively and cannot coexist with the PB5 test signal generator.

PC13 (`UTCPPS_EN`, firmware `PIN_UTCPPS_EN`) is initialized high as a push-pull output at setup entry, independent of capture enable. The active-low onboard blue LED now indicates gate inhibition (on = disabled). The previous LED heartbeat and fault blink writes are removed; the 2 Hz uptime interrupt and alarm LED remain. No automatic gate control is introduced. The digital TIC runs continuously, independently of LTIC. Live measurements remain read-only and uncorrected by qErr. LC stores measured delays at LRV separately from the live captures. The stored UTCPPS delay supplies automatic receiver timing compensation; live PPD measurements do not drive the loop. Input thresholds and wiring contribute measurement uncertainty. The board delay does not independently establish absolute UTC alignment.

#### Synchronized LTIC and digital PPS samples

Each valid TIM3 output pair retains its GPS edge timestamp. After the existing LTIC acceptance and qErr latch, the full-width TIM2 capture associated with that voltage is checked against the TIM3 GPS epoch. TIM2's live counter and the DWT cycle counter estimate the edge epoch using the nominal 10 MHz reference; the TIM2 capture register is not read again and its interrupt flags are untouched. Matching requires a TIM2 capture no older than 10 ms, a coarse epoch agreement within 10 µs and a millisecond timestamp within 12 ms. These are rejection guards, not the measurement resolution. The signed digital delays still come only from the TIM3 capture registers. A stale, missing or mismatched output pair is unavailable independently for each path. The existing TIM3 interrupt-latency limitation still applies; a stopped or discontinuous DWT clock can also cause a match to be rejected.

The synchronized snapshot uses the existing LC voltage acceptance criteria, rejects held and railed samples, and includes the already-latched qErr only when the LC frame-freshness check passes and the frame is at most 1.5 s old. This preserves existing receiver correction semantics; it does not independently validate which physical pulse the receiver's TIM-TP frame describes. No qErr is applied to the digital delay. When both features are compiled in, synchronization runs for each accepted LTIC acquisition, regardless of report settings. The record expires after 1.5 s. `TLM` lists optional telemetry sections and their status. `TLM PPD [0|1]` queries or changes a volatile reporting flag, initially off on every boot. With reporting enabled, the human-readable report includes a self-contained `PPSsync` line (sequence, voltage, latched qErr, PICPPS and UTCPPS delays, labelled `PICPPS` and `UTCPPS`); a sequence may appear more than once because the report cadence is independent of PPS. Normal and tab-delimited reporting are unchanged when the diagnostic is off; tab-delimited reporting never includes the line. `PPD` remains independent of this option. LC reads the synchronized snapshot during its existing transit (see the digital timing fit below). The discipline algorithms do not consume it.

#### LTIC versus digital TIC: measurement reference and qErr

GPSPPS is generated by the GNSS receiver. After initial synchronization to
GPSPPS, picDIV generates PICPPS from the OCXO without following each GPSPPS edge.
Neither PICPPS nor UTCPPS follows instantaneous GPS sawtooth fluctuations.

LTIC measures the time difference between GPSPPS and PICPPS. Digital TIC
measures PICPPS and UTCPPS delays relative to GPSPPS.
GPS sawtooth error consequently affects both measurement methods, even when
the timing of PICPPS and UTCPPS remains unchanged relative to ideal UTC.

| Property | LTIC (analog TIC) | Digital TIC (TIM3) |
|---|---|---|
| Measurement principle | RC charging interval converted to ADC voltage | Difference of rising-edge hardware capture timestamps |
| Native measurement | Accepted `Vphase` in V | Signed delay in timer ticks, converted to ns |
| Reference | Calibrated LRV for phase deviations | GPSPPS edge for each output delay |
| Nominal single-count resolution near LRV | `LNV * 3.3 / 4096` ns/ADC count (about 0.85 ns at 1060 ns/V) | 10.42 ns/tick at 96 MHz |
| Measurement limitations | ADC and analog noise, RC nonlinearity, saturation and usable detector range | Timer quantization, input-channel skew and capture-epoch validity |
| Usable measurement range | Board-specific calibrated LRN (about 1.8 µs on the tested board) | Signed pair window of ±100 µs |
| Signals measured | GPSPPS and PICPPS | PICPPS and UTCPPS independently against GPSPPS |
| Current use | High-resolution phase measurement and fine OCXO discipline | Independent PICPPS/UTCPPS delay diagnostics, LC timing fit and cross-check of LTIC calibration; no feedback |
| Intended future use | Fine tracking in a possible hybrid detector | UTCPPS alignment calibration (used by PPT); possible future coarse acquisition and fallback or hybrid phase detection; not a feedback path |
| Receiver sawtooth correction | Raw voltage is unchanged; phase conversion and LC sweep fit can use valid qErr | `PPD` and `PPSsync` delays remain raw; LC uses raw voltage and raw delay |

**Resolution is not accuracy.** The 12-bit ADC uses a nominal 3.3 V scale,
so one ADC count represents about 0.806 mV. With an illustrative calibrated
LNV of 1060 ns/V, this corresponds to approximately 0.85 ns/count near LRV,
about twelve times finer than one TIM3 tick. This is a nominal local conversion
step, not a measured noise floor or a guarantee of sub-nanosecond accuracy.
Actual LTIC precision depends on the analog circuit, ADC noise and sample
processing.
Averaging or regression of multiple digital measurements can provide a delay estimate with finer resolution than a single timer tick, provided the signal edges occur at varying positions relative to the timer clock. Fixed delays in the measurement channels and signal paths still affect the absolute accuracy.

The two methods are complementary: LTIC is the fine phase detector, while
the digital TIC directly measures physical edge separation over a wider
window and observes both output paths. Digital capture does not replace
the LTIC discipline in the current implementation.

**Compare like with like.** On the tested board, Vphase increases when
PICPPS arrives later relative to GPSPPS. Let `V` be the accepted voltage,
`S` the positive LNV sensitivity in ns/V, `D` the raw TIM3 delay of PICPPS
or UTCPPS relative to GPSPPS, and `Dref` the fitted delay of that same signal
at LRV.
Near LRV the two measurements can be expressed in the same units and relative
to the same target:

```text
Analog raw phase deviation:   A = S * (V - LRV)
Digital raw phase deviation:  B = D - Dref
```

Compare `A` with `B`, not with the absolute edge separation `D`. Both contain
the same receiver sawtooth contribution. UTCPPS also includes the gate and
signal-path delay; its own fitted Dref must be used. With a valid qErr associated with
that GPSPPS pulse, the corresponding sawtooth-corrected comparison would be:

```text
Analog corrected deviation:   A_corrected = A - qErr
Digital corrected deviation:  B_corrected = B - qErr
```

This uses the existing LTIC subtraction convention (`dph`); verify the
physical sign and per-pulse association for the receiver before implementing
UTC-referenced digital timing, and account for detector orientation if it
differs from the tested board. The corrected digital deviation above is a
comparison formula, not a value currently produced by `PPD` or `PPSsync`.
Do not use a stale or unrelated qErr, or compare a corrected deviation with
an uncorrected one. Subtracting the same qErr from both leaves their difference
unchanged. Removing sawtooth does not remove the physical delay at LRV,
receiver timing bias, or board signal-path delays.

**Why the two LC sensitivity estimates use different fits.** Analog LC
estimates the local sensitivity as the magnitude of the verified phase sweep
rate divided by the fitted voltage rate (`abs(dPhase/dt) / abs(dV/dt)`). Its
independent variable is the sweep time. When the existing qErr coverage and
fit-quality guards pass, LC adjusts each sample's time coordinate by
`qErr / signed_rate` (where `signed_rate` follows the observed voltage ramp),
so GPSPPS edge jitter does not distort the inferred sweep slope. Raw voltage is
not changed. The uncorrected analog fit remains the fallback.

Digital LC instead uses a simultaneous voltage/edge-delay pair and fits
`D = Dref + b * (V - LRV)` directly. Here GPSPPS edge jitter moves both observations
along the same physical detector characteristic; no ideal sweep time is
needed. Correcting only one of these two raw observations would distort that
relationship. The digital slope `b` and analog LNV estimate the same local
physical sensitivity in magnitude, using different sample populations and
voltage windows (±0.10 V digital versus ±0.20 V analog). Their comparison is
therefore a consistency guard, not a comparison of raw versus corrected phase
samples. Neither fit is numerically forced to match the other: LNV and the
measured polarity only constrain acceptance of the digital result (see
[LC calibration](#102-lc--ltic-detector-calibration)).

The UTCPPS-minus-PICPPS delay from the same GPSPPS epoch also cancels the
common GPSPPS edge and its qErr, but still includes channel and signal-path skew.
The fitted physical delay at LRV is not an absolute UTC offset measurement.

### 8.3 GPS reference loss and re-synchronization

Once synchronized, picDIV continues generating `PICPPS` from the OCXO even if the GPS fix or GPSPPS reference is later lost.

During automatic holdover:

```text
OCXO 10 MHz
    |
    v
  picDIV
    |
    v
 PICPPS continues
```

PICPPS continues when the GPS reference disappears; UTCPPS also continues while the output gate is enabled. Their timing then follows the free-running OCXO from the last established synchronization point rather than being actively corrected against GPS.

When GPSPPS returns, the firmware first applies the normal PPS recovery qualification and requires a fresh 100-second frequency average before returning to `DISCIPLINE`.

Algorithms 11-13 preserve the running `PICPPS` instead of re-arming picDIV simply because GPS has returned. Their phase loops resume from the preserved phase relationship and steer it toward the restored reference. Algorithm 0 has no phase loop, so it requests one delayed re-arm after a valid fresh 100-second average remains within **0.02 Hz of nominal for 30 continuous seconds**.

```text
GPS/PPS available
    |
    v
firmware arms picDIV for 1001 ms
    |
    | ARM released; next GPSPPS edge arrives
    v
PICPPS synchronized to GPSPPS
    |
    | GPS/PPS lost
    v
PICPPS continues from OCXO
    |
    | GPS/PPS recovery qualified
    | fresh 100-second frequency average complete
    v
DISCIPLINE
    |
    +-- Algorithms 11-13: preserve PICPPS; resume phase control
    |
    +-- Algorithm 0: qualify frequency; request one delayed re-arm
```

Preserving the running PICPPS avoids an unnecessary discontinuity at reference recovery. It does not imply that `UTCPPS` remains precisely aligned to UTC during holdover. Normal startup arming and algorithm-specific re-arming for genuine phase-detector recovery remain unchanged.

See [PICPPS handling after recovery](#54-picpps-handling-after-recovery).


### 8.4 Calibration effect on PICPPS and UTCPPS

`PICPPS` is derived directly from the OCXO 10 MHz, so anything that deliberately moves the OCXO frequency also changes PICPPS and UTCPPS timing.

This matters during both hardware calibration procedures:

- **CT** deliberately applies several different PWM values to measure the OCXO tuning gain. The OCXO is therefore intentionally moved away from its normal 10 MHz operating point during parts of the procedure.
- **LC** deliberately applies a small frequency offset so that PICPPS phase walks through the LTIC detector range. That controlled phase sweep is part of the measurement.

As a result, `PICPPS` continues to exist during calibration, but its period and/or phase relative to UTC are deliberately being disturbed by the calibration procedure.

The current hardware passes PICPPS through the output gate as UTCPPS. Therefore the **front-panel `UTCPPS` output must not be treated as a valid UTC timing output while CT or LC is running**.

The PICPPS path from picDIV to LTIC must remain active, especially during LC, because the calibration itself depends on that PPS relationship.

## 9. UBX-TIM-TP sawtooth correction

A u-blox timing receiver calculates when the ideal PPS rising edge should occur from its satellite timing solution. GPSPPS, however, is generated by digital hardware driven by an internal clock, so the emitted edge must land on one of the available internal clock steps rather than at an arbitrary instant.

GPSPPS therefore lands slightly early or late relative to the internally calculated ideal epoch. The receiver reports this per-pulse quantization error in the UBX-TIM-TP message as `qErr`.

```text
            +-- calculated ideal PPS
            v
 +-------+  |    +-------+       +
 |       |  |    |       |       |  receiver internal clock
 |       |  |    |       |       |
 +       +-------+       +-------+
            |    ^
            |    +-- GPSPPS
            |    |
            |qErr|
```

A value such as:

```text
qErr:-7.0ns
```

means the receiver is reporting the offset of the GPSPPS rising edge relative to its calculated ideal PPS rising edge.

The receiver supplies qErr in picoseconds. The firmware converts it to nanoseconds and associates it with the matching PPS/LTIC sample.

### 9.1 Sawtooth correction

The raw LTIC phase is measured relative to the **GPSPPS rising edge**. With sawtooth correction enabled, the firmware corrects that measurement using qErr:

```text
raw LTIC phase = LC_convert(Vphase)
dph            = raw LTIC phase - qErr
```

`qErr` is signed, so subtracting a negative qErr increases `dph`, while subtracting a positive qErr decreases it.

The result, `dph`, is the corrected instantaneous phase measurement for that second.

### 9.2 Pulse pairing

Pairing matters.

The current fork latches the qErr that belongs to the same GPSPPS pulse as the LTIC Vphase measurement. Display and control consumers use that latched value rather than asking for whichever TIM-TP value happens to be newest when they later run.

This prevents phase(N) from being corrected with qErr(N+1), which can make the correction worse rather than better when successive qErr values are not strongly correlated.

### 9.3 Missing or stale qErr

The GPSDO does not require qErr in order to operate.

If `SAW=1` but no correctly paired valid qErr is available for a particular GPSPPS pulse, the firmware uses the uncorrected LTIC phase for that sample. A stale qErr is not applied indefinitely.

Without qErr correction, frequency discipline and LTIC phase measurement still work, but GPSPPS quantization error remains in the short-term phase measurement.

### 9.4 `dph` versus `phase`

`dph` and `phase` describe the same timing relationship at different stages of processing:

```text
dph   = corrected phase measured this second
phase = algorithm's filtered or estimated view of phase over time
```

`dph` is the accepted LTIC result relative to the calibrated zero after LC conversion and, when available and enabled, qErr correction. It can move visibly from one second to the next because it still contains ordinary measurement noise and short-term timing variation. `LTIC:held` marks a reused measurement rather than a new sample.

This diagnostic is available with valid LTIC calibration even in Algorithm 0, which does not consume phase for control and has no algorithm phase estimate.

`phase` is maintained by the selected discipline algorithm. It normally moves more smoothly because the algorithm combines the current measurement with prior state according to its own filtering or estimation method. It is not necessarily a fixed-length average of `dph`.

### 9.5 SAW setting

The current fork normally runs with sawtooth correction enabled:

```text
SAW=1
```

`SAW=0` disables qErr correction in the normal phase path and in LC calibration. It is mainly useful for diagnostics or corrected-versus-uncorrected comparison. See [LC execution model](#1025-lc-execution-model) for the calibration-specific use of paired qErr.

The human report may show `HDOP:TIME` when a timing-capable receiver is operating in **fixed-position timing mode**: the receiver uses a surveyed/fixed position for timing instead of continuously solving a moving navigation position. Machine telemetry retains a numeric HDOP field.

## 10. Hardware calibration

The current fork uses two authoritative hardware calibration procedures:

- `CT` — OCXO control-path calibration
- `LC` — LTIC detector calibration

Calibration is a prerequisite for the discipline algorithms that depend on it.

### 10.1 CT — OCXO control calibration

CT measures the tuning response of the OCXO/control path.

The key result is the plant slope:

```text
K = Hz per 16-bit control LSB
```

This tells the firmware how strongly the oscillator frequency responds to a change in the **16-bit PWM control value**.

The calibration also establishes the usable operating point required by the discipline algorithms.

The measured plant slope `K` is stored in the flash-ring hardware-calibration record:

```text
REC_HW_CAL
```

The centred operating PWM established by CT is stored separately as live state in:

```text
REC_LIVE
```

This keeps measured hardware calibration separate from ordinary user settings and from the current live operating point.

#### 10.1.1 Why CT comes first

LC deliberately changes the control output while observing the detector ramp. To choose sensible steering during that procedure it needs to know the OCXO control slope.

Therefore:

```text
CT -> LC
```

is the required calibration order on an uncalibrated unit.

#### 10.1.2 Automatic CT policy

If no valid CT calibration exists, the firmware starts CT automatically once:

- warm-up has completed; and
- GPS is usable; and
- a recent PPS is usable.

If CT fails, the failure reason is emitted as a `LOG1 ... [CAL] ...` error event and no valid `K` is established.

Because CT calibration is a prerequisite for every supported discipline path, the unit remains in the `CALIBRATION` control state but is no longer actively calibrating. The operator-facing status identifies the missing prerequisite explicitly:

```text
Control: CT calibration required
```

Normal disciplined control is not allowed until CT succeeds.

### 10.2 LC — LTIC detector calibration

LC characterises the detector that maps phase difference to Vphase. When both measurement paths are enabled, the same controlled phase sweep also supplies synchronized digital TIC samples. There is no second sweep.

The measurement paths and calibration models remain separate:

| | LTIC | Digital TIC |
|---|---|---|
| Calibration input | Vphase and verified sweep rate | Synchronized raw Vphase and raw digital delay |
| Calibration result | LRV, LNV, LRN, polarity and optional RC timing model | Measured PICPPS and UTCPPS delays at the final LRV |
| Validation | Existing analog LC guards | Independent digital fit guards for each signal |
| Persistence | LTIC calibration block | Optional digital calibration block associated with the same LRV |
| Calibration readout | `LL` | `PPL` |

`LC` and `LC R` share the sweep and acquisition. A digital fit failure does not invalidate a passing LTIC calibration. Digital results are accepted only after analog LC has established a valid LRV. `PPD` remains the independent live digital measurement command, not a calibration readout.

The stored LTIC calibration model contains:

```text
ns_per_volt
reference_voltage_v
range_ns
polarity
```

#### 10.2.1 `ns_per_volt`

`Vphase` is a voltage, but the control loop needs a phase error in nanoseconds. LC normally estimates `ns_per_volt` from the local slope of the RC detector response around the chosen operating point. The fit uses samples within ±0.20 V of the anchor and the verified phase sweep rate. It requires at least five samples, including at least two on each side and coverage extending at least 0.05 V on both sides. A valid local slope is required to save calibration; a whole-ramp average may be reported for diagnostics but is not saved as a replacement.

For example, with `1000 ns/V`, a 1 mV change near the operating point represents approximately 1 ns of phase change. Because the RC response is exponential, the same scale factor is not equally accurate across the full ramp.

#### 10.2.2 `reference_voltage_v`

`reference_voltage_v` (CLI: `LRV`, LTIC Reference Voltage) is the calibrated detector voltage relative to which raw phase deviations are measured before qErr correction. It is not zero volts, necessarily mid-ADC, or a voltage at which GPSPPS and PICPPS edges coincide. The detector measures on either side of this reference. The former `LZO` command remains a compatibility alias; `LL` reports `LRV`. The existing LTIC fields retain their layout in the expanded hardware-calibration record (see [Flash storage](#16-flash-storage)).

LC fits the exponential charging response `V = Vsat * (1 - exp(-t/tau))`, where `t` is the detector charging interval and `tau` its time constant. The preferred anchor is the voltage at `t = tau`:

```text
anchor = Vsat * (1 - 1/e) = 0.63212 * Vsat
```

This model-derived anchor is used for the first calibration and when `LC R` explicitly requests a new anchor. Ordinary `LC` instead retains the previously valid `reference_voltage_v` and fits the local sensitivity at that same voltage. Both the accepted-only and expanded fits must use the retained voltage when recalibrating. If the selected operating point or local slope cannot be validated, LC fails without overwriting the previous valid calibration. No midpoint fallback is saved.

The anchor is persisted in the shared hardware-calibration record. The retained anchor avoids moving the phase-control target between calibrations. Its corresponding detector charging interval is not zero, and it does not independently establish absolute PPS edge coincidence. On the tested hardware, a phase-locked UTCPPS offset of approximately 1.2 µs relative to GPSPPS was observed. This is a board-specific observation, not an absolute UTC timing specification. Automatic GPSPPS offset uses the independently measured UTCPPS delay, not the analog RC model; manual offset is available via `PPT`.

**Digital PPS timing fit during LC.** When both `GPSDO_LTIC` and `GPSDO_PPS_CAPTURE` are compiled in, the existing sweep collects the accepted raw voltage and matching raw TIM3 delays, independent of telemetry settings and qErr availability. The acquisition sequence and voltage must match the analog LC sample; snapshots older than 1.5 s, repeats, held or railed readings, and unavailable output pairs are excluded. The digital trace is separate from the analog fit and is collected before the 2 mV voltage deduplication, without admitting the analog expanded fit's bend-rejected samples. Storage is bounded to one compact sample per sweep iteration.

After analog LC passes its existing guards, PICPPS and UTCPPS are fitted independently by local least squares in the ±0.10 V window around the final LRV. The fit requires at least 12 samples, at least four on each side and a bracket reaching at least 0.05 V on each side; no extrapolation is accepted. The fitted slope must have the sign implied by the measured sweep polarity (increasing OCXO frequency advances PICPPS and UTCPPS) and agree in magnitude with LC sensitivity within 20%. RMS and peak residual limits are two and four timer ticks respectively. A changed timer clock or a failed guard makes that fit unavailable; these are initial diagnostic quality criteria, not board-specific delay constants. The fit intercept at LRV is the measured delay of PICPPS or UTCPPS relative to GPSPPS. qErr is not subtracted: the raw voltage and raw PICPPS delay share the same GPSPPS reference. The raw UTCPPS delay shares that reference too, but additionally includes gate and signal-path delay. The output delay is not an independent UTC calibration.

The calibration log reports the PICPPS and UTCPPS intercepts, fitted sensitivity, residual RMS and local sample count (or a reason for rejection). The existing analog result and RC timing model are unchanged. The digital block stores the final LRV, each passing delay in ns, and an independent validity flag for each signal; the fit sensitivity and quality diagnostics remain in the calibration log.

**Digital calibration lifecycle:**

- A passing analog LC replaces both digital results at its final LRV. A missing or failed digital fit is marked unavailable, even if an earlier fit passed at the same LRV. LC without digital capture also clears the digital results.
- A failed analog LC preserves the previous valid LTIC and associated digital calibration. CT alone does not invalidate either LC model.
- Changing LNV, LRV, LRN or LPOL manually invalidates digital calibration in RAM, as it does the RC timing model. LNV/LRV edits remain RAM-only until a later hardware-calibration save; LRN/LPOL request a save. Setting an unchanged value does not invalidate calibration. Manual writes (including the legacy LZO alias) are blocked from the time CT or LC is requested until result saving or failure recovery finishes. Read-only queries remain available; automatic calibration waits for any already-started manual LTIC write to complete.
- Boot accepts older version 3 hardware-calibration records without digital results. In version 4, missing, nonfinite, out-of-range or mismatched-LRV digital data is unavailable without invalidating valid analog calibration. Factory reset removes both models.
- `PPL` lists the active digital delays at LRV and indicates whether they were saved or are available only in RAM. The startup CONFIG log separately reports restored digital calibration. A missing UTCPPS result triggers automatic LC on an otherwise calibrated unit when AUTO, phase discipline, digital capture and compatible receiver support are available.

Both models are committed in one CRC-protected flash record to avoid combining a newly saved LRV with older digital delays after an interrupted write. The stored UTCPPS measurement is used for automatic PPS timing compensation, but no output gate change or digital control-loop feedback is introduced. The timer epoch/interrupt-latency limitations described in the digital capture section still apply.

#### 10.2.3 `range_ns`

`range_ns` is the calibrated phase span that the LTIC detector can represent usefully.

It tells the firmware how much phase movement fits inside the detector's usable voltage ramp. Readings outside the calibrated detector region can then be treated as railed, wrapped or otherwise unsuitable for normal phase control.

#### 10.2.4 `polarity`

`polarity` tells the firmware which direction of `Vphase` movement corresponds to positive phase movement.

Depending on detector wiring, increasing `Vphase` may mean increasing phase or decreasing phase. LC measures that direction and stores it as `+1` or `-1`, so the voltage-to-phase conversion has the correct sign.

**Optional detector timing model.** A passing LC also retains the fitted saturation voltage (`vsat`), RC time constant (`tau_ns`) and corresponding operating-point charging interval (`timing_offset_ns`). With the selected fit coefficient `B` (per second) and validated sweep rate (ns/s):

```text
tau_ns = abs(phase_rate / B)
timing_offset_ns = -tau_ns * ln(1 - reference_voltage_v / vsat)
```

This uses the actual retained anchor, not an assumed 63.212% of the current fitted saturation voltage. The timing model must be finite, physically valid and agree with the measured local sensitivity within the existing 15% consistency threshold. If it does not, the normal LC result may still be valid, but the timing model is unavailable. Failed LC attempts preserve the previous calibration and its timing model. Changing `LNV`, `LRV`, `LRN` or `LPOL` manually invalidates the timing model until another successful LC supplies consistent timing data.

`LL` and the startup configuration log show the timing data when available. The calculated interval is not a measurement of every hardware propagation delay and is not an absolute UTC timing correction. The RC timing model is not used as the automatic PPS correction; only the separately validated measured UTCPPS delay is used.

#### 10.2.5 LC execution model

LC is adaptive rather than a single fixed-duration delay.

Its phases include detector-rate measurement, controlled steering, waiting for the ramp to reach a useful region, transit observation and model validation.

**Sweep-rate validation.** The preliminary frequency average is used to steer the PWM and establish a useful sweep; it is not sufficient to calibrate the detector. LC collects cumulative counter deviations against the PPS count throughout the transit. The trace must have coherent endpoints, at least 95% observation coverage, no observation gap greater than three PPS intervals, and a PPS span consistent with the measured transit. Linear regression of cumulative count deviation versus PPS index reduces the effect of the 100 ns counter resolution. Additional regression checks include residuals, sign and agreement with the endpoint rate and first/second-half rates. If regression is unsuitable but the endpoint measurement is validated, LC can use that endpoint rate; otherwise it fails without saving.

**Sample quality.** The primary fit uses fresh, valid detector estimates and excludes held, fallback and repeated PPS readings. The existing voltage-change deduplication remains. LC checks the observed ramp span and 10–90% transit, including whether the initial 10% crossing is properly bracketed.

**Sawtooth correction in LC.** The logarithmic fit still searches for `Vsat` and fits `-ln(1 - V/Vsat)` against the sweep time. With SAW enabled and at least 90% of the primary samples having fresh, paired qErr, the corrected fit uses the effective time

```text
t_corrected = t + qErr_ns / signed_raw_phase_rate_ns_per_s
```

The rate magnitude comes from the verified counter measurement; its sign follows the observed voltage sweep direction (positive for rising, negative for falling). This follows the existing convention `dph = raw_phase - qErr`. The corrected and uncorrected candidates are compared on the same paired subset in the original voltage domain. The corrected fit is selected only when valid and no worse in voltage RMS; otherwise the uncorrected fit remains available. The final sensitivity is still the measured local slope, not the derivative of a new voltage-domain regression.

**Expanded fit.** LC first establishes a valid accepted-only fit. Eligible bend-rejected estimates may be added in a second candidate fit if they are fresh, timed, synchronized, within ADC limits, and pass the normal one-step voltage-jump bound. The expanded fit must agree with the accepted-only fit in sensitivity, saturation voltage, time constant, transit range and voltage residuals, with adequate local coverage and consistent sawtooth handling. Key relative limits are 5% for sensitivity and fitted time constant, 3% for saturation voltage and 10% for range; the expanded fit must also satisfy the local/model consistency and residual guards. If any check fails, LC keeps the accepted-only fit. These recovered estimates are calibration-only and do not bypass the normal discipline measurement rejection logic.

The log identifies the selected rate source, sample counts, sawtooth comparison, selected sample population, voltage RMS, anchor and final local slope. The measured fit residual is a quality indicator, not an absolute phase-accuracy specification. A local/model sensitivity discrepancy greater than 15% produces a warning; the warning alone does not change the selected sensitivity.

For this reason, the LC countdown shown in telemetry is the time remaining in the **current LC phase**, not a guaranteed total ETA.

Typical total LC time is several minutes.

Start, results, warnings and errors are emitted through:

```text
LOG1 ... [CAL] ...
```

Live changing progress belongs in the normal 1 Hz telemetry rather than in repeated LOG1 events.

#### 10.2.6 LC validity and failure policy

Algorithms 11–13 require a valid LTIC calibration.

If LC fails and **no valid LTIC calibration existed before the attempt**:

- the failure reason is emitted as a `LOG1 ... [CAL] ...` error event;
- phase algorithms 11–13 are unavailable for that boot;
- the runtime control path falls back to Algorithm 0;
- the saved algorithm selection is not silently overwritten.

After that fallback, LC is no longer a blocking prerequisite for the **currently active** frequency-only algorithm, so the control state can proceed toward `WAIT_FREQ` / `DISCIPLINE`. A successful LC is still required before algorithms 11–13 can be selected again.

If a manual LC recalibration fails while a valid LTIC calibration already exists:

- the failure reason is logged;
- the previous runtime calibration is restored;
- the previously valid saved calibration is left untouched;
- the current phase algorithm can continue using the previous calibration;
- the failure does not force Algorithm 0 solely because the re-run failed.

This distinction is important: a failed attempt to improve calibration must not destroy a known-good calibration.

#### 10.2.7 Stored calibration validity versus runtime LTIC health

A valid `REC_HW_CAL` LTIC record proves that a previously measured detector calibration is structurally valid. It does **not** by itself prove that the LTIC hardware is healthy at this moment.

The runtime phase path already rejects or degrades safely around several temporary problems, including railed/out-of-range detector readings and refused edge-fit bursts. Phase lock is not allowed to remain qualified when valid phase is unavailable, and the phase algorithms contain frequency-led recovery behavior for temporary detector loss.

A persistent hardware fault is different. Examples include a disconnected LTIC path, a failed ADC path, or a detector stuck at a plausible-looking voltage. The current firmware does not yet have a complete runtime health policy that converts every such condition into a declared LTIC hardware failure and automatically abandons phase control.

That broader runtime-health / automatic-fallback policy remains separate from calibration validity and is tracked as future work.

## 11. Control states

A **control state** describes the unit's current operating state or missing prerequisite. The unit has one operator-facing control state at a time. The current state is also shown on the display in short form; each state definition below gives the corresponding short display label.

### 11.1 `WARMUP`

`WARMUP` remains active until either:

- the OCXO reaches the configured warm-up temperature threshold; or
- the configured maximum warm-up time expires.

When either condition is met, warm-up is considered complete.

Short display label: `WARMUP`

### 11.2 `WAIT_GPS`

No usable GPS fix/reference is currently available.

This normally means the receiver has not yet established a usable fix after power-up or reboot. It can also indicate that the GPS antenna is not connected, the antenna or receiver is faulty, or reception is too poor to obtain a usable fix.

Short display label: `WGPS`

### 11.3 `WAIT_PPS`

The GPS receiver has a usable fix, but the unit has not yet accepted a recent GPSPPS edge as usable.

Typical causes are:

- the first PPS after acquisition has not arrived yet;
- the receiver is not producing its timepulse;
- the PPS wiring/input path is not reaching the MCU.

Short display label: `WPPS`

### 11.4 `CALIBRATION`

`CALIBRATION` means the hardware calibration required by the selected discipline algorithm is missing or is currently being performed.

CT calibration is required by all supported discipline algorithms. LC calibration is additionally required by the LTIC phase algorithms 11-13. If the required calibration is already valid, this state is skipped.

While calibration is running, telemetry shows the active procedure and its progress. If a required calibration is unavailable, the log status reports that requirement, for example `Control: CT calibration required` or `Control: LC calibration required`; the `[CAL]` log contains the detailed result or failure reason.

If LC calibration fails and the unit falls back to Algorithm 0, LC is no longer required because Algorithm 0 does not use the LTIC phase detector.

Short display label: `CALIB`

### 11.5 `WAIT_FREQ`

`WAIT_FREQ` means the unit is building the **fresh 100-second frequency average** required before entering or returning to `DISCIPLINE`.

The average must represent the current operating conditions. Measurements from warm-up, calibration, or an earlier reference condition are therefore discarded before the fresh average is built.

The state ends when the fresh 100-second frequency average is complete (`full100` becomes true). Starting from empty averaging data requires 100 accepted PPS/frequency samples, or about 100 seconds at 1 PPS. If valid samples have already accumulated — for example during the 10-second PPS recovery check — the displayed remaining time is shorter.

Human telemetry shows:

```text
Control: waiting for frequency average (<n>s)
```

Short display label: `WFREQ`

### 11.6 `HOLDOVER`

`HOLDOVER` is used after the unit has switched to `DISCIPLINE` and the established GPS/PPS reference is subsequently lost, or when manual holdover is requested.

While `HOLDOVER` is active, the discipline loop stops updating PWM; steering of the OCXO is therefore frozen, so missing or invalid GPS measurements cannot steer the oscillator.

During automatic holdover, the unit also monitors the GPS/PPS reference for recovery. Once the returning reference passes the recovery qualification, automatic holdover ends and the unit proceeds to `WAIT_FREQ` before returning to `DISCIPLINE`. Exiting manual holdover does not itself force a fresh frequency average; the unit can return directly to `DISCIPLINE` if its other prerequisites are still satisfied.

Short display labels: `MHOLD` for manual holdover, `AHOLD` for automatic holdover.

### 11.7 `DISCIPLINE`

`DISCIPLINE` means all prerequisites for running the selected discipline algorithm are satisfied:

- warm-up is complete;
- the required GPS/PPS reference is available;
- required hardware calibration is valid for the active algorithm;
- the fresh 100-second frequency average is available.

The selected discipline algorithm is allowed to steer the OCXO. `DISCIPLINE` does **not** mean the oscillator is already locked; lock state is described separately in [Lock states](#13-lock-states).

Short display label: `D-ACQ`, `D-FLCK`, or `D-PLCK`, according to the current lock state.

## 12. Control-state flows

### 12.1 Startup flow

The normal startup sequence is ordered by prerequisite:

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

A state is skipped when its prerequisite is already satisfied. For example, valid stored calibration skips `CALIBRATION`; if GPS and PPS are already usable when warm-up completes, `WAIT_GPS` and `WAIT_PPS` are skipped. GPS acquisition and PPS monitoring may continue in background tasks while another control state is displayed, but they are not additional simultaneous control states.

### 12.2 Automatic holdover recovery flow

Once the unit switches to `DISCIPLINE` state, qualified loss of the established GPS/PPS reference follows the runtime recovery path:

```text
DISCIPLINE
    |
    | established GPS/PPS reference lost
    v
HOLDOVER
    |
    | GPS/PPS recovery qualified
    v
WAIT_FREQ
    |
    v
DISCIPLINE
```

The control-state flow is the same for all supported algorithms. The handling of `PICPPS` differs: Algorithms 11-13 preserve it on reference recovery, while Algorithm 0 qualifies frequency before one delayed re-arm. See [PICPPS handling after recovery](#54-picpps-handling-after-recovery).

If the reference disappears before the unit has ever reached `DISCIPLINE`, the unit remains in or returns to the appropriate startup waiting state rather than entering automatic holdover.

Before the unit has reached `DISCIPLINE`, loss or absence of the reference is represented by `WAIT_GPS` or `WAIT_PPS` as appropriate. After `DISCIPLINE` has been reached, qualified loss of the established reference is represented by `HOLDOVER`.

### 12.3 Manual holdover flow

Manual holdover can be entered while the GPS/PPS reference is still usable. Leaving manual holdover does not by itself invalidate the existing frequency average, so the unit can return directly to `DISCIPLINE` when the other prerequisites remain satisfied:

```text
DISCIPLINE
    |
    | manual holdover requested
    v
HOLDOVER
    |
    | manual holdover released
    v
DISCIPLINE
```

If another prerequisite is no longer satisfied when manual holdover is released, the unit instead enters the corresponding waiting or calibration state.

## 13. Lock states

The lock state qualifies measured frequency and, for phase algorithms, phase relative to the calibrated LTIC target while the unit is in `DISCIPLINE`. It does not independently qualify absolute UTCPPS alignment. The classifier is evaluated once per display-task cycle independently of serial reporting or OLED output, using the existing reported LTIC phase measurement. Both outputs consume the same lock state.

Lock state is evaluated and reported only while the control state is `DISCIPLINE`. The three lock-state names and their short display labels are:

| Lock state | Short display label |
|---|---|
| `ACQ` | `D-ACQ` |
| `FLCK` | `D-FLCK` |
| `PLCK` | `D-PLCK` |

Not every algorithm can reach every lock state:

| Algorithm | `ACQ` | `FLCK` | `PLCK` |
|---|:---:|:---:|:---:|
| 0 — frequency-only | yes | yes | **no** |
| 11 — LTIC-Lars | yes | yes | yes |
| 12 — multi-level accumulator | yes | yes | yes |
| 13 — Kalman | yes | yes | yes |

Algorithm 0 has no phase input, so it can qualify frequency lock but can never qualify phase lock. With Algorithm 0 selected, `D-PLCK` is therefore never reported.

Outside `DISCIPLINE`, the lock classifier is reset to `ACQ`, its qualification timers are cleared, and the display shows the short label of the current control state instead.

A change in lock state does not by itself leave `DISCIPLINE`: the lock state can fall from `PLCK` to `FLCK` or to `ACQ` while the discipline algorithm continues working. The control state changes only when a higher-level requirement changes.

### 13.1 ACQ -> FLCK

Frequency lock is entered when the absolute 100-second frequency error remains at or below **0.02 Hz continuously for 30 seconds**.

### 13.2 FLCK -> ACQ

Frequency lock is lost when the absolute 100-second frequency error remains above **0.03 Hz continuously for 5 seconds**.

### 13.3 FLCK -> PLCK

For Algorithms 11-13, phase lock is entered when the **absolute measured LTIC phase error (`dph`, with paired qErr correction when enabled and valid)** remains at or below **100 ns continuously for 30 seconds**.

The 100 ns threshold applies to the error relative to the LTIC target, not to absolute UTC. See [Example: phase lock versus absolute PPS timing](#example-phase-lock-versus-absolute-pps-timing).

Algorithm 0 never enters `PLCK`; `FLCK` is its highest possible lock state.

### 13.4 PLCK -> FLCK

Phase lock falls back to frequency lock when the **absolute measured LTIC phase error (`dph`, with paired qErr correction when enabled and valid)** remains above **150 ns**, or valid corrected phase remains unavailable, for **5 seconds**.

The frequency-loss rule has priority, so sustained frequency loss can return the unit directly from `PLCK` to `ACQ`.

## 14. Discipline algorithms

Each discipline algorithm publishes its own **algorithm internal state** in telemetry as `state=...`. This describes the algorithm's own control progress or current internal action. It is separate from the unit-wide `ACQ` / `FLCK` / `PLCK` lock state defined in §13.

Throughout this section, **state** means this algorithm internal state unless the text explicitly says **lock state**.

The normal control lifecycle prevents a discipline algorithm from taking control until its required calibration is valid. Algorithms 11-13 nevertheless retain named **defensive internal states** for invariant failures that should not occur during normal operation. If one appears, the algorithm holds the existing PWM rather than steering from invalid prerequisites:

| Defensive state | Meaning |
|---|---|
| `NOCT` | Required CT plant calibration is unexpectedly invalid or unavailable. |
| `NOLC` | Required LTIC/LC detector calibration is unexpectedly invalid or unavailable. |
| `NOPL` | Required LTIC polarity is unexpectedly invalid or unset. |

These are diagnostic safety states, not normal acquisition or lock progression.

The four algorithms retained by this fork solve the same practical problem in different ways. They all steer the same OCXO through the same control-output path, but they differ in which measurements they trust, how long they average them, and how they decide when a correction is justified.

### 14.1 Algorithm 0 — frequency-only fallback

Algorithm 0 is the simple frequency-only controller and the safe fallback when LTIC phase control cannot be used.

It uses the GPS-referenced frequency averages and deliberately ignores LTIC phase. That makes it less capable than the phase algorithms, but also independent of LC calibration and of the phase-detector path. Its purpose in this fork is therefore practical rather than experimental: it keeps the OCXO close to 10 MHz when phase control is unavailable.

The controller runs slowly and conservatively. It looks first for a usable long average and applies progressively smaller PWM steps as the measured frequency approaches nominal. Coarser corrections are made from the shorter average; once the oscillator is already close, the longer average is used to make very small steps or to leave the PWM unchanged.

picDIV arming provides the initial `PICPPS` alignment to GPSPPS even in Algorithm 0. Because the algorithm has no phase input, it cannot actively correct subsequent phase drift. A unit can therefore be frequency-accurate under Algorithm 0 while having a substantial phase offset. Its unit-wide lock state is consequently capped at `FLCK`; it never reports `PLCK`.

Its role in this fork is deliberately conservative:

- keep frequency close to nominal;
- avoid steering from an invalid phase detector;
- provide a safe operating mode while LC calibration is missing or unavailable;
- provide a useful diagnostic separation between the frequency path and the LTIC phase path.

#### 14.1.1 Algorithm 0 states

| State | Meaning |
|---|---|
| `___` | No correction decision is available for this update, for example because the required averaging window is not yet usable. |
| `c+` / `c-` | Coarse PWM step up/down from the shorter frequency average. |
| `f+` / `f-` | Fine PWM step up/down as the measured frequency gets closer to nominal. |
| `vf+` / `vf-` | Very small PWM step up/down using the long average. |
| `uf+` / `uf-` | Smallest PWM step up/down using the long average. |
| `hit` | The long frequency average is close enough that Algorithm 0 makes no PWM correction. |

The `+` and `-` signs describe the direction of the PWM correction, not the sign of the measured frequency error.

### 14.2 Algorithm 11 — LTIC-Lars

Algorithm 11 is the default discipline algorithm in this fork.

It is based on the continuous proportional-integral control loop originally written by Lars Walenius. In normal operation it combines two useful views of the oscillator: frequency tells the controller whether the OCXO is fundamentally running fast or slow, while LTIC phase tells it how PICPPS is positioned relative to GPSPPS.

During acquisition, frequency information can lead the control action while the phase relationship is not yet trustworthy. Once the LTIC detector is usable, Algorithm 11 moves into its phase-control path and uses a filtered phase estimate rather than reacting directly to every raw sample. This keeps short-term detector noise from becoming unnecessary PWM movement.

The PI loop is continuous rather than a sequence of large discrete operating modes. The integrator carries the established OCXO operating point, while the proportional term reacts to the current filtered phase error. The fork also makes these handoffs bumpless: when Algorithm 11 first takes control, and when it changes between its existing frequency-assist and phase-control paths, the internal control state is initialized so the first computed output equals the PWM already applied to the OCXO. Lars' PI equations, gains, filtering, thresholds, branch selection and lock logic remain unchanged.

Algorithm 11 has its own **algorithm internal state** progression. These states describe the progress and current action of Algorithm 11 itself and must not be confused with the unit-wide `ACQ` / `FLCK` / `PLCK` lock state from §13.

#### 14.2.1 Algorithm 11 states

| State | Meaning |
|---|---|
| `ACQ` | The phase relationship is not yet usable for normal phase control, or the algorithm is still acquiring it. |
| `PLL` | LTIC phase is usable and the continuous PI loop is actively converging, but Algorithm 11's own internal lock criterion has not yet been satisfied. |
| `LOCK` | Algorithm 11's own internal lock criterion has been satisfied. |
| `ARM` | Transient state while picDIV is re-armed to re-reference `PICPPS` after frequency has already become close enough. |

A missing or unset LTIC polarity is treated as acquisition rather than as a separate state; the operator log explains the missing prerequisite.

#### 14.2.2 Main parameters

The upstream-derived parameter family includes:

| Parameter | Meaning |
|---|---|
| `LG` | Loop gain; zero selects automatic gain derived from CT |
| `LD` | Damping |
| `LTC` | Loop time constant |
| `LFD` | Pre-filter divisor |
| `LTO` | Reserved upstream TIC offset parameter; not an exposed tuning command or used by the current Algorithm 11 loop |
| `LPL` | Phase lock limit |
| `LPF` | Lock qualification factor |
| `LTK` | Temperature feed-forward coefficient |
| `LTR` | Temperature reference |

The fork keeps the scientific/control implementation close to upstream. Exact command availability should always be checked with `H` on the running firmware because the CLI surface is intentionally selective.

#### 14.2.3 Automatic gain

With automatic gain selected, Algorithm 11 derives its scale from the CT plant calibration instead of relying on a board-specific hard-coded OCXO gain.

This is an important operating principle: CT measures how the installed OCXO responds to control movement, and Algorithm 11 scales its control action from that measured plant rather than assuming that every oscillator has the same EFC sensitivity.

### 14.3 Algorithm 12 — multi-level accumulator

Algorithm 12 is derived from Alan Cashin's Budget GPSDO multi-level accumulator.

Its central idea is that not every phase error deserves an immediate correction. Instead of choosing one fixed averaging time, Algorithm 12 keeps a hierarchy of accumulation levels. A persistent error survives into longer levels, where more samples have been averaged and the decision becomes less sensitive to detector noise. A large or clearly significant error can act at a lower level and therefore be corrected sooner.

In this fork the hierarchy works directly on LTIC phase. It does not invent a fine phase estimate from quantized one-second frequency counts. CT supplies the relationship between control movement and oscillator frequency, while LC supplies the calibrated detector scale.

When a correction is made, Algorithm 12 deliberately changes the oscillator frequency so phase moves back toward zero. For limit-driven corrections it then watches for the phase to cross zero and removes the deliberate slew at that crossing. This is why a `CORR` followed later by `ZC` is normal behavior rather than evidence of instability.

The algorithm also contains recovery behavior for conditions in which the detector is unavailable or appears not to respond to control. It can use measured frequency for a gentle pull-in, wait for the detector to become usable again, or re-arm picDIV if the observed phase is demonstrably not following the expected motion.

Warm handoffs are treated specially in this fork. When Algorithm 12 takes over from an already locked Algorithm 11 or 13, it keeps the valid running picDIV reference instead of re-arming it simply because the selected algorithm changed. This avoids manufacturing a new phase landing and the large correction that could follow from it. Cold-start and genuine rail/stall recovery behavior remain unchanged.

#### 14.3.1 Algorithm 12 states

| State | Meaning |
|---|---|
| `WAIT` | Waiting for sufficient frequency data before normal control can proceed. |
| `NOPL` | LTIC polarity is not configured; the algorithm holds PWM rather than guessing the control direction. |
| `SYNC` | Short settling period after picDIV has been armed or re-armed. |
| `FLL` | LTIC phase is unavailable and measured frequency is being used for a gentle pull-in toward the detector's usable region. |
| `NOPH` | LTIC phase is unavailable and no phase-based correction is being made. |
| `ACQ` | Valid phase is available and the algorithm is operating, but its own lock criterion has not yet been satisfied. |
| `LOCK` | Algorithm 12's own internal lock criterion is satisfied. |
| `CORR` | A multi-level correction has just been applied. |
| `ZC` | The deliberate slew from an earlier correction is being cancelled at the phase zero crossing. |
| `STAL` | Phase is not responding to an expected correction; picDIV is re-armed and the hierarchy is reset. |

`CORR` and `ZC` are normal one-cycle control actions. They do not mean that the unit-wide lock state has necessarily been lost.

#### 14.3.2 Important design points

- LTIC phase is required for normal phase control.
- picDIV must be synchronised so the detector is usable.
- CT provides the control scale.
- per-level limits determine when accumulated error becomes significant enough to act.
- the hierarchy chooses its own effective averaging time rather than using one fixed loop time constant.
- algorithm-private configuration has its own persistent record.
- measured detector/board characteristics are retained across algorithm switches where they describe hardware rather than session state.
- the upstream tree logic and mathematical behavior are preserved closely where adopted.

### 14.4 Algorithm 13 — Kalman controller

Algorithm 13 uses a three-state Kalman estimator for phase, frequency and oscillator aging/drift.

The practical difference from Algorithms 11 and 12 is that Algorithm 13 maintains an explicit model of the oscillator between measurements. Each second it predicts where phase and frequency should have moved, compares that prediction with the new LTIC measurement, and combines the two according to their estimated uncertainty.

That means the newest detector sample is not automatically treated as truth. If the detector is noisy, the model carries more weight; if the estimator is uncertain and the measurement is credible, the measurement carries more weight. The result is a continuously updated estimate of the oscillator rather than a controller driven directly by one raw point or one fixed averaging window.

The innovation gate protects the estimator from individual measurements that disagree implausibly with the predicted state. A rejected sample does not by itself mean the controller has failed; it means the filter judged that particular reading less credible than its current model and uncertainty.

The filter also monitors whether the detector continues to behave consistently with measured frequency. If the phase path appears to have lost its physical reference, Algorithm 13 can re-arm picDIV and rebuild the measurement relationship.

Warm takeover is also handled explicitly in this fork. When Algorithm 13 takes control from an already locked Algorithm 11 or 12, the estimator is seeded from the current validated LTIC phase and the fresh 100-second frequency average, and the existing PWM is held for the seed cycle. This avoids the false frequency estimate that a cold Kalman prior can create when applied to an oscillator that was already disciplined.

Algorithm 13 therefore keeps the upstream estimator/control mathematics while giving it a better initial condition when the unit is already operating normally.

#### 14.4.1 Algorithm 13 states

| State | Meaning |
|---|---|
| `WAIT` | Waiting for the frequency information required to initialise or continue the estimator safely. |
| `NOPL` | LTIC polarity is not configured, so control is held. |
| `NOPH` | No usable LTIC phase measurement is available for this update. |
| `REJ` | The current LTIC measurement was rejected by the innovation gate as inconsistent with the predicted state and uncertainty. |
| `KAL` | Normal Kalman estimation/control is active and still converging. |
| `LOCK` | Algorithm 13's own internal lock criterion is satisfied. |
| `ARM` | picDIV is being re-armed because the detector relationship is no longer behaving consistently with the oscillator model. |

A rejected reading can occur while the estimator remains otherwise healthy. The algorithm internal state describes what Algorithm 13 did on that update; the unit-wide lock state in §13 independently describes the quality of the delivered outputs.

#### 14.4.2 Estimator behavior

The estimator tracks:

- phase;
- frequency;
- aging/drift.

The scalar LTIC phase measurement keeps the update computationally small on the STM32F4. Process-noise and measurement-noise terms describe how much the filter should expect the oscillator itself to wander and how noisy the detector is. The control time constants then determine how quickly the estimated state is allowed to move the OCXO.

The design goal is not to chase every detector sample. It is to use the detector, the measured frequency and the oscillator model together, while retaining an explicit estimate of how certain the filter is about its own state.


## 15. Control-output path

The discipline algorithm controls the OCXO by changing the PWM value generated by the STM32.

PWM, or **pulse-width modulation**, is a digital signal that switches rapidly between ON and OFF. The switching frequency stays constant, while the firmware changes how long the signal remains ON during each cycle. This ON-time is called the **duty cycle**.

The PWM used for the OCXO control output runs at approximately **12.2 kHz**, which means the signal completes about 12,200 ON/OFF cycles every second. The control loop does not change this frequency. Instead, it changes the duty cycle.

The signal path is:

```text
discipline algorithm
      |
      v
PWM output
      |
      v
RC low-pass filter
      |
      v
OCXO control voltage
```

The PWM waveform is not used directly as the OCXO control voltage. It first passes through an RC low-pass filter.

The filter averages the rapid ON/OFF waveform into a nearly steady DC voltage. This voltage is the OCXO control voltage, or `Vctl`.

A higher PWM duty cycle produces a higher average voltage after the filter; a lower duty cycle produces a lower average voltage. Changing `Vctl` changes the OCXO frequency.

The CT calibration described earlier measures how strongly the installed OCXO responds to changes in this control value. The discipline algorithms use that calibration when deciding how large a correction to make.

### 15.1 Dithered PWM

One individual PWM period has a limited number of possible duty-cycle settings. In this configuration, each PWM period has **8192 possible steps**, corresponding to 13-bit PWM.

Sometimes the control loop needs a value that lies between two of those steps.

**Dithered PWM** achieves this by alternating between neighbouring PWM values over many PWM periods.

For example, suppose the required control level lies halfway between PWM values `1000` and `1001`. The firmware can use:

```text
1000, 1001, 1000, 1001, ...
```

The RC filter averages the sequence, so the resulting control voltage is approximately halfway between the voltages produced by `1000` and `1001`.

Other ratios give other fractional values. For example:

```text
1000, 1001, 1001, 1001, ...
```

spends one quarter of the time at `1000` and three quarters at `1001`, producing an average much closer to `1001`.

The important point is that the individual PWM periods still use whole PWM values. The extra resolution comes from the **average of many periods**.

This allows the firmware to obtain much finer effective control of `Vctl` than the 8192 individual PWM steps would provide on their own.

The firmware represents this finer control with a **24-bit control value**. The dither pattern converts the fractional part of that value into the appropriate mixture of neighbouring PWM duty cycles.

The pattern is transferred to TIM4 by DMA. DMA allows the hardware to replay the PWM sequence automatically without requiring the CPU to interrupt normal processing for every 12.2 kHz PWM cycle.


## 16. Flash storage

The STM32F411CE contains **512 KiB of internal flash memory**. This memory stores both the firmware and the configuration that must survive a power cycle.

Flash is divided into **sectors**. A sector is simply a block of flash memory that can be erased as one unit. The sectors are not all the same size.

The flash layout is:

| Sector | Size | Use in this project |
|---|---:|---|
| 0 | 16 KiB | Firmware |
| 1 | 16 KiB | Firmware |
| 2 | 16 KiB | Firmware |
| 3 | 16 KiB | Firmware |
| 4 | 64 KiB | Firmware |
| 5 | 128 KiB | Firmware |
| 6 | 128 KiB | Available for firmware growth |
| 7 | 128 KiB | Saved GPSDO configuration and learned data |

In simple terms:

```text
512 KiB internal flash
|
+-- sectors 0-5   firmware
|
+-- sector 6      available for firmware growth
|
+-- sector 7      settings, calibration and learned data
```

The firmware can occupy sectors 0–6 (`0x08000000`–`0x0805FFFF`, 384 KiB). Sector 7 (`0x08060000`–`0x0807FFFF`, 128 KiB) is reserved for persistent data.

`board_upload.maximum_size = 393216` in `platformio.ini` limits the linker to the first 384 KiB of flash. The linker map confirms this boundary. The limit prevents firmware overlap with sector 7, but does not protect it against a programmer's full-chip erase.

The firmware uses sector 7 as a circular list of small **512-byte records**. New records are added as settings or operating data change. Older records remain in flash until the sector eventually fills and is recycled.

The firmware manages the flash ring automatically. No manual initialization or configuration is required. On startup, valid saved data is restored. If sector 7 is blank, the firmware initializes the ring and uses defaults for missing settings.

### 16.1 What is stored

Different kinds of information are saved separately:

| Record | What it stores |
|---|---|
| `REC_SETTINGS` | General settings, selected discipline algorithm and PPT preferences |
| `REC_HW_CAL` | CT calibration, LTIC calibration and optional digital PPS timing calibration |
| `REC_LIVE` | Learned operating values and the last PWM value |
| `REC_AL11` | Algorithm 11 settings |
| `REC_AL12` | Algorithm 12 settings |
| `REC_AL13` | Algorithm 13 settings |

Keeping these records separate means that changing one type of information does not require rewriting everything else. The hardware-calibration payload is version 4 (52 bytes). It retains the existing 36-byte version 3 prefix and appends a 16-byte optional digital calibration block: validity flags, reserved bytes, LRV, PICPPS delay and UTCPPS delay.

The LTIC and digital models are separate in RAM and have independent validity and readout commands. They share one physical flash record so the associated LRV and delays are committed together, with no additional slot write per LC. The flash-ring format, record type and sector allocation are unchanged. Version 3 records are accepted and restore CT/LTIC/RC calibration with digital calibration unavailable; the next successful hardware-calibration save writes version 4. Older firmware that only understands version 3 cannot restore a version 4 payload, so downgrade after a new save may require recalibration.

Common settings version 107 appends the signed manual PPS offset and AUTO preference to the 72-byte version 106 prefix (80 bytes total). Version 106 is migrated in RAM with AUTO enabled and manual offset zero, preserving other settings; the next settings save writes version 107. A PPT change saves only its two preference fields, preserving other persisted groups. Older firmware that only accepts version 106 will not restore version 107 settings. Hardware calibration remains version 4 and its layout is unchanged. Factory reset restores AUTO enabled/manual zero and discards calibration; compatible receiver timing is set from zero until the new LC measurement is available.

### 16.2 Protecting saved data

Each saved record contains a CRC, which is used to check whether the data is still valid.

If the newest copy of a record is damaged or only partly written, for example because power was removed during a flash write, the firmware ignores it and can use an older valid copy instead.

### 16.3 What happens when sector 7 fills up

Sector 7 is written as a circular list of 512-byte records.

When there is no free record slot left, the firmware:

1. keeps the newest valid copy of each saved item in RAM;
2. erases sector 7;
3. creates a fresh empty flash ring;
4. writes the saved items back;
5. adds the new record that triggered the cleanup.

This allows sector 7 to be reused without losing the latest settings, calibration and learned values.

Because sector 7 must be erased as one complete block, there is a short period during this cleanup where a sudden power loss could interrupt the rebuild. Under normal operation this rollover happens only after the flash ring has filled.

### 16.4 Firmware updates and diagnostics

| Operation | Effect on saved GPSDO data |
|---|---|
| `pio run` | Builds locally; does not access device flash. |
| `pio run -t clean` | Removes local build files only. |
| `pio run -t upload` | Normal ST-Link or USB DFU programming preserves sector 7 if only the firmware sectors are erased. |
| Full-chip erase (mass erase) | Erases the firmware and all saved GPSDO data. |
| `CR YES` | Clears saved GPSDO data without erasing the firmware. |

For routine updates, do not select a full-chip erase in a programming tool (for example, **Full chip erase** in STM32CubeProgrammer). This applies to both ST-Link and USB DFU. The project has no dedicated PlatformIO erase target. USB DFU has not yet been tested on this fork.

Before destructive servicing, back up the flash with a suitable programmer. A full backup covers 512 KiB starting at `0x08000000` and includes sector 7.

`EW` reports flash-ring usage and erase cycles. To check persistence, save a setting using its documented save procedure, power-cycle the GPSDO and check that the setting was restored. This is an optional diagnostic test, not an installation step.


## 17. Factory reset

The command:

```text
CR YES
```

performs a factory reset.

It erases the saved GPSDO configuration in sector 7 and restarts the unit.

After the reset, the firmware starts with its built-in defaults. Saved settings, CT calibration, LC calibration, learned values and algorithm-specific settings are no longer available.

On the next startup, the unit therefore behaves like a newly configured board:

1. default settings are loaded;
2. missing CT calibration is detected;
3. CT calibration is started automatically;
4. LC calibration follows when required;
5. a fresh frequency average is built;
6. normal discipline starts once the required information is available.

A factory reset does **not** erase or replace the firmware itself. It only clears the saved configuration stored in sector 7.


## 18. LOG1 event logging

`LOG1` is used for important events that happen at a particular moment, such as:

- startup checks;
- configuration loading;
- calibration start and results;
- GPS reference changes;
- picDIV arm events;
- flash-storage events;
- warnings, errors and fallbacks.

A typical message looks like:

```text
LOG1 ts=- up_ms=4127 lvl=INFO [CONFIG] Settings restored.
```

The message has the following structure:

| Field | Meaning |
|---|---|
| `LOG1` | Identifies the line as an event log message |
| `ts` | UTC timestamp when available; `-` when valid time is not yet available |
| `up_ms` | Time since the STM32 started, in milliseconds |
| `lvl` | Severity: `INFO`, `WARN` or `ERROR` |
| `[subsys]` | Part of the firmware reporting the event, for example `[GPS]`, `[PICDIV]` or `[CONFIG]` |
| message | Human-readable description of what happened |

The main severity levels are:

- `INFO` — useful normal events;
- `WARN` — something unexpected happened, but the unit can continue;
- `ERROR` — an operation failed or requires attention.

INFO messages state what happened without unnecessary `PASS` or `OK` wording.

WARN and ERROR messages should make clear what went wrong and what the firmware does as a result.

Continuously changing values and normal 1 Hz operating progress are shown in telemetry instead of being written as repeated `LOG1` events.


## 19. Human-readable telemetry

The normal serial telemetry is intended to be easy to read while the unit is running.

It is printed once per second and is arranged as four lines:

| Line | Shows |
|---|---|
| 1 | Uptime, time, GPS status, satellite count and HDOP |
| 2 | Control state, lock state and algorithm information |
| 3 | PWM, `Vctl`, measured frequency and available frequency averages |
| 4 | Temperature, voltage, current and other sensor values |

A typical report therefore gives a quick view of:

- whether GPS is usable;
- what the control loop is doing;
- how the OCXO is being steered;
- whether the important hardware measurements look reasonable.

During warm-up, the frequency value is intentionally not shown because those measurements are not used for the fresh 100-second frequency average.

While the unit is in `WAIT_FREQ`, the telemetry shows that it is building this fresh 100-second average before discipline can begin.


## 20. Machine-readable telemetry

The machine-readable telemetry stream is intended for software, data logging and plotting.

Unlike the human-readable telemetry, its fields are kept in a predictable tab-delimited format so a program can read the same values continuously without having to interpret changing text.

Where practical, values remain numeric even when the human-readable report uses a friendlier label.

For example, the human-readable telemetry may show:

```text id="v9pp9j"
HDOP:TIME
```

when the GPS receiver is operating in timing mode, while the machine-readable stream keeps the numeric HDOP value.

The machine-readable stream is therefore the better choice for:

- PC logging;
- spreadsheets or plotting tools;
- automated monitoring;
- software that parses telemetry fields.


## 21. Serial interfaces

The firmware uses two serial connections.

### 21.1 USB serial

USB serial is the main connection for normal operation.

It is used for:

- the command-line interface;
- human-readable telemetry;
- machine-readable telemetry;
- `LOG1` event messages;
- calibration and diagnostic output.

The normal serial speed is **115200 baud**.

#### GPS tunnel

The GPS tunnel is available on the **USB serial port only**.

When tunnel mode is active, the firmware temporarily turns the USB connection into a transparent bridge between the PC and the GPS receiver:

```text id="5ma40s"
PC
 |
USB
 |
STM32
 |
GPS serial
 |
GPS receiver
```

Bytes received from the GPS receiver are sent directly to the PC over USB, and bytes received from the PC are passed directly to the GPS receiver.

This allows GPS configuration or diagnostic software on the PC to communicate with the receiver as if it were connected directly to the computer.

Normal USB telemetry is kept out of the tunnel while it is active so that it does not interfere with the GPS data stream.

The tunnel automatically closes after **300 seconds (5 minutes)**. It is therefore intended mainly for temporary receiver configuration, diagnostics and troubleshooting rather than permanent use.

The tunnel can also be started with a requested GPS UART baud rate. In that case the firmware switches the GPS-side serial port to that speed.

### 21.2 Serial2

The STM32 also provides a second hardware serial port, referred to as `Serial2`.

`Serial2` can be used for telemetry or other external serial equipment without using the main USB connection.

The two serial interfaces are separate, so USB can remain connected to a PC while `Serial2` is used by another device.


## 22. Firmware identification

The boot banner and `V` command report the firmware identity:

- **Release version** (for example `v1.08zz`) — identifies the fork release and its upstream baseline, not feature equivalence with upstream.
- **Compile timestamp** — records when the sketch was compiled. It may be older than the final firmware build if cached object files are reused.
- **Image CRC32** — calculated at boot from the running firmware image, excluding the persistent settings ring. It identifies the binary for diagnostic comparison, even when the timestamp has not changed. It is not a Git commit identifier or a cryptographic signature.

The fork no longer maintains a manual build counter. See [TUNER.md](TUNER.md) for PC tuner version matching.

## 23. OLED and alarm LED

The 128×64 OLED and the enclosure-visible red `ALARM` LED are the unit's local operator indicators.

The OLED is a character display with **16 characters × 8 rows**. After a short boot splash it alternates between a GPS-focused page and a sensor-focused page. Rows 0, 1 and 7 are common to both pages; rows 2–6 change with the page.

The built-in BlackPill LED is not treated as an enclosure/operator indicator.

### 23.1 Boot splash

For approximately 4.5 seconds after OLED initialization, the display shows a startup splash containing:

- a large `GPSDO` title;
- the firmware version;
- a decorative separator line;
- `jmnlabs zszs73` on row 6;
- `AI` on the final row.

After the splash, the normal eight-row operating display replaces it.

### 23.2 Common rows

Rows 0, 1 and 7 appear on both operating pages.

#### Row 0 — local time

Normal form:

```text
LMT:hh:mm:ss DAY
```

`LMT` is the local-time display derived from valid GPS UTC time plus the configured time offset. `DAY` is the three-letter day of week.

If valid GPS time is not available:

```text
LMT:--:--:-- ---
```

#### Row 1 — frequency or active startup/calibration activity

Under normal operation, row 1 shows the best available frequency value:

```text
F 9999999.9999Hz
```

The firmware uses the longest complete frequency average currently available:

| Available average | Display precision |
|---|---:|
| 10,000 s | 4 decimal places |
| 1,000 s | 3 decimal places |
| 100 s | 2 decimal places |
| 10 s | 1 decimal place |
| no completed average yet | current integer-Hz measurement |

If no frequency measurement is available, the row shows:

```text
F  no signal
```

During activities where a frequency number would be less useful, the same row becomes a progress/status line:

```text
F SVIN123s  5m
F WARMUP 118s
F  CAL  34s
```

The fields mean:

- `SVIN` — receiver survey-in is active; the first number is elapsed survey time in seconds and the value in metres is the receiver's current position-accuracy estimate;
- `WARMUP` — OCXO warm-up is active; the value is the remaining warm-up time in seconds;
- `CAL` — CT or LC calibration is active; the value is the current calibration countdown in seconds.

For LC, that countdown belongs to the current LC phase; it is not a prediction of total time until the complete LC procedure finishes.

#### Row 7 — algorithm phase and control/lock state

The bottom row is fixed at 16 characters. The phase field occupies the left side and the state begins at character 11.

Examples:

```text
1234567890123456
Ph:-1.2ns D-PLCK
Ph:+123ns D-FLCK
Ph:+1.2us D-ACQ
Ph:---ns  WGPS
```

`Ph` is the **signed stable phase estimate** displayed for the operator. It is intentionally different from the instantaneous LTIC phase sample `dph`, which can move noticeably from one one-second measurement to the next because it contains detector and GPS timing noise.

The sign describes the timing offset of the `PICPPS` edge relative to the calibrated phase target:

- positive `Ph` — `PICPPS` is later than the target;
- negative `Ph` — `PICPPS` is earlier than the target;
- zero — PICPPS is aligned with the calibrated phase target.

A negative phase value by itself does not mean that the OCXO is slow, and a positive value does not mean that it is fast. Frequency error is indicated by how phase changes over time, not by the sign of one stable phase offset.

The purpose of `Ph` is to show the slower underlying phase relationship rather than the second-to-second scatter. The exact processing depends on the active discipline algorithm: Algorithm 11 filters phase, Algorithm 12 averages the phase history it is currently using, and Algorithm 13 estimates phase with its Kalman model.

Its source is therefore:

| Algorithm | OLED `Ph` source |
|---|---|
| 0 | no phase value; `Ph:---ns` |
| 11 | Algorithm 11 filtered PI-loop phase |
| 12 | mean phase of the current multi-level accumulator history |
| 13 | Kalman phase estimate |

The sign is always shown when a phase value is available. To keep the state field fixed in position, the phase field uses compact units:

- below about 10 ns: signed value with one decimal place;
- below about 1000 ns: signed whole nanoseconds;
- from about 1000 ns upward: microseconds (`us`), with one decimal place only while it still fits;
- extremely large values that cannot fit the field are shown as signed `OVFus`.

`Ph:---ns` is shown outside `DISCIPLINE` or whenever the active algorithm does not provide a usable stable phase estimate.

The state field uses:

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
| `AHOLD` | automatic holdover after reference loss |
| `----` | no recognized control-state label is available |

The `D-` prefix makes unit-wide discipline lock states visibly distinct from top-level control states and from the active algorithm's own private internal state.

### 23.3 GPS page

The GPS page uses rows 2–6 for position, uptime and date.

When a valid position is available:

| Row | Example | Meaning |
|---|---|---|
| 2 | `La  48.xxx25` | latitude in decimal degrees |
| 3 | `Lo  11.xxx23` | longitude in decimal degrees |
| 4 | `Al  481m Sat: 9` | altitude in metres and satellites used/reported |
| 5 | `Up 000d 01:23:45` | MCU uptime in days and `hh:mm:ss` |
| 6 | `23/11/2026` | UTC calendar date |

Latitude and longitude are shown to five decimal places. Altitude is shown to whole metres.

If a valid position is not yet available, the position rows change to acquisition-oriented information:

```text
GPS: acquiring
Sat:  7
EN:23.4C 1013hPa
```

In that fallback:

- row 2 states that GPS position is still being acquired;
- row 3 shows the current satellite count;
- row 4 uses the otherwise-unused space to show enclosure temperature and pressure.

The uptime and UTC-date rows remain in their normal positions. If valid GPS date/time is unavailable, the date row shows:

```text
--/--/----
```

### 23.4 Sensor page

The sensor page uses rows 2–6 for enclosure, OCXO and GPS-quality information.

| Row | Example | Meaning |
|---|---|---|
| 2 | `EN:23.4C 1013hPa` | enclosure temperature and atmospheric pressure |
| 3 | `EN: 45.3%rH` | enclosure relative humidity |
| 4 | `OX:55.0C4.95V100` | OCXO temperature, OCXO supply voltage and OCXO current |
| 5 | `Sat: 9 HDOP:0.90` | satellite count and numeric HDOP |
| 6 | `UTC:12:34:56 Mon` | UTC time and three-letter UTC day of week |

The `EN` prefix denotes enclosure/environment measurements.

The `OX` prefix denotes OCXO measurements. Its three values are, in order:

1. temperature in °C;
2. supply voltage in V;
3. current in mA.

The current has no printed `mA` suffix because the complete row must fit in 16 characters.

`HDOP` is the receiver's horizontal dilution-of-precision value when the receiver is operating in a normal navigation mode.

When the receiver is operating in **fixed-position timing mode**, row 5 instead shows:

```text
Sat: 9 HDOP:TIME
```

`TIME` is a mode indication, not a numeric HDOP value.

If valid GPS UTC time is unavailable, row 6 shows:

```text
UTC:--:--:-- ---
```

### 23.5 Alarm LED

The enclosure red alarm LED is intentionally coarse:

| Indication | Meaning |
|---|---|
| Steady | Startup pending / no GPS fix before auto-holdover |
| Off | GPS fix available and no holdover |
| Slow pulse | Manual holdover |
| Fast pulse | Automatic holdover after reference loss |

The LED is not a duplicate of the exact `DISCIPLINE` lock state. The OLED state field is the more precise local indication of the current control/lock state.

## 24. Receiver compatibility

The GPS code is written to work with receivers that provide different levels of functionality. It does **not** require every receiver to support the full u-blox timing feature set.

At startup, the firmware first listens for a checksum-valid NMEA stream at the supported serial speeds. This passive check is deliberately done before sending configuration commands, so even simple or unusual receivers can be detected without disturbing them.

If valid NMEA is found, the receiver is already considered present. The firmware then uses UBX only when the receiver supports it: first for identification and capability checks, then for optional configuration. Unsupported or rejected UBX commands normally remove only the feature that depended on that command; they do not automatically make the receiver unusable.

For normal GPSDO discipline, the practical minimum is:

- usable NMEA data for GPS fix/time information;
- a physical 1 PPS output (GPSPPS) connected to the GPSDO.

A receiver that provides NMEA but no physical PPS can still supply position and time information, but the unit cannot qualify the timing reference and will remain waiting for PPS.

### 24.1 Capability ladder

The firmware uses the best features a receiver provides and falls back when they are absent.

| Receiver data / capability | What the firmware uses it for | What is lost if it is unavailable |
|---|---|---|
| **NMEA fix, time and status data** | Receiver detection, GPS fix state, UTC date/time, position, satellite count and HDOP. GGA + RMC provide the main fields the firmware needs. | Without usable NMEA data the normal GPS status cannot be established and the unit remains waiting for a usable GPS reference. |
| **Physical 1 PPS output (GPSPPS)** | Frequency measurement, picDIV synchronization, LTIC phase measurement and the GPS timing reference used for discipline. | The receiver may still report NMEA position/time, but the GPSDO cannot enter normal disciplined operation and remains in `WAIT_PPS`. |
| **UBX-MON-VER identity data** | Reports receiver model, firmware/hardware version, protocol information and advertised GNSS capabilities. | Only detailed identification/diagnostics are lost. Discipline does not depend on MON-VER. |
| **UBX configuration support** | Lets the firmware reduce unnecessary NMEA traffic, request stationary operation and make other receiver-side setup changes. | Rejected configuration is non-fatal. The receiver keeps its own/default settings and the GPSDO continues using the data and PPS it provides. |
| **Survey-in / fixed-position timing support** (`TIM-SVIN` or `NAV-SVIN` plus the receiver's timing-mode support) | Allows a timing receiver to determine a fixed antenna position and then operate in fixed-position timing mode. | The receiver remains in normal navigation mode instead of fixed-position timing mode. GPSDO discipline can still work from its PPS, but the timing-specific fixed-position optimization is unavailable. |
| **UBX-TIM-TP / `qErr`** | Supplies the per-pulse quantization error used for sawtooth correction of the LTIC phase sample. | Frequency discipline and LTIC phase measurement still work, but the physical PPS quantization error remains in the short-term phase measurement. |
| **38400-baud switching** | Reduces latency for later UBX communication. | No control function is lost; the receiver simply stays at the detected working baud rate. |
| **Extra GNSS/firmware capability information** | Improves startup diagnostics and tells the operator what the receiver reports supporting. | No control function is lost; the information is diagnostic only. |

This means a fully featured timing receiver gives the firmware the most information and the cleanest timing options, but it is not a hard requirement. A basic receiver that provides valid NMEA plus a usable 1 PPS output can still provide the essential reference needed by the GPSDO.

### 24.2 How receiver detection scales down

The startup sequence is intentionally conservative:

1. Listen passively for valid NMEA at the candidate baud rates.
2. If NMEA is present, accept that as proof that a receiver is connected.
3. Try UBX identification as a best-effort enhancement.
4. Probe timing capabilities such as `TIM-TP`, `TIM-SVIN` and `NAV-SVIN` when UBX communication is available.
5. Attempt optional receiver configuration.
6. Continue with the capabilities that actually worked.

If no valid NMEA stream is found during the passive scan, the firmware **then actively sends a UBX identity request at each candidate baud rate**. A valid UBX response is accepted as receiver detection and identifies the working baud rate. If neither NMEA nor UBX detection succeeds, the firmware falls back to 9600 baud and continues listening rather than treating receiver configuration as an immediate fatal error.

The important distinction is that **receiver configuration and receiver usability are separate questions**. A receiver can reject configuration commands yet still provide perfectly usable NMEA and PPS signals.

### 24.3 Fixed-position timing mode

After a successful survey-in, a timing-capable receiver can operate in **fixed-position timing mode**.

In this mode, the surveyed antenna coordinates are held fixed and the receiver concentrates on timing rather than continuously solving a moving navigation position. The GPSDO reports:

```text
HDOP:TIME
```

to show that the receiver is in this timing mode. `TIME` is therefore a mode indication, not a numeric HDOP value.

A receiver without survey-in or timing-mode support simply stays in normal navigation mode. That does not by itself prevent GPSDO discipline.

## 25. Compile-time feature policy

This fork intentionally keeps the build aligned with the hardware actually fitted.

Important retained feature areas include:

- OLED
- picDIV
- LTIC
- UBX configuration
- TIM-TP/qErr
- PWM/dithered PWM
- Serial and Serial2
- sensors used by the current board

Intentionally omitted feature areas include:

- TFT
- LCD
- TM1637
- external DAC
- SPAN hardware
- discipline algorithm implementations outside 0, 11, 12 and 13

Future ports should not reintroduce omitted upstream subsystems only to make this fork look more like upstream.

## 26. How upstream changes are adopted

This fork is not intended to copy every upstream change. When upstream adds a fix or improvement, the useful part is selected and brought into this firmware only when it fits the current hardware and design.

The main rule is simple: **keep the measurement and control science close to upstream, but adapt the surrounding code to this firmware where necessary.**

### 26.1 Keep measurement and control logic close to upstream

When an upstream change affects the actual behaviour of the GPSDO, preserve the upstream implementation as closely as practical.

This especially applies to:

- mathematical calculations;
- calibration procedures;
- control-loop behaviour;
- filters and estimators;
- timing calculations;
- LTIC measurement and validation;
- rejection tests;
- scientific constants and thresholds.

Keeping these parts close to upstream reduces the chance of accidentally changing the intended behaviour and makes later fixes easier to compare and adopt.

### 26.2 Change only what is needed to fit this firmware

Some surrounding code must be different because this fork has its own hardware and firmware structure.

Changes are appropriate when needed to:

- connect the code to the current FreeRTOS tasks and control states;
- use this board's actual pins and peripherals;
- use this fork's flash/settings storage;
- use the current logging and CLI;
- connect to the PWM control path used by this hardware;
- remove calls to hardware or features that this fork does not include.

These integration changes should not be used as a reason to rewrite working measurement, calibration or control logic.

### 26.3 Do not add unused features just to match upstream

An upstream feature is not automatically useful to this project.

Do not reintroduce features that are not used by the current hardware or firmware, such as:

- unsupported display types;
- unused discipline algorithms;
- SPAN hardware support;
- external DAC support;
- other upstream subsystems that provide no benefit to this build.

The goal is a smaller, understandable firmware that keeps the useful upstream science without carrying unrelated features.

## 27. Relationship to upstream documentation

The main upstream technical source for this reference is:

[Upstream GPSDO_FreeRTOS repository](https://github.com/jmnlabs/GPSDO_FreeRTOS), English technical README (`doc/README_EN.md` in the upstream repository).

The upstream document contains many features not present in this fork and evolves independently.

Therefore upstream documentation is used as:

- a source for algorithm lineage;
- a source for measurement/control explanations;
- a source for scientific reasoning;
- a comparison target for future selective ports.

It is **not** the authoritative description of this fork.

For operator behaviour, `MANUAL.md` is authoritative.

For implementation details, the current fork source is authoritative.

## 28. Source-of-truth rule

When this reference and the firmware disagree, the firmware wins.

When a numeric threshold, parameter or algorithm detail is changed in source, this file should be updated in the same development cycle.

For commands, `H` on the running firmware is the final authority for the exact accepted syntax.

For day-to-day operation and troubleshooting, use `MANUAL.md`.
