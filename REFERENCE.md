# GPSDO FreeRTOS — Technical Reference

This document is the technical reference for the **ZsZs73 GPSDO_FreeRTOS fork**.

It complements:

- `README.md` — project overview and quick start
- `MANUAL.md` — operator-facing setup, calibration, states, telemetry and troubleshooting
- `CHANGELOG.md` — changes over time

`REFERENCE.md` is intentionally implementation-oriented. It explains the signal path, measurement model, calibration model, control states, retained algorithms, persistence architecture, serial interfaces and PC tuner support in enough detail to understand how the firmware works and to compare future upstream changes against the fork.

The fork is selective rather than a wholesale mirror of upstream. Scientific, measurement, calibration and control-loop logic adopted from upstream is kept as close to upstream as practical, while features not used by this hardware are omitted.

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

The GPSDO is a closed feedback loop. GPS provides the long-term timing reference, the OCXO provides the local 10 MHz output, picDIV derives an OCXO-coherent PPS, the LTIC measures phase between the two PPS signals, and the selected discipline algorithm steers the OCXO through the PWM/Vctl path.

### 2.1 Complete feedback loop

```text
                              +----------+  10MHz clock  +------------+
                              | PICdiv   |<--------------|    OCXO    |
                              | hardware | (square wave) | (hardware) |
                              +----------+               +------------+
                              PPSUTC  |                            ^
                          (dig.pulse) |                            |
                                      v                            |
 +--------------+                 +---------------+                |
 | GPS RECEIVER | PPS (dig.pulse) | LTIC hardware |                |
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

This diagram is the canonical overview of the phase-control loop as implemented by this fork. The underlying signal path is derived from upstream GPSDO_FreeRTOS; this diagram reflects the subset and hardware configuration retained by this fork. The frequency-measurement path also counts the OCXO 10 MHz against GPS PPS, as described in [Frequency measurement](#4-frequency-measurement).

Telemetry-visible values in this path include `Vphase`, `qErr`, `dph`, `phase`, `PWM` and `Vctl`.

### 2.2 Signals and values

| Signal / value | Produced by | Consumed by | Meaning |
|---|---|---|---|
| physical GPS PPS | GPS receiver hardware | LTIC hardware and STM32 timing path | the real electrical PPS pulse emitted by the receiver |
| `qErr` | GPS receiver timing engine | GPSDO firmware | how far the physical PPS rising edge was from the receiver's internally calculated ideal PPS rising edge |
| 10 MHz clock | OCXO hardware | picDIV hardware and STM32 frequency counter | the disciplined output clock |
| `PPSUTC` | picDIV hardware | LTIC hardware and buffered front-panel BNC output | the single OCXO-derived 1 PPS signal generated by picDIV; firmware arms picDIV and an arriving physical GPS PPS edge establishes its UTC alignment; after synchronization the signal continues from the local OCXO, including during GPS reference loss |
| `Vphase` | LTIC hardware | GPSDO firmware | analog representation of the time offset between GPS PPS and `PPSUTC` |
| LC calibration values | saved calibration | GPSDO firmware | parameters used to convert `Vphase` into raw phase in nanoseconds |
| raw LTIC phase | GPSDO firmware | sawtooth-correction stage | phase derived from `Vphase`, before applying `qErr` |
| `dph` | GPSDO firmware | selected algorithm and telemetry | corrected instantaneous phase offset for the current second |
| `phase` | selected algorithm | control calculation and telemetry | filtered or estimated phase used by the control loop |
| `PWM` | GPSDO firmware | RC filter | digital control signal sent to the filter |
| `Vctl` | RC filter | OCXO EFC input | analog control voltage that steers the oscillator |

### 2.3 Loop sequence

The closed loop works as follows:

1. The **GPS receiver** emits a physical PPS pulse once per second.
2. The **OCXO** produces the 10 MHz output. The STM32 counts it for frequency measurement, and **picDIV** divides it to `PPSUTC` for phase comparison.
3. The **LTIC hardware** compares the rising edge of physical GPS PPS with the rising edge of `PPSUTC` and produces `Vphase`, an analog voltage representing their time offset.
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

All control states, including `DISCIPLINE`, are described in [Control states](#11-control-states). Their normal startup and recovery relationships are shown in [Control-state flow](#12-control-state-flow), and `ACQ`/`FLCK`/`PLCK` are described separately in [Lock states](#13-lock-states).

## 4. Frequency measurement

The STM32 counts OCXO cycles continuously. A GPS PPS event captures the counter, so the difference between consecutive captures gives the number of OCXO cycles in one reference second.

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

The firmware then switches to the `WAIT_FREQ` control state until the required fresh 100-second frequency average is complete.

Frequency samples collected during the approximately 10-second PPS recovery interval already contribute to the fresh 100-second frequency average. Therefore `WAIT_FREQ` normally begins with less than the full 100 seconds remaining.

## 6. LTIC phase measurement

The LTIC receives two real electrical PPS pulses:

- the physical PPS pulse emitted by the GPS receiver;
- `PPSUTC`, the OCXO-derived PPS pulse generated by picDIV.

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
raw_phase_ns = (Vphase - zero_offset) * ns_per_volt
```

with sign determined by the calibrated detector polarity.

The resulting raw LTIC phase is still referenced to the **physical GPS PPS rising edge**. The receiver's `qErr` correction, when available and enabled, moves that measurement toward the receiver's internally calculated ideal PPS epoch; see [UBX-TIM-TP sawtooth correction](#9-ubx-tim-tp-sawtooth-correction).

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

After the PPS wakes the high-priority frequency task, the LTIC reader:

1. waits approximately **50 microseconds** after the PPS edge;
2. takes **15 settled `analogRead()` samples** from PA1;
3. sorts those samples;
4. selects the median sample;
5. uses that median as the detector-level estimate.

In simplified form:

```text
PPS edge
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

Its limitation is timing: all samples are taken **after** the PPS edge, and their individual conversion times are not used to reconstruct the detector value at the edge itself. The result is therefore a robust sample of the detector shortly after the edge, rather than an estimate explicitly referred back to the edge time.


### 7.2 Edge-synchronised line-fit method — `LRM 1`

The default method measures a short burst of direct ADC1 conversions around the PPS event and records the TIM2 time associated with every conversion.

The current burst contains up to **64 conversions**.

Instead of choosing one conversion, the firmware fits detector code as a function of time:

```text
ADC code
   ^
   |       .  . .
   |    . .
   |  .
   +-----------------> time from PPS edge
```

The fitted line is then evaluated at the PPS reference time. In other words, the method asks:

> Given how the detector voltage was changing during this short burst, what was its level at the timing edge?

This removes much of the arbitrariness of choosing one ADC conversion a fixed number of microseconds after PPS. It also provides enough internal information to detect abnormal bursts that a simple median cannot distinguish.

#### 7.2.1 Software components in the edge-fit path

The edge-fit acquisition is split across the PPS interrupt path and the highest-priority frequency task.

| Software component | Role |
|---|---|
| PPS capture ISR in `gpsdo_isr.cpp` | captures the PPS timing event and wakes the frequency-processing path |
| `vFreqRelayTask` in `gpsdo_freq.cpp` | owns per-PPS frequency processing and invokes the LTIC edge-acquisition path |
| `ltic_edge_sync()` in `gpsdo_tasks.cpp` | predicts the next PPS edge, prepares ADC1, catches the edge and records the timed ADC burst |
| `ltic_read_fast()` in `gpsdo_tasks.cpp` | processes the `LRM 1` burst and passes its timed samples to the fit stage |
| `ltic_fit()` in `gpsdo_tasks.cpp` | performs the robust line fit and the structural validation used only by `LRM 1` |

This is why the edge-fit code lives close to the frequency/PPS task even though the resulting value is later consumed by the discipline algorithms: precise timing belongs in the PPS path, not in a slower display or sensor task.

#### 7.2.2 Edge-fit acquisition sequence

For `LRM 1`, the software sequence is:

1. `vFreqRelayTask` calls `ltic_edge_sync()` while waiting for the next PPS.
2. `ltic_edge_sync()` predicts the next PPS time from the previous valid capture interval.
3. It brings ADC1 up shortly before that expected edge and performs a precharge/reference conversion.
4. Close to the predicted PPS, it temporarily masks scheduling/interrupt activity tightly enough to identify the actual capture edge.
5. Immediately after the edge it collects a burst of direct ADC conversions.
6. For every conversion it records:
   - ADC code;
   - elapsed TIM2 ticks from the edge;
   - conversion duration.
7. After the PPS event wakes `vFreqRelayTask`, `ltic_read_fast()` passes the timed burst to `ltic_fit()`.
8. If the fit and validation tests pass, the fitted edge level becomes the `LRM 1` candidate Vphase estimate.

That candidate then enters the common acceptance path described in [Common Vphase acceptance and qErr pairing](#69-common-vphase-acceptance-and-qerr-pairing).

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

When the burst timing is still known and a previous valid line slope exists, the firmware can carry the burst median back toward the PPS edge using that previous slope. This provides a bounded fallback estimate when the current robust fit itself was refused.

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

- when a **new** Vphase reading is accepted, the firmware latches the qErr belonging to the current PPS pulse;
- when the **previous** Vphase reading is reused, the firmware keeps the qErr that already belonged to that older reading.

This prevents an old Vphase measurement from being combined with a newer pulse's qErr.

The `kept` diagnostic count therefore belongs to this common acceptance layer, not specifically to the robust line fit.

## 8. picDIV and the `PPSUTC` output

picDIV divides the disciplined OCXO's **10 MHz output down to 1 PPS**. It produces one physical PPS signal, named:

```text
PPSUTC
```

The name is intentional: after synchronization, the rising edge of `PPSUTC` is aligned to the UTC second represented by the physical GPS PPS reference.

There is only one picDIV and one `PPSUTC` signal. That same signal is used in two places:

```text
                 +--> LTIC local PPS input
                 |
picDIV PPSUTC ---+
                 |
                 +--> output buffer --> front-panel BNC
```

The front-panel connector therefore does **not** carry a separately generated PPS. It is a buffered copy of the same `PPSUTC` signal that is fed directly into the LTIC.

### 8.1 Synchronization and arming

The **firmware** controls the picDIV ARM input.

When synchronization is requested, the firmware asserts ARM for:

```text
PICDIV_ARM_MS = 1001 ms
```

This is deliberately slightly longer than one nominal 1 PPS period so that at least one rising edge from the physical GPS PPS is expected to occur while picDIV is armed.

The arriving GPS PPS edge is the timing event that establishes the UTC alignment of the picDIV divider. The firmware then releases ARM and picDIV continues generating `PPSUTC` from the OCXO-derived 10 MHz clock.

Arming is requested only when the firmware has a usable, recent GPS PPS reference. The firmware does not try to re-synchronize picDIV from an absent or unqualified reference.

### 8.2 Role in the phase-control loop

The LTIC compares two physical PPS edges:

```text
physical GPS PPS  <---->  PPSUTC from picDIV
```

The resulting phase error tells the controller how far the OCXO-derived `PPSUTC` edge has moved relative to the GPS/UTC reference.

Because the front-panel BNC is only a buffered copy of this same `PPSUTC`, the external 1 PPS output has the same edge timing seen by the LTIC.

### 8.3 GPS reference loss and re-synchronization

Once synchronized, picDIV continues generating `PPSUTC` from the local OCXO even if the GPS fix or physical GPS PPS reference is later lost.

During automatic holdover:

```text
OCXO 10 MHz
    |
    v
  picDIV
    |
    v
 PPSUTC continues
```

The output therefore does **not** stop when the GPS reference disappears. Its timing then follows the free-running OCXO from the last established synchronization point rather than being actively corrected against GPS.

When the physical GPS PPS returns, the firmware first applies the normal PPS recovery qualification. After that returning PPS has been re-qualified, the firmware requests another picDIV arm cycle. The next synchronization cycle re-aligns `PPSUTC` to the restored GPS/UTC reference.

So the sequence is:

```text
GPS/PPS available
    |
    v
firmware arms picDIV for 1001 ms
    |
    | GPS PPS edge arrives while armed
    v
PPSUTC synchronized to UTC
    |
    | GPS/PPS lost
    v
PPSUTC continues from local OCXO
    |
    | GPS/PPS returns and passes recovery qualification
    v
firmware arms picDIV again
    |
    v
PPSUTC re-synchronized to UTC
```


### 8.4 Calibration effect on `PPSUTC`

`PPSUTC` is derived directly from the OCXO 10 MHz, so anything that deliberately moves the OCXO frequency also moves the PPS timing.

This matters during both hardware calibration procedures:

- **CT** deliberately applies several different PWM values to measure the OCXO tuning gain. The OCXO is therefore intentionally moved away from its normal 10 MHz operating point during parts of the procedure.
- **LC** deliberately applies a small frequency offset so that the picDIV-derived PPS phase walks through the LTIC detector range. That controlled phase sweep is part of the measurement.

As a result, the internal `PPSUTC` signal continues to exist during calibration, but its period and/or phase relative to UTC are deliberately being disturbed by the calibration procedure.

The current hardware also sends that same signal through the output buffer to the front-panel BNC. Therefore the **front-panel `PPSUTC` output must not be treated as a valid UTC timing output while CT or LC is running**.

The internal picDIV-to-LTIC path must remain active, especially during LC, because the calibration itself depends on that PPS relationship.

## 9. UBX-TIM-TP sawtooth correction

A u-blox timing receiver calculates when the ideal PPS rising edge should occur from its satellite timing solution. The physical PPS output, however, is generated by digital hardware driven by an internal clock, so the emitted edge must land on one of the available internal clock steps rather than at an arbitrary instant.

The emitted PPS therefore lands slightly early or late relative to the internally calculated ideal epoch. The receiver reports this per-pulse quantization error in the UBX-TIM-TP message as `qErr`.

```text
            +-- calculated ideal PPS
            v
 +-------+  |    +-------+       +
 |       |  |    |       |       |  receiver internal clock
 |       |  |    |       |       |
 +       +-------+       +-------+
            |    ^
            |    +-- emitted PPS
            |    |
            |qErr|
```

A value such as:

```text
qErr:-7.0ns
```

means the receiver is reporting the offset of the physical PPS rising edge relative to its calculated ideal PPS rising edge.

The receiver supplies qErr in picoseconds. The firmware converts it to nanoseconds and associates it with the matching PPS/LTIC sample.

### 9.1 Sawtooth correction

The raw LTIC phase is measured relative to the receiver's **physical PPS rising edge**. With sawtooth correction enabled, the firmware corrects that measurement using qErr:

```text
raw LTIC phase = LC_convert(Vphase)
dph            = raw LTIC phase - qErr
```

`qErr` is signed, so subtracting a negative qErr increases `dph`, while subtracting a positive qErr decreases it.

The result, `dph`, is the corrected instantaneous phase measurement for that second.

### 9.2 Pulse pairing

Pairing matters.

The current fork latches the qErr that belongs to the same PPS pulse as the LTIC Vphase measurement. Display and control consumers use that latched value rather than asking for whichever TIM-TP value happens to be newest when they later run.

This prevents phase(N) from being corrected with qErr(N+1), which can make the correction worse rather than better when successive qErr values are not strongly correlated.

### 9.3 Missing or stale qErr

The GPSDO does not require qErr in order to operate.

If `SAW=1` but no correctly paired valid qErr is available for a particular PPS pulse, the firmware uses the uncorrected LTIC phase for that sample. A stale qErr is not applied indefinitely.

Without qErr correction, frequency discipline and LTIC phase measurement still work, but the receiver's physical-PPS quantization error remains in the short-term phase measurement.

### 9.4 `dph` versus `phase`

`dph` and `phase` describe the same timing relationship at different stages of processing:

```text
dph   = corrected phase measured this second
phase = algorithm's filtered or estimated view of phase over time
```

`dph` is the newest per-second LTIC result after LC conversion and, when available, qErr correction. It can move visibly from one second to the next because it still contains ordinary measurement noise and short-term timing variation.

`phase` is maintained by the selected discipline algorithm. It normally moves more smoothly because the algorithm combines the current measurement with prior state according to its own filtering or estimation method. It is not necessarily a fixed-length average of `dph`.

### 9.5 SAW setting

The current fork normally runs with sawtooth correction enabled:

```text
SAW=1
```

`SAW=0` disables qErr subtraction completely and is mainly useful for diagnostics or corrected-versus-uncorrected comparison.

The human report may show `HDOP:TIME` on a timing receiver operating in fixed-position/time mode. Machine telemetry retains a numeric HDOP field.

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

LC characterises the detector that maps phase difference to Vphase.

The stored calibration model contains:

```text
ns_per_volt
zero_offset
range_ns
polarity
```

#### 10.2.1 `ns_per_volt`

`Vphase` is a voltage, but the control loop needs a phase error in nanoseconds. `ns_per_volt` is the measured scale factor used to convert a change in detector voltage into a change in phase.

For example, if the calibrated value were `1000 ns/V`, a 1 mV change in `Vphase` would represent a 1 ns phase change.

#### 10.2.2 `zero_offset`

`zero_offset` is the `Vphase` voltage that the calibration identifies as the detector's zero-phase reference.

The firmware subtracts this reference before converting the voltage difference into phase. Zero phase therefore does not have to occur at mid-ADC or at 1.65 V; it occurs at the voltage measured for this particular detector.

#### 10.2.3 `range_ns`

`range_ns` is the calibrated phase span that the LTIC detector can represent usefully.

It tells the firmware how much phase movement fits inside the detector's usable voltage ramp. Readings outside the calibrated detector region can then be treated as railed, wrapped or otherwise unsuitable for normal phase control.

#### 10.2.4 `polarity`

`polarity` tells the firmware which direction of `Vphase` movement corresponds to positive phase movement.

Depending on detector wiring, increasing `Vphase` may mean increasing phase or decreasing phase. LC measures that direction and stores it as `+1` or `-1`, so the voltage-to-phase conversion has the correct sign.

#### 10.2.5 LC execution model

LC is adaptive rather than a single fixed-duration delay.

Its phases include detector-rate measurement, controlled steering, waiting for the ramp to reach a useful region, transit observation and model validation.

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

The GPS receiver has a usable fix, but the unit has not yet accepted a recent physical PPS edge as usable.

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

The lock state represents the quality of the signals provided at the GPSDO outputs while the unit is in `DISCIPLINE`: the 10 MHz frequency output and the phase alignment of the OCXO-derived `PPSUTC` output to the physical GPS PPS reference.

Lock state is evaluated and reported only while the control state is `DISCIPLINE`. The three lock states and their short display labels are:

| Lock state | Short display label |
|---|---|
| `ACQ` | `D-ACQ` |
| `FLCK` | `D-FLCK` |
| `PLCK` | `D-PLCK` |

Outside `DISCIPLINE`, the lock classifier is reset to `ACQ`, its qualification timers are cleared, and the display shows the short label of the current control state instead.

A change in lock state does not by itself leave `DISCIPLINE`: the lock state can fall from `PLCK` to `FLCK` or to `ACQ` while the discipline algorithm continues working. The control state changes only when a higher-level requirement changes.

### 13.1 ACQ -> FLCK

Frequency lock is entered when the absolute 100-second frequency error remains at or below **0.02 Hz continuously for 30 seconds**.

### 13.2 FLCK -> ACQ

Frequency lock is lost when the absolute 100-second frequency error remains above **0.03 Hz continuously for 5 seconds**.

### 13.3 FLCK -> PLCK

Phase lock is entered when the **absolute phase error between the physical `PPSUTC` signal and the qErr-corrected physical GPS PPS reference** remains at or below **100 ns continuously for 30 seconds**.

### 13.4 PLCK -> FLCK

Phase lock falls back to frequency lock when the **absolute phase error between the physical `PPSUTC` signal and the qErr-corrected physical GPS PPS reference** remains above **150 ns**, or valid corrected phase remains unavailable, for **5 seconds**.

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

Because Algorithm 0 has no phase input, it cannot intentionally align `PPSUTC` to GPS PPS. A unit can therefore be frequency-accurate under Algorithm 0 while still having an arbitrary phase offset.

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

It is based on the continuous proportional-integral control loop originally written by Lars Walenius. In normal operation it combines two useful views of the oscillator: frequency tells the controller whether the OCXO is fundamentally running fast or slow, while LTIC phase tells it how the local PPS is positioned relative to GPS.

During acquisition, frequency information can lead the control action while the phase relationship is not yet trustworthy. Once the LTIC detector is usable, Algorithm 11 moves into its phase-control path and uses a filtered phase estimate rather than reacting directly to every raw sample. This keeps short-term detector noise from becoming unnecessary PWM movement.

The PI loop is continuous rather than a sequence of large discrete operating modes. The integrator carries the established OCXO operating point, while the proportional term reacts to the current filtered phase error. The fork also makes these handoffs bumpless: when Algorithm 11 first takes control, and when it changes between its existing frequency-assist and phase-control paths, the internal control state is initialized so the first computed output equals the PWM already applied to the OCXO. Lars' PI equations, gains, filtering, thresholds, branch selection and lock logic remain unchanged.

Algorithm 11 has its own **algorithm internal state** progression. These states describe the progress and current action of Algorithm 11 itself and must not be confused with the unit-wide `ACQ` / `FLCK` / `PLCK` lock state from §13.

#### 14.2.1 Algorithm 11 states

| State | Meaning |
|---|---|
| `ACQ` | The phase relationship is not yet usable for normal phase control, or the algorithm is still acquiring it. |
| `PLL` | LTIC phase is usable and the continuous PI loop is actively converging, but Algorithm 11's own internal lock criterion has not yet been satisfied. |
| `LOCK` | Algorithm 11's own internal lock criterion has been satisfied. |
| `ARM` | Transient state while picDIV is re-armed to re-reference `PPSUTC` after frequency has already become close enough. |

A missing or unset LTIC polarity is treated as acquisition rather than as a separate state; the operator log explains the missing prerequisite.

#### 14.2.2 Main parameters

The upstream-derived parameter family includes:

| Parameter | Meaning |
|---|---|
| `LG` | Loop gain; zero selects automatic gain derived from CT |
| `LD` | Damping |
| `LTC` | Loop time constant |
| `LFD` | Pre-filter divisor |
| `LTO` | TIC target/offset |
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
| 6 | 128 KiB | Reserved for future firmware growth |
| 7 | 128 KiB | Saved GPSDO configuration and learned data |

In simple terms:

```text
512 KiB internal flash
|
+-- sectors 0-5   firmware
|
+-- sector 6      spare space for future firmware growth
|
+-- sector 7      settings, calibration and learned data
```

Sector 7 is kept separate from the firmware so normal firmware updates do not overwrite the saved GPSDO configuration.

The firmware uses sector 7 as a circular list of small **512-byte records**. New records are added as settings or operating data change. Older records remain in flash until the sector eventually fills and is recycled.

### 16.1 What is stored

Different kinds of information are saved separately:

| Record | What it stores |
|---|---|
| `REC_SETTINGS` | General settings and selected discipline algorithm |
| `REC_HW_CAL` | CT calibration and LC calibration |
| `REC_LIVE` | Learned operating values and the last PWM value |
| `REC_AL11` | Algorithm 11 settings |
| `REC_AL12` | Algorithm 12 settings |
| `REC_AL13` | Algorithm 13 settings |

Keeping these records separate means that changing one type of information does not require rewriting everything else.

### 16.2 Protecting saved data

Each saved record contains a CRC, which is used to check whether the data is still valid.

If the newest copy of a record is damaged or only partly written, for example because power was removed during a flash write, the firmware ignores it and can use an older valid copy instead.
ils validation and is skipped.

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


## 22. PC tuner

A Python-based PC tuner is available for monitoring, tuning, calibration and diagnostics.

The tuner is a desktop front end to the same telemetry and command interface used by a serial terminal. It does not introduce a separate firmware protocol: received lines are parsed from the normal firmware output, and commands are sent through the normal CLI path.

### 22.1 Installation and startup on Linux

On Linux, it is recommended to run the tuner inside a Python virtual environment so its dependencies remain separate from the system Python installation.

From the project directory, create the virtual environment once:

```bash
python3 -m venv .venv
```

Activate it:

```bash
source .venv/bin/activate
```

Install the required packages:

```bash
python -m pip install --upgrade pip
python -m pip install pyserial pyqtgraph PySide6
```

Start the tuner with:

```bash
python3 tools/gpsdo_tuner.py
```

When finished, leave the virtual environment with:

```bash
deactivate
```

### 22.2 Connection modes

The tuner supports two transport modes.

#### Serial

`Serial` opens a local serial device. The operator selects the device and baud rate in the connection row.

This is the normal choice when the GPSDO is attached directly to the computer over USB serial or another locally visible serial adapter.

#### ser2net

`ser2net` connects to a raw TCP serial bridge. The operator supplies:

- the gateway host name or IP address;
- the TCP listening port.

The tuner opens the connection through pySerial's raw socket transport:

```text
socket://host:port
```

The default TCP port shown by the tuner is `8888`, but this is only a convenient initial value. The actual port must match the listening port configured on the gateway.

The tuner does not configure the remote UART baud rate. The serial-to-TCP gateway must already be configured for the serial settings required by the GPSDO port to which it is connected.

Once either transport has been opened, the same `SerialWorker` read/write path is used. Telemetry parsing, commands, plots, calibration controls and logging therefore do not depend on whether the byte stream came from a local serial device or a TCP serial bridge.

The `ser2net` mode is intentionally generic. It works with raw TCP-to-serial gateways that present a transparent byte stream; no vendor-specific protocol is required.

The GPS receiver tunnel described in §21.1 remains a USB-only firmware feature. A TCP bridge attached to `Serial2` does not turn that firmware tunnel into a remote feature.

### 22.3 Tuner control surface

The tuner is aligned with the discipline algorithms exposed by the current firmware:

- Algorithm 0 remains available as the firmware's frequency-only fallback, but it does not require a dedicated tuning panel;
- Algorithm 11 exposes its LTIC-Lars control parameters;
- Algorithm 12 exposes its multi-level accumulator parameters and limits;
- Algorithm 13 exposes the Kalman controls `KR`, `KQ`, `KT`, `KC` and `KF`, plus the `KL` state/parameter listing.

The Calibration tab provides access to the shared hardware calibration path, including CT and LC service controls and a read-only view of the CT-derived OCXO plant gain `K`.

The tuner deliberately distinguishes two different kinds of state:

- **Discipline** — the unit-wide lock state, shown in human-readable form as `Acquiring`, `Frequency locked` or `Phase locked`;
- **Algorithm internal state** — the private state published by the active discipline algorithm.

These must not be interpreted as the same thing. An algorithm can report one of its internal working states while the unit-wide lock state independently describes the delivered frequency/phase lock condition.

For Algorithm 13, the phase plot can show the measured phase together with the Kalman estimate. The estimate is drawn as a thicker trace behind the measured phase so the actual measurements remain visible.

The tuner also provides:

- live plots;
- raw serial monitoring;
- manual command entry;
- logging;
- firmware/version identification;
- calibration and diagnostic controls.

Controls and startup queries are limited to commands present in the current firmware command surface; the tuner should not advertise or automatically query removed command families.

### 22.4 Version matching and diagnostics

The tuner reads the normal firmware telemetry and sends ordinary CLI commands, so firmware and tuner versions should be kept reasonably close.

A modest mismatch is not necessarily fatal, but a changed telemetry field or command can leave a display unpopulated or cause a command to be rejected until the tuner is updated.

For troubleshooting, the raw monitor and saved log files remain authoritative views of what the firmware actually emitted. A plotting or parser problem in the tuner does not change the underlying serial data.


## 24. OLED and alarm LED

The fork keeps the OLED and the enclosure-visible alarm LED as the important local operator indicators.

The built-in BlackPill LED is not treated as an enclosure/operator indicator.

### 24.1 OLED short states

The OLED uses compact control-state labels. While the unit is in `DISCIPLINE`, the display prefixes the lock state with `D-` so it is visually distinct from the top-level control states:

```text
WARMUP
CALIB
WGPS
WPPS
WFREQ
D-ACQ
D-FLCK
D-PLCK
MHOLD
AHOLD
```

The bottom OLED row shows the **absolute corrected phase offset** on the left and the control/lock-state label on the right. The state field always begins at character 11:

```text
1234567890123456
P:12.3ns  D-PLCK
P:123.4ns D-FLCK
P:1234ns  D-ACQ
P:---ns   WGPS
```

The compact OLED phase value is unsigned because it is intended as an at-a-glance stability indicator. Signed phase remains available in the detailed telemetry and PC tuner. If the LTIC phase reading is unavailable or invalid, the OLED shows `P:---ns`.

### 24.2 Alarm LED

The enclosure red alarm LED is intentionally coarse:

| Indication | Meaning |
|---|---|
| Steady | Startup pending / no GPS fix before auto-holdover |
| Off | GPS fix available and no holdover |
| Slow pulse | Manual holdover |
| Fast pulse | Automatic holdover after reference loss |

It is not a duplicate of the exact DISCIPLINE lock state.

## 25. Receiver compatibility

The GPS layer supports u-blox-style receivers and configures features opportunistically.

Not every receiver accepts every UBX configuration command.

A receiver can still be useful when some optional commands are rejected.

Startup diagnostics therefore distinguish unsupported/rejected configuration from failures that prevent normal timing operation.

Timing receivers may enter fixed-position/time-only mode after survey-in. In this state the operator report uses `HDOP:TIME`.

## 26. Compile-time feature policy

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

Future ports should not reintroduce omitted upstream subsystems merely for parity.

## 27. Upstream adoption policy

When evaluating an upstream change, classify it before porting it.

### 27.1 Prefer close adoption

Keep upstream implementation close when the change affects:

- mathematics;
- calibration;
- control-loop behaviour;
- filtering;
- timing;
- LTIC measurement;
- rejection logic;
- estimator behaviour;
- scientific constants.

This makes later upstream fixes easier to compare and reduces accidental divergence.

### 27.2 Adapt at the boundary

Change only what the fork requires for:

- task/state integration;
- hardware pin mapping;
- persistence ownership;
- logging;
- CLI exposure;
- removed features.

### 27.3 Do not port for parity alone

Do not reintroduce:

- unsupported displays;
- unused algorithms;
- SPAN;
- external DAC;
- other upstream subsystems that do not serve the current hardware.

## 28. Relationship to upstream documentation

The main upstream technical source for this reference is:

```text
jmnlabs/GPSDO_FreeRTOS
doc/README_EN.md
```

The upstream document contains many features not present in this fork and evolves independently.

Therefore upstream documentation is used as:

- a source for algorithm lineage;
- a source for measurement/control explanations;
- a source for scientific reasoning;
- a comparison target for future selective ports.

It is **not** the authoritative description of this fork.

For operator behaviour, `MANUAL.md` is authoritative.

For implementation details, the current fork source is authoritative.

## 29. Terminology

### Control state

The high-level operating condition that determines whether steering is allowed:

```text
WARMUP
CALIBRATION
WAIT_GPS
WAIT_PPS
WAIT_FREQ
DISCIPLINE
HOLDOVER
```

### Lock state

The measured quality of discipline while in normal control:

```text
ACQ
FLCK
PLCK
```

### LTIC

The hardware time-interval/phase detector whose Vphase output is calibrated to nanoseconds.

### CT

OCXO/control-path calibration.

### LC

LTIC detector calibration.

### qErr

The per-pulse quantization error reported in UBX-TIM-TP.

### picDIV

The low-jitter divider that derives an OCXO-coherent 1 PPS for phase comparison.

### Holdover

Operation after a previously established timing reference is lost, with the last valid control output preserved.

## 30. Source-of-truth rule

When this reference and the firmware disagree, the firmware wins.

When a numeric threshold, parameter or algorithm detail is changed in source, this file should be updated in the same development cycle.

For commands, `H` on the running firmware is the final authority for the exact accepted syntax.

For day-to-day operation and troubleshooting, use `MANUAL.md`.
