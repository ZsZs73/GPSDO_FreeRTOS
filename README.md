# GPSDO FreeRTOS

A FreeRTOS-based GPS-disciplined 10 MHz OCXO controller for the STM32F411 BlackPill, focused on reliable real-hardware operation, clear diagnostics, and straightforward day-to-day use.

## Acknowledgements

This fork is based directly on **[J. M. Niewiński's GPSDO_FreeRTOS](https://github.com/jmnlabs/GPSDO_FreeRTOS)** project, which in turn builds on the original STM32 GPSDO work by **[André Balsa](https://github.com/AndrewBCN/STM32-GPSDO)**.

I also want to explicitly thank the people whose work and ideas are part of the upstream project and its control algorithms, including **Lars Walenius**, **Alan Cashin**, **Dan Wiering**, and the other contributors and testers who helped shape the project.

**ChatGPT by OpenAI** has also been used extensively as an AI coding assistant during development of this fork, providing substantial help with implementation, debugging, code review and documentation.

Where this fork adopts upstream control, measurement or calibration logic, the intention is to keep that work as close to the original implementation as practical and only change what is necessary for this hardware and its operating goals.

## Why this fork exists

This fork started from GPSDO_FreeRTOS because it provided a strong FreeRTOS-based foundation for the STM32 BlackPill GPSDO hardware.

Real hardware use gradually led to different priorities. The aim is to keep the features that serve the hardware actually built, leave out unnecessary complexity, and make the GPSDO straightforward to operate.

A major goal is that the GPSDO can be used as an appliance. Someone should be able to power it up, see what it is doing, understand whether it is waiting for GPS, acquiring, frequency-locked, phase-locked or in holdover, and diagnose common problems without needing to understand the source code or the details of the control algorithms.

The fork prioritizes reliable hardware operation, clear operator feedback and automatic calibration where appropriate. It deliberately limits the supported hardware and algorithms to those needed for the board actually built.

Useful upstream fixes and algorithm improvements are still brought in when they fit these goals. The [features developed in this fork](#features-developed-in-this-fork) are described separately below.

## Versioning

This fork uses the upstream release number followed by the `zz` suffix, for example `v1.08zz`.

The version number identifies the upstream release baseline, not an identical feature set. Upstream fixes and improvements are adopted selectively, while features not required by this fork are intentionally omitted.

Where upstream discipline algorithms, measurement methods, calibration procedures and control-loop logic are adopted, their implementations are kept as close to upstream as practical. Changes are limited to those needed for the fork's hardware, firmware architecture and operating requirements.

The `zz` suffix distinguishes this fork from the original upstream firmware.

## Features developed in this fork

The following contributions build on the upstream GPSDO firmware, discipline algorithms, picDIV and LTIC design.

### Algorithm-independent control and lock states

This fork separates what the GPSDO is doing from the quality of its frequency and phase lock, independently of the internal states of the selected discipline algorithm.

- **Control states:** Distinguish warm-up, calibration, waiting for GPS fix, waiting for GPSPPS, frequency qualification, active discipline and holdover.
- **Independent lock qualification:** `ACQ`, `FLCK` and `PLCK` are determined from measured frequency and phase quality rather than algorithm-private lock indicators.
- **Stable lock reporting:** Separate entry and exit thresholds and qualification times avoid rapid changes between lock states. Qualification starts only during active discipline.
- **Consistent operator feedback:** The OLED and serial reports share the same lock classification, even when serial reporting has been paused. Algorithm 0 reports frequency lock only; internal algorithm states remain available for diagnosis.

The operator can therefore distinguish between a GPSDO that is actively disciplining its oscillator and one that has actually achieved frequency or phase lock.

### Automatic startup and calibration qualification

- **Automatic calibration:** Missing OCXO or LTIC hardware calibration is detected and the existing `CT` and `LC` procedures are run in the required order, once their prerequisites are satisfied.
- **Fresh frequency qualification:** Frequency measurements collected during warm-up are discarded; the 100-second qualification window is rebuilt before discipline starts.
- **Safe fallback:** Valid OCXO calibration is required before steering, and a failed initial LTIC calibration falls back to frequency-only operation rather than enabling phase discipline with invalid calibration.

### Reference recovery and bumpless control handoffs

- **Reference loss and recovery:** Brief interruptions of the GPS reference are tolerated before holdover is triggered. Loss of an established GPS reference enters holdover rather than restarting initial acquisition. Reference restoration and return to active discipline are reported separately.
- **Preserved phase reference:** Algorithms 11–13 retain the running PICPPS during reference recovery instead of re-arming picDIV unnecessarily. Algorithm 0 waits for frequency recovery before re-arming.
- **Bumpless algorithm handoffs:** When switching between already-locked phase-discipline algorithms, the established OCXO operating point is preserved to avoid unnecessary PWM steps. The upstream control equations and normal acquisition paths are retained where practical.

### Improved LTIC self-calibration

The aim is to obtain more consistent and trustworthy calibration results without having to run `LC` several times. The original detector model and phase-control algorithms are retained, but the way calibration measurements are collected and checked has been improved:

- **Less measurement scatter:** LC now uses the GPS receiver's own timing-error correction (sawtooth correction), when it is available and improves the result. In three hardware tests, the scatter of the readings around the calculated calibration curve was reduced by **37–53%**.
- **More usable measurements:** Old and invalid readings are excluded. Some readings that would normally be rejected can be used during calibration after additional checks. Three tests yielded **31% more usable readings** (864 instead of 660). Normal phase measurement is unchanged.
- **More reliable sensitivity measurement:** LC uses a series of frequency-counter readings rather than relying only on the start and end readings to estimate how quickly the phase changes. This reduces errors caused by the limited resolution of the counter.
- **Protection against bad calibration:** LC checks that the measurements are trustworthy and cover the required part of the detector's operating range. If recalibration fails, the last valid calibration is kept.
- **Stable phase-lock target:** Normal `LC` recalculates the detector sensitivity and range without moving the saved LTIC reference voltage (LRV). The first calibration chooses this voltage automatically. `LC R` deliberately chooses a new one, for example after a hardware change.
- **Direct PPS delay measurement:** When digital capture is fitted, LC uses the same phase sweep for analog and digital measurements, while retaining separate calibration models. See [Digital PPS measurement and automatic UTCPPS delay compensation](#digital-pps-measurement-and-automatic-utcpps-delay-compensation).
- **Clearer diagnostics:** Calibration messages explain what was measured, whether corrections were used, and whether the result was saved or the previous calibration kept.

Two consecutive hardware calibrations succeeded with the same LTIC reference voltage, and the saved calibration was restored after a restart.

### Digital PPS measurement and automatic UTCPPS delay compensation

Phase lock at the LTIC reference voltage (LRV) does not by itself align the front-panel PPS output with UTC: the detector's operating point corresponds to a nonzero physical delay. This fork measures that delay on the actual hardware and uses it to compensate the output timing automatically.

- **Three-channel digital PPS measurement:** TIM3 independently captures GPSPPS, PICPPS and UTCPPS, with a nominal resolution of 10.42 ns per tick on the current board. Digital measurements are synchronized with fresh LTIC voltage samples; the analog LTIC remains the fine phase detector used for discipline.
- **Self-measuring timing calibration:** The existing `LC` sweep measures the PICPPS and UTCPPS delays relative to GPSPPS at LRV using separate digital fits. The measured delays are saved with the calibration, without relying on a fixed board-specific delay or an assumed RC model.
- **Automatic UTCPPS delay compensation:** Enabled by default on compatible receivers, the firmware advances GPSPPS by the measured UTCPPS delay without changing LRV. It restores the compensation at startup and updates it after successful recalibration. If the required delay is missing, LC is started automatically when the hardware and receiver support it.
- **Manual adjustment and safe fallback:** `PPT` provides an independent persistent manual offset. Timing changes temporarily pause discipline and frequency averaging so the transition cannot contaminate the normal measurements. Incompatible receivers disable compensation with a warning while normal discipline remains available.

Use `PPD` for live digital delays, `PPL` for the saved digital calibration, `LL` for analog LTIC calibration and `PPT` for timing compensation. See [PPS delay measurement](MANUAL.md#pps-delay-measurement-ppd) and [Useful commands](MANUAL.md#15-useful-commands).

Hardware tests have verified repeatable delay calibration, automatic compensation and restoration after reboot. Absolute UTC alignment has not yet been verified against an independent timing reference.

### Persistent settings and calibration architecture

The persistence layer separates user settings, board-specific hardware calibration, learned operating values and per-algorithm settings into independently owned records. This prevents older duplicate values from overriding current calibration or configuration. Flash-ring recycling preserves the newest valid record of each domain.

### Operator diagnostics and remote monitoring

- **Startup diagnostics:** Hardware checks, receiver identification and capability reporting make startup problems easier to diagnose.
- **Structured event reporting:** `LOG1` carries discrete events, results, warnings and errors, while the normal 1 Hz telemetry reports live state and calibration progress. The two serve different purposes without requiring the operator to interpret algorithm internals.
- **Remote tuner connection:** The existing PC tuner supports raw TCP serial bridges (`ser2net`) in addition to local serial ports, using the same monitoring, plotting and command interface.

## Hardware

The hardware is based on André Balsa's GPSDO v0.7.2 design, with a number of options selected or adapted for the hardware actually built.

The current board includes:

- STM32F411 BlackPill
- 10 MHz OCXO with EFC input
- u-blox NEO-M8 based GPS receiver, providing GPS timing and GPSPPS
- LTIC phase detector
- picDIV producing PICPPS from the OCXO, initially synchronized to GPSPPS
- output gate providing UTCPPS at the front-panel BNC
- INA219 current and supply monitor
- BME280 environmental sensor
- PCT2075 OCXO temperature sensor
- 128×64 OLED display
- USB/serial operator interface
- Frequency counter input *(not supported by the firmware yet)*

## How it works

Signal names used in this documentation: **GPSPPS** is the physical 1 PPS from the GPS receiver, **PICPPS** is the OCXO-derived picDIV output before the output gate, and **UTCPPS** is the gated PPS at the front-panel BNC. LTIC compares GPSPPS and PICPPS; UTCPPS is intended for UTC timing; its measured board-level delay is compensated on compatible receivers, but absolute UTC alignment has not yet been verified independently.

On power-up, the firmware first checks the hardware it depends on and identifies the capabilities of the connected GPS receiver.

The startup sequence includes:

- basic hardware and sensor checks
- GPS receiver detection and feature identification
- receiver configuration where supported
- restoration of saved calibration and operating values
- OCXO warm-up and calibration checks
- confirmation of GPS fix, GPSPPS and frequency data before control is enabled

The firmware does not assume that every u-blox-compatible receiver supports the same command set. Supported features are detected and configured where possible, while unsupported receiver functions are reported without preventing the GPSDO from using the capabilities that are available.

OCXO warm-up and GPS/PPS acquisition can run in parallel. Both prerequisites must be satisfied before any required hardware calibration begins. The firmware reports only one control state at a time; the diagram below shows the prerequisite branches, not simultaneous control states.

Conceptually:

```text
POWER ON
   |
   +---------> WARMUP -----------+
   |                             |
   +-> WAIT_GPS -> WAIT_PPS -----+
                                 |
                                 v
                         CALIBRATION, if required
                              CT -> LC
                                 |
                                 v
                             WAIT_FREQ
                                 |
                                 v
                             DISCIPLINE
```

If GPS fix and GPSPPS are already usable when warm-up ends, the GPS/PPS branch is already complete. If the OCXO is already warm after a reboot, the warm-up branch may complete almost immediately.

Calibration is entered only after both branches are ready. If calibration is already valid, the unit skips it and proceeds directly to fresh frequency qualification.

Missing calibration is handled automatically:

```text
missing CT -> automatic CT
missing LC or required UTCPPS delay -> automatic LC
```

Typical calibration times are approximately:

- **CT:** about 1 minute
- **LC:** typically 5-10 minutes

LC takes longer because it adaptively measures and adjusts the phase sweep before collecting the detector transit, so its exact duration varies from run to run. Normal operation needs no repeated calibration. A missing digital result on an otherwise calibrated board triggers LC once when automatic compensation is enabled, phase discipline and digital capture are available, and the receiver is compatible. For manual recalibration use `LC` to retain the saved anchor, or `LC R` to establish a new one deliberately.

After warm-up and any required calibration, the firmware deliberately builds a fresh 100-second frequency qualification window before steering is enabled.

Once in `DISCIPLINE`, lock state is reported separately:

```text
Algorithm 0:     ACQ -> FLCK
Algorithms 11-13: ACQ -> FLCK -> PLCK
```

- `ACQ` — acquiring
- `FLCK` — frequency lock
- `PLCK` — phase lock

These lock states are based on measured frequency and phase quality, not on an algorithm's own private state names. Phase lock is relative to the calibrated LTIC operating point; it does not certify absolute UTC alignment of UTCPPS.

`DISCIPLINE` means the prerequisites are satisfied and the selected algorithm is allowed to steer the OCXO. It does not by itself mean the unit is locked.

If GPS fix or GPSPPS is missing before normal control has ever been established, the unit remains in the appropriate waiting state. If an established reference is later lost, the unit enters `HOLDOVER` and re-qualifies the reference before returning to discipline. Algorithms 11-13 preserve the running `PICPPS` during recovery; Algorithm 0 re-arms picDIV only after frequency has recovered, as described in `MANUAL.md`.

The current fork exposes only these control algorithms:

- `0` — frequency-only controller and safe fallback
- `11` — LTIC-Lars, the normal LTIC default
- `12` — multi-level accumulator
- `13` — Kalman

Algorithms 11-13 require valid LTIC calibration.

Operator output is split deliberately:

- `LOG1` reports discrete events, results, warnings and errors
- the normal 1 Hz telemetry reports changing live state and progress

The detailed transition rules and qualification conditions are described in `MANUAL.md`.

## Quick start

1. **Build** — the firmware uses PlatformIO for the STM32F411 BlackPill:

   ```bash
   pio run
   ```

2. **Flash** — upload using the programmer configured in PlatformIO:

   ```bash
   pio run -t upload
   ```

   ST-Link is the configured default. USB DFU is an alternative (not yet tested on this fork). Normal firmware-sector programming preserves saved calibration and settings in sector 7; do not use full-chip erase for routine updates.

3. **Connect** — open the USB/serial interface at 115200 baud, or use the optional PC tuner. The tuner can connect either to a local serial device or to a raw TCP serial bridge using its `ser2net` mode. `H` lists the available firmware commands.

4. **Calibrate** — normally, do nothing. On a new or factory-reset board the firmware automatically runs `CT` if OCXO calibration is missing, then `LC` if LTIC calibration or the required UTCPPS delay measurement is missing. Expect roughly **1 minute for CT** and typically **5-10 minutes for LC**. Passing calibration is stored and restored on later starts.

5. **Operate** — after warm-up, any required calibration and automatic timing compensation, the firmware builds a fresh frequency average and enters discipline automatically. The serial output and OLED show whether the GPSDO is waiting for GPS fix or GPSPPS, calibrating, building its frequency average, acquiring, frequency-locked, phase-locked or in holdover.

See `MANUAL.md` for first-start behavior, calibration details, control and lock states, telemetry, holdover, configuration options and command descriptions.


## PC tuner

The optional PC tuner (`tools/gpsdo_tuner.py`) provides monitoring, live plots, calibration, logging and algorithm tuning over local serial or a raw TCP serial bridge. See [TUNER.md](TUNER.md) for installation and operating instructions.

## Documentation

- [MANUAL.md](MANUAL.md) — setup, calibration, operation, control states, telemetry and troubleshooting
- [REFERENCE.md](REFERENCE.md) — firmware implementation, algorithms and serial interfaces
- [TUNER.md](TUNER.md) — PC tuner installation, operation and logging
- [Upstream repository](https://github.com/jmnlabs/GPSDO_FreeRTOS) — original upstream documentation, translations and history

For algorithm details and historical development, the upstream GPSDO_FreeRTOS documentation remains an important reference.

## Links

- **Repository** — [ZsZs73/GPSDO_FreeRTOS](https://github.com/ZsZs73/GPSDO_FreeRTOS)
- **Upstream** — [jmnlabs/GPSDO_FreeRTOS](https://github.com/jmnlabs/GPSDO_FreeRTOS)
- **Original project** — [STM32-GPSDO](https://github.com/AndrewBCN/STM32-GPSDO) by André Balsa
- **Discussion** — [EEVBlog: Yet another DIY GPSDO — yes, another one](https://www.eevblog.com/forum/projects/yet-another-diy-gpsdo-yes-another-one/)