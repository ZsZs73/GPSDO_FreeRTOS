# GPSDO FreeRTOS — PC tuner

The optional PC tuner (`tools/gpsdo_tuner.py`) provides live plots, monitoring, calibration, logging and algorithm tuning. It uses the GPSDO's normal serial telemetry and CLI; it is not required for automatic operation.

See [MANUAL.md](MANUAL.md) for GPSDO operation and calibration, and [REFERENCE.md](REFERENCE.md) for firmware and algorithm details.

## 1. Installation

Install Python 3 and the required packages. On Linux, from the repository root:

```bash
python3 -m venv .venv
source .venv/bin/activate
python -m pip install pyserial pyqtgraph PySide6
python tools/gpsdo_tuner.py
```

For later sessions, activate the existing environment and start the tuner again. On Windows, use `.venv\Scripts\activate.bat` from Command Prompt instead of `source`. The optional `tzdata` package is only needed for timezone table generation when system timezone data is unavailable.

## 2. Connecting

| Connection | Setup |
|---|---|
| **Serial** | Select the local serial device and baud rate (normally 115200 for the main USB interface). Use Refresh if the device is not listed. |
| **ser2net** | Enter the hostname or IP address and TCP port of a transparent raw TCP-to-serial gateway. The default port is 8888; use the port configured on the gateway. |

Press **Connect**. For local serial, close other applications using the same port. In ser2net mode, configure the gateway's physical UART baud rate and framing to match the connected GPSDO port. The tuner uses pySerial's `socket://host:port` transport, not a vendor-specific protocol or RFC2217. Use a trusted network; the raw connection does not provide encryption or authentication. The USB-only GPS receiver tunnel is not made available on Serial2 by a TCP gateway.

### Version matching

Use the tuner from the same fork release as the firmware (for example `1.08zz`). On connection the tuner requests `V` and compares the complete version, including the `zz` suffix. A mismatch is shown in the status area and Raw monitor but does not block the connection. Commands or telemetry may be incompatible even if the numeric upstream release matches.

The connection status shows the firmware release, compile timestamp (to minute resolution) and image CRC32, when available. Older banners with build numbers are accepted but the number is ignored. See [Firmware identification](REFERENCE.md#22-firmware-identification) for the meaning of these identifiers.

## 3. Live status and plots

The top status area separates the unit-wide **Discipline** state (Acquiring, Frequency locked or Phase locked) from the active **Algorithm internal state**. These are different indicators.

The plots change with the active discipline algorithm:

| Algorithm | Upper plot | Middle plot |
|---|---|---|
| 0 | Measured phase `dph` (ns), diagnostic only | Control voltage `Vctl` (V) |
| 11 | Phase `dph` (ns) | Detector voltage `Vphase` (V) |
| 12 | Phase error `ph` (ns) | Control voltage `Vctl` (V) |
| 13 | Measured phase `dph` and Kalman estimate `ph` (ns) | Detector voltage `Vphase` (V) |

The bottom plot shows frequency error relative to 10 MHz, using the 1000 s average if reported, otherwise the 100 s average or the reported frequency. The LTIC detector voltage plot includes calibration guides when available.

Phase measurements are relative to the calibrated LTIC anchor; phase lock does not certify absolute UTC alignment of UTCPPS (the front-panel PPS output). Automatic timing compensation uses the measured UTCPPS delay on a compatible receiver and is enabled by default. On an incompatible receiver it is disabled at runtime, with a startup warning; the saved preference is retained. `PPT` in the command box shows or changes the independent persistent automatic/manual settings; no tuning is required for normal operation. Algorithm 0 can report frequency lock only. For Algorithm 0, `dph` shows the measured phase relative to the calibrated LTIC zero when available. Use it to observe PICPPS (the picDIV output) relative to GPSPPS (the GPS receiver output) after arming and during subsequent drift; Algorithm 0 does not actively correct phase. The plot requires valid LTIC calibration and readings. Check the Raw monitor for held or out-of-range measurements.

For Algorithm 13, the thicker estimate trace is drawn behind the measured phase trace. The tuner shifts the estimate overlay by one telemetry sample to align it with the measurement. The estimate is not an independent measurement of output stability.

**Span** selects 1 min, 5 min (default), 15 min, 1 h or all buffered history. **Follow live** keeps the view at the newest sample; dragging or zooming a plot normally turns it off. Re-enable it to return to live viewing. **Clear plots** discards buffered samples and restarts the time axis; it does not clear saved log files.

Plot buffers are capped at 604,800 samples (nominally one week at 1 Hz). Use file logging for long captures rather than relying on the plot buffers. Long plot views are downsampled for display.

## 4. Tuning and calibration

| Tab | Purpose |
|---|---|
| LTIC-Lars (algo 11) | Continuous PI parameters (`LG`, `LD`, `LTC`, `LFD`, `LPL`, `LPF`, `LTK`, `LTR`). |
| Multi-level (algo 12) | `MG`, `MR`, `MF`, `MFT` and eleven phase limits from 2 s to 2048 s; **Send limits** writes the full table and `ML` lists it. |
| Kalman (algo 13) | `KR`, `KQ`, `KT`, `KC`, `KF` and **List state (KL)**. Read settings manually; writes require Algorithm 13 to be active and the firmware saves them when changed. |
| Calibration | LTIC calibration values and polarity, `LL` readback, **Run CT** and **Read K (DAC)** for OCXO plant calibration. |
| Raw monitor | Received serial text, logging and timezone table generation. |
| Help | Firmware command guide. `H` on the running firmware is authoritative. |

On connection the tuner reads the LTIC calibration, Algorithm 11 parameters and Algorithm 12 parameters/limits. Algorithm 13 settings and plant gain `K` are read on demand using their own controls. Read back the current settings before editing; do not assume an unpopulated field reflects the board's value.

**Set** or **Apply** sends the command immediately. Algorithms 11–13 must be active before writing their respective parameters. Accepted changes are saved automatically, including individual Algorithm 12 limits; check the reply in Raw monitor for success or failure. No separate save is required. The reserved `LTO` parameter is not used by the current Algorithm 11 control loop and has no tuning control in the GUI.

`CT` measures and saves the OCXO plant gain. To recalibrate LTIC sensitivity and range, send `LC` through the manual command box. This retains the existing anchor (or determines one automatically if no valid calibration exists). Use `LC R` only to deliberately determine a new anchor. The firmware saves a passing calibration and preserves a previous valid result on failure. Check the `LOG1 [CAL]` result and use `LL` for LTIC readback. With digital capture enabled, the same LC sweep also saves the available digital PPS timing calibration; enter `PPL` in the command box to read it separately. See [Calibration](MANUAL.md#4-calibration) before doing so. Manual `LNV` and `LRV` edits update RAM directly, while `LRN` and `LPOL` request a save of the shared hardware-calibration record, which can also include earlier manual edits. Changing those values invalidates the optional RC timing model and digital timing calibration in RAM. Manual LTIC calibration writes are rejected while CT or LC is pending or running, including saving and failure recovery. Read-only queries remain available. Prefer LC over manual calibration edits. A missing UTCPPS measurement required for automatic compensation triggers LC automatically; failed digital fits do not invalidate valid analog calibration. Timing changes pause discipline, discard transition counts and require fresh frequency qualification.

Algorithm 0 has no dedicated tuning tab. Use the command box for other supported firmware commands. Enter a command and press Enter or **Send**. The quick buttons **LL**, **H**, **RP** and **RR** read LTIC calibration, show firmware help, pause periodic reports and resume them respectively. Pausing reports does not stop discipline or lock-state qualification; live plots and periodic telemetry logging receive no new samples until reports resume. Discrete `LOG1` events, including GPS loss, qualified restoration and return to control, remain visible in Raw monitor and the full text log.

## 5. Logging and privacy

In Raw monitor, choose a format and press **Start logging**:

| Format | Contents |
|---|---|
| Full log | All received text lines, including telemetry and CLI replies (`.log`). |
| CSV only | Selected telemetry fields for analysis (`.csv`). |
| Both | Both file formats from the same capture. |

Files are created next to the script in `tools/`, with names such as `gpsdo_YYYY-MM-DD_HH-MM-SS.log`. Logging is continuous and line-buffered; it is not a dump of the visible monitor or plots. Press **Stop logging** to close files and flush the final CSV row. Format and privacy options are fixed for the duration of each capture.

**Redact position** is enabled by default. It replaces recognized latitude, longitude and altitude telemetry in the saved text log, while leaving satellite count and HDOP/TIME information intact. The live monitor is not redacted. CSV has no coordinate columns. Review files before sharing: other text or commands could still contain sensitive information.

### CSV data

The current column order is:

```text
utc,up_s,algo,state,dph_ns,cpu_pct,qerr_ns,vphase_v,pwm,f10,f100,
ph_ns,level,corr,sig_ns,zc,bmp_c,sat,hdop
```

Rows are assembled from received telemetry blocks, normally one per second. Empty cells mean a field was absent, not zero. `state` is the algorithm's internal state, `bmp_c` is the enclosure temperature (legacy column name), and `f10`/`f100` are frequency averages in Hz. `ph_ns` depends on the algorithm. HDOP may contain `TIME` rather than a number. UTC and uptime are recorded as received; use valid receiver UTC for absolute time analysis.

The CSV begins with two comment lines before the header. For pandas, use `pandas.read_csv(path, comment="#")`. Use the full text log when investigating a field or event not included in the CSV.

## 6. Timezone table generation

**Generate tz_table.h** in Raw monitor creates `tools/tz_table.h` from available compiled IANA timezone data on the computer. If no data is available, install the optional package with `python -m pip install tzdata`. The generator uses system zoneinfo data when available, or the package as a fallback. Generation does not change the running firmware; review and integrate the generated header into the firmware source before rebuilding and uploading.

## 7. Limitations and troubleshooting

- The tuner is a monitoring and tuning aid, not an independent frequency or phase measurement instrument. It displays values reported by the GPSDO at approximately 1 Hz and cannot resolve fast jitter or disturbances between samples.
- Plot history is stored in memory. Closing the tuner loses unsaved plot history. Raw monitor is limited to roughly 1,500–2,500 received lines; continuous logging is independent of these display limits.
- Use normal human-readable telemetry (`RH`, resume with `RR` if paused) for live parsing and CSV logging. The tuner also understands some older telemetry formats, but compatibility with older or upstream firmware is not guaranteed.
- If a field is missing or a command fails, check the raw reply, the active algorithm and the firmware version. A display or parsing problem does not change the underlying firmware measurement.

## Credits

Based on the upstream [GPSDO tuner](https://github.com/jmnlabs/GPSDO_FreeRTOS), inspired by lucido's `GPSDO_log.py`. See [README.md](README.md) for the firmware and algorithm contributors.
