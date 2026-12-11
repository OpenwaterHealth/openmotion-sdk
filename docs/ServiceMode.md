# Service Mode

One-shot electrical and functional test of a whole unit, for service and RMA.
It checks everything the unit can measure about itself and writes a report a
repair technician can read without knowing the design. It asks no questions.

```powershell
python -m omotion.scripts.service_mode --output-dir service_out
```

In the test app it is the Procedures pane entry **Service Mode (full
self-test)**: pick it, press Start, wait about two minutes.

## Setup

- Console powered and on USB; both sensor modules plugged into the console.
- Sensor modules lying still on the phantom. The laser fires for about 5 s,
  and the "laser light seen" check needs the cameras to see it.
- Every other program that talks to the unit closed (USB access is exclusive).

## What is checked

| Part | Checks |
|---|---|
| Console | USB link, ping, firmware version, image type, serial number, processor ID, board revision, usage counters, stored settings readable |
| Console chips | the firmware's I2C health scan (both bus switches, seed setup port, PCA9535, both ADS7828, ADS7924, MAX6663, three MAX31875, the TA / seed / EE / OPT FPGAs) and each FPGA's program version |
| Console power | the 10 power-good inputs of the PCA9535; the 16 supply monitor channels (8 voltages, 6 currents, the 12 V main voltage and current) |
| Console thermal | three board temperatures; fans driven at 100 % and each tachometer read; TEC status, laser temperature, target, cooler current and voltage |
| Laser electronics | FPGA attestation, trigger interlocks, EE / OPT safety status before and after firing |
| Each sensor module | USB link, ping, firmware, serial, processor ID, how the last session ended; I2C health scan (bus switch, IMU, 8 cameras, 8 camera FPGAs); accelerometer at rest reads 1 g; module temperature; fan output |
| Each camera | power, setup (FPGA programmed and registers loaded), security UID, AVDD / DOVDD / DVDD from the on-die monitor, die temperature |
| Laser scan (5 s) | laser settings loaded and verified; scan ran; FSYNC and LSYNC pulse counts; laser photodiode current during laser pulses and during dark slots; per camera: frames received, frames missing, level with the laser off, laser light seen (light frames minus the scan's dark frame) |

## Results

Every check is one row with a result, the measured value, the allowed range,
and for a problem what it means and what to do.

| Result | Meaning |
|---|---|
| PASS | inside the allowed range |
| FAIL | outside the allowed range, or the part did not answer |
| NOT TESTED | could not run because an earlier check failed (or `--no-laser`) |
| WARNING | not a fault by itself, but someone must look at it (no serial number stored) |
| INFO | recorded; there is no limit |

The run is **PASS** only when nothing failed and nothing was left untested.
Exit code 0 on PASS, 1 otherwise. A read that fails becomes a FAIL row and
the run carries on, so one dead part does not hide the state of the others.

## Report files

Written to `<output-dir>/service-<run id>/`, named
`<console serial>-service-report-<run id>`:

| File | For |
|---|---|
| `.html` | reading and printing: the result, the problems with what to do, then every check. One self-contained file, safe to e-mail or attach to an RMA. |
| `.txt` | the same content as plain text, for a ticket |
| `.csv` | the check table, for a spreadsheet |
| `.json` | the same rows with raw values (`openmotion.service_report/1`), for a database |

## What the run changes

Nothing is written to the unit: no settings, calibration or firmware. The run
does leave the cameras powered and configured and the console fans at 100 %
(the report lists this under "How the unit was left").

## Options

| Option | Effect |
|---|---|
| `--sensors both\|left\|right\|none` | which sensor modules belong to the unit under test (default both). A listed module that is not connected is a failure. |
| `--no-laser` | do not fire the laser. The scan checks are NOT TESTED, so the result is FAIL. |
| `--scan-seconds N` | length of the laser scan, 2 to 60 (default 5) |
| `--operator NAME` | name in the report (default: the logged-in user) |

## Limits

All thresholds are in `omotion.service.checks.ServiceLimits` and
`CONSOLE_SUPPLIES`. A limit left as `None` records the value as INFO without
judging it. Sources:

- supply monitor and power-good channel map: Console Board Schematic DVT-1B
  (700-00010 rev 0.5), sheet 15;
- board temperature windows, fan speed and minimum RPM, laser temperature
  trip: `scripts/hardware_unit_test.py` (TR-00052 s4.3, console firmware
  `safety_envelope.h`);
- scan: 40 frames/s, at least 95 % of the expected frames and none missing.

## Code

| Module | What |
|---|---|
| `omotion/scripts/service_mode.py` | the operator entry point |
| `omotion/service/checks.py` | `ServiceRunner`, the limits, the frame sink |
| `omotion/service/model.py` | the result model (`Check`, `Section`, `ServiceReport`) |
| `omotion/service/report.py` | the HTML / text / CSV / JSON writers |
| `tests/test_service_mode.py` | a simulated unit; each test breaks one thing |
