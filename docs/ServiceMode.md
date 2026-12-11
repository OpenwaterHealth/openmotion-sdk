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
| Console power | the 16 supply monitor channels: 8 rail voltages and the main input voltage against limits, 7 currents recorded; the one readable power-good input (seed supply) |
| Console thermal | three board temperatures; fans driven at 100 % and each tachometer read (fan 1, 2, 3 = connectors J18, J10, J6); TEC status, laser temperature, target, cooler current and voltage |
| Laser electronics | FPGA attestation, trigger interlocks, EE / OPT safety status before and after firing |
| Each sensor module | USB link, ping, firmware, serial, processor ID, how the last session ended; I2C health scan from cameras off (bus switch, IMU, 8 cameras, 8 camera FPGAs); accelerometer at rest reads 1 g; module temperature; fan output |
| Each camera | power, setup (FPGA programmed and registers loaded), security UID, AVDD / DOVDD / DVDD from the on-die monitor, die temperature |
| Laser scan (5 s) | laser settings loaded and verified (the console's safety checks must pass); scan ran; FSYNC and LSYNC pulse counts; laser photodiode current during laser pulses and during dark slots; per camera: frames received, frames missing, level with the laser off, laser light seen (light frames minus the scan's dark frame) |

When the laser is not fired (`--no-laser`, or the console keeps it locked, for
example because the unit holds no safety record), there is no scan at all. The
cameras take their frame timing from the console's trigger, and starting the
trigger fires the laser. (`ScanRequest.disable_laser` only changes the frame
sync source; the scan still starts the console trigger with the laser
enabled.) The scan checks, camera pictures included, are then NOT TESTED.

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
judging it.

| Check | Limit | Source |
|---|---|---|
| Console logic supply | 5.3 V ±10 % | schematic nominal (LTM8053, sheet 4) |
| TEC supply | 5.0 V ±10 % | schematic nominal (LT1085-5; the net is named `3V3_TEC_VSNS`) |
| EE / OPT safety supplies | 5.0 V / 6.0 V ±10 % | schematic nominal |
| Seed supply, positive / negative | +8.8 V ±10 % / −8.8 V ±15 % | schematic nominal |
| TA supply, positive / negative | +12 V ±10 % / −11.48 V ±15 % | schematic nominal |
| Main power input | 11.0 to 26.4 V | the input takes a 12 V to 24 V supply |
| Supply currents | recorded only | they depend on what the unit is doing |
| Power-good, seed supply | good | the only power-good input that can be read (below) |
| Board temperatures | 15 to 70 °C processor, 15 to 60 °C safety and TA areas | `scripts/hardware_unit_test.py` (TR-00052 s4.3) |
| Fans | at least 4000 RPM at 100 % | `scripts/hardware_unit_test.py` |
| Laser temperature | 10 to 40 °C, cooler not tripped | console firmware `safety_envelope.h` |
| Accelerometer at rest | 0.8 to 1.2 g | ICM-20948 at ±16 g, 2048 LSB/g |
| Camera AVDD / DOVDD / DVDD | 2.8 / 1.8 / 1.2 V ±10 % | sensor nominal |
| Camera temperature | 10 to 75 °C | |
| Frames per camera | at least 95 % of 40 frames/s, none missing | |
| Laser light at a camera | at least 10 above the laser-off level | a floor for "sees the laser at all"; a healthy bench unit on the phantom read 57 to 204 depending on the camera |
| Laser monitor photodiode | recorded only | on the bench it read the same in the laser-off frame as during pulses (769 vs 781 mA), so it does not yet tell a firing laser from a dark one |
| Trigger pulses | at least 90 % of 40 per second | bench: 204 camera and 204 laser pulses in a 5 s scan |

The voltage windows are the schematic's nominal values with a tolerance chosen
from one bench unit (the negative rails read 5 to 7 % low there, through their
inverting sense amplifier). They are provisional until the electrical owner
confirms them.

### Console supply monitor: what the bench run corrected

- **Channel order.** `read_pdu_mon()` index is not the ADC channel number. The
  console firmware builds the ADS7828 channel-select bits by reversing the
  3-bit index (`ads7828.c`), which samples the channels in the order
  0, 1, 4, 5, 2, 3, 6, 7 on both ADCs. `CONSOLE_SUPPLIES` carries the index
  that really holds each net.
- **Scaling.** Positive rails: 100k/10k divider, rail = 11 × ADC volts.
  Negative rails: inverting ×0.1 amplifier, rail = −10 × ADC volts. Currents:
  5 mΩ shunt and a 50 V/V amplifier, 0.25 V per amp.
- **Power-good.** On board 700-00010 rev 0.5 only `SEED_POS_PWR_PG` has a
  pull-up at the PCA9535. The other power-good inputs float (no pull-up on an
  open-drain output, or the net is not connected), so their bits mean nothing
  and are not judged; the raw input word is recorded. The measured voltages
  are the check of those rails.
- **Fans.** The firmware's fan 1, 2, 3 are the tachometers of connectors J18,
  J10 and J6. Connector J19 has no speed reading.

## Code

| Module | What |
|---|---|
| `omotion/scripts/service_mode.py` | the operator entry point |
| `omotion/service/checks.py` | `ServiceRunner`, the limits, the frame sink |
| `omotion/service/model.py` | the result model (`Check`, `Section`, `ServiceReport`) |
| `omotion/service/report.py` | the HTML / text / CSV / JSON writers |
| `tests/test_service_mode.py` | a simulated unit; each test breaks one thing |
