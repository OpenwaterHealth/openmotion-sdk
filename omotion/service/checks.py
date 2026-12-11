"""Service Mode checks: every electrical and functional test of a unit.

:class:`ServiceRunner` walks a started :class:`omotion.MotionInterface`
through the console, each sensor module, the cameras and one short laser
scan, and returns a :class:`omotion.service.model.ServiceReport`. Nothing is
written to the unit: no configuration, calibration or firmware is changed.
What the run does change, and leaves that way, is listed in the report
(cameras powered and configured, console fan at full speed).

Each check is self-contained and never raises: a read that fails becomes a
FAIL row saying so, and the run carries on, so one dead part does not hide
the state of the others. Limits live in :class:`ServiceLimits` and
:data:`CONSOLE_SUPPLIES`; a ``None`` limit records the value without judging
it.

Sources for the numbers:

* console power monitor channels and scaling: Console Board Schematic DVT-1B
  (700-00010 rev 0.5) sheet 15, two ADS7828 at 0x48 (voltages) and 0x4B
  (currents), in the order the console firmware samples them;
* board temperature windows, fan speed and the laser temperature trip:
  ``scripts/hardware_unit_test.py`` (TR-00052 s4.3, console fw
  ``safety_envelope.h``);
* camera supply rails: OX02C1B on-die voltage monitor.
"""

from __future__ import annotations

import contextlib
import io
import logging
import math
import threading
import time
from dataclasses import dataclass, field
from typing import Any, Callable, Optional

from omotion.config import (
    TRIG_INTERLOCK_CONFIG,
    TRIG_INTERLOCK_FPGA_ATTEST,
    TRIG_INTERLOCK_HOST_LOSS,
    TRIG_INTERLOCK_LASER_SAFETY,
    TRIG_INTERLOCK_LIMITS,
    TRIG_INTERLOCK_SAFETY_UNKNOWN,
    TRIG_INTERLOCK_TEC,
)
from omotion.fpga_attest import ST_DIGEST, ST_READ_FAIL
from omotion.imu_csv import ACCEL_LSB_PER_G
from omotion.console_telemetry_conversions import (
    tec_current_to_amps,
    tec_thermistor_voltage_to_celsius,
    tec_voltage_to_volts,
)

from .model import (
    FAIL,
    INFO,
    PASS,
    SKIP,
    WARN,
    Check,
    Section,
    ServiceReport,
    Unit,
    flag_check,
    info,
    range_check,
    skipped,
)

logger = logging.getLogger("openmotion.sdk.service")

SIDES = ("left", "right")
CAMERAS = 8
FRAME_RATE_HZ = 40.0
#: Frames 1..9 of a scan are warm-up, frame 10 is the first laser-off frame.
SCAN_WARMUP_FRAMES = 9

PART_CONSOLE = "Console"
PART_SENSOR = {"left": "Left sensor module", "right": "Right sensor module"}
PART_SYSTEM = "System (console and sensors together)"

# Console I2C topology (schematic sheet 17: mux 1 channel map).
MUX = 1
CH_PDU, CH_TEMP, CH_EEPROM, CH_TEC = 0, 1, 2, 3
FPGA_ADDR = 0x41
GPIO_EXPANDER_ADDR = 0x20
SAFETY_STATUS_REG = 0x24


@dataclass(frozen=True)
class Fpga:
    key: str
    name: str
    channel: int       # console mux 1 channel
    version_reg: int   # 4 bytes: REV, MINOR, MAJOR, ID


CONSOLE_FPGAS = (
    Fpga("ta", "Laser amplifier (TA) driver", 4, 0x14),
    Fpga("seed", "Seed laser driver", 5, 0x13),
    Fpga("ee", "Laser safety monitor, electrical (EE)", 6, 0x25),
    Fpga("opt", "Laser safety monitor, optical (OPT)", 7, 0x25),
)

#: Bits of the safety monitors' status register, in plain words.
SAFETY_FAULTS = (
    (0x01, "laser current or power above its limit"),
    (0x02, "laser pulse longer or shorter than its limit"),
    (0x04, "laser pulses closer together than their limit"),
)

#: Reasons the console refuses to fire the laser, in plain words.
INTERLOCKS = (
    (TRIG_INTERLOCK_HOST_LOSS, "the connection to the PC was lost"),
    (TRIG_INTERLOCK_LASER_SAFETY, "a laser safety monitor has latched a fault"),
    (TRIG_INTERLOCK_TEC, "the laser over-temperature protection has tripped"),
    (TRIG_INTERLOCK_CONFIG, "the console's stored settings are missing or invalid"),
    (TRIG_INTERLOCK_SAFETY_UNKNOWN, "a laser safety monitor does not answer"),
    (TRIG_INTERLOCK_LIMITS, "a laser safety limit could not be applied"),
    (TRIG_INTERLOCK_FPGA_ATTEST, "the laser chip program check has not passed"),
)

#: Console supply monitor scaling (schematic 700-00010 sheets 3-15).
#: Positive rails: 100k/10k divider, rail = 11 x ADC volts.
#: Negative rails: inverting x0.1 amplifier, rail = -10 x ADC volts.
#: Currents: 0.25 V per amp on every channel.
SUPPLY_POSITIVE_V_PER_ADC_V = 11.0
SUPPLY_NEGATIVE_V_PER_ADC_V = -10.0
SUPPLY_A_PER_ADC_V = 4.0


@dataclass(frozen=True)
class Supply:
    """One channel of the console power monitor (two ADS7828, 16 channels)."""
    index: int                 # 0..15 in the read_pdu_mon() arrays
    key: str
    name: str
    net: str                   # schematic net name, for the engineer
    kind: str                  # "voltage" or "current"
    lo: Optional[float] = None
    hi: Optional[float] = None
    scale: Optional[float] = None   # rail units per ADC volt; None = by kind

    @property
    def unit(self) -> str:
        return "V" if self.kind == "voltage" else "A"

    def convert(self, adc_volts: float) -> float:
        factor = self.scale
        if factor is None:
            factor = (SUPPLY_POSITIVE_V_PER_ADC_V if self.kind == "voltage"
                      else SUPPLY_A_PER_ADC_V)
        return float(adc_volts) * factor


def _window(nominal: float, tolerance: float) -> dict:
    """lo/hi for a rail: nominal +/- tolerance (a fraction), sign-safe."""
    a, b = nominal * (1 - tolerance), nominal * (1 + tolerance)
    return {"lo": round(min(a, b), 2), "hi": round(max(a, b), 2)}


# ``index`` is the position in read_pdu_mon(), which is NOT the ADC channel
# number: the console firmware builds the ADS7828 channel-select bits by
# reversing the 3-bit index (ads7828.c), which samples channels in the order
# 0, 1, 4, 5, 2, 3, 6, 7. So index 2 is ADC channel 4, and so on. Confirmed on
# the bench (index 2 reads the 8.8 V seed rail, not the 5 V EE rail).
#
# Voltage windows are the schematic's nominal +/-10 % (+/-15 % for the two
# negative rails, which are measured through an inverting amplifier and read
# 5-7 % low on the first bench unit). The main input takes a 12 V to 24 V
# supply. Currents depend on what the unit is doing and are recorded only.
CONSOLE_SUPPLIES: tuple[Supply, ...] = (
    Supply(0, "console_v", "Console logic supply voltage (5.3 V)",
           "CONSOLE_VSNS", "voltage", **_window(5.3, 0.10)),
    Supply(1, "tec_v", "Laser cooler (TEC) supply voltage (5 V)",
           "3V3_TEC_VSNS", "voltage", **_window(5.0, 0.10)),
    Supply(4, "ee_v", "Safety monitor (EE) supply voltage (5 V)",
           "EE_VSNS", "voltage", **_window(5.0, 0.10)),
    Supply(5, "opt_v", "Safety monitor (OPT) supply voltage (6 V)",
           "OPT_VSNS", "voltage", **_window(6.0, 0.10)),
    Supply(2, "seed_v", "Seed laser supply voltage, positive (8.8 V)",
           "SEED_VSNS", "voltage", **_window(8.8, 0.10)),
    Supply(3, "seed_neg_v", "Seed laser supply voltage, negative (-8.8 V)",
           "SEED_NEG_VSNS", "voltage", scale=SUPPLY_NEGATIVE_V_PER_ADC_V,
           **_window(-8.8, 0.15)),
    Supply(6, "vta_v", "Laser amplifier (TA) supply voltage, positive (12 V)",
           "VTA_VSNS", "voltage", **_window(12.0, 0.10)),
    Supply(7, "ta_neg_v", "Laser amplifier (TA) supply voltage, negative (-11.5 V)",
           "TA_NEG_VSNS", "voltage", scale=SUPPLY_NEGATIVE_V_PER_ADC_V,
           **_window(-11.48, 0.15)),
    Supply(14, "main_v", "Main power input voltage (12 V to 24 V supply)",
           "12V_MAIN_VSNS", "voltage", lo=11.0, hi=26.4),
    Supply(8, "console_i", "Console logic supply current", "CONSOLE_ISIN", "current"),
    Supply(9, "tec_i", "Laser cooler (TEC) supply current", "3V3_TEC_ISNS", "current"),
    Supply(12, "ee_i", "Safety monitor (EE) supply current", "EE_ISNS", "current"),
    Supply(13, "opt_i", "Safety monitor (OPT) supply current", "OPT_ISNS", "current"),
    Supply(10, "seed_i", "Seed laser supply current", "SEED_ISNS", "current"),
    Supply(11, "vta_i", "Laser amplifier (TA) supply current", "VTA_ISNS", "current"),
    Supply(15, "main_i", "Main power input current", "12V_MAIN_ISNS", "current"),
)

#: Power-good inputs of the console's I/O expander (PCA9535 at 0x20,
#: schematic sheet 15): bit -> (key, plain name, net).
#:
#: On board 700-00010 rev 0.5 (DVT-1B) only SEED_POS_PWR_PG can be read: it is
#: the one input with a pull-up. The other power-good nets either have no
#: pull-up on their open-drain source or are not connected (net-name
#: mismatches), so their bits float and mean nothing. They are listed in
#: POWER_GOOD_UNREADABLE and reported as a raw value only. The supply
#: voltages above are the real check of those rails.
POWER_GOOD_SIGNALS = (
    (5, "seed_pos_pg", "Seed laser supply, positive", "SEED_POS_PWR_PG"),
)
POWER_GOOD_UNREADABLE = (
    (0, "CONSOLE_PG1"), (1, "TEC_PG"), (2, "TA_SEED_MAIN_PG"),
    (3, "EE_PWR_PG"), (4, "OPT_PWR_PG"), (6, "SEED_NEG_PWR_PG"),
    (8, "TA_POS_PWR_PG"), (9, "TA_NEG_PWR_PG"), (10, "CONSOLE_PG2"),
)

#: Console fan number (get_fan_rpm index) -> connector on the main board
#: (console firmware if_commands.c; connector J19 has no speed reading).
FAN_CONNECTORS = {1: "J18", 2: "J10", 3: "J6"}


@dataclass
class ServiceLimits:
    """Every pass/fail threshold of the run. ``None`` = record, do not judge."""

    # Board temperature windows, C (hardware_unit_test.TEMP_LIMITS_C).
    temp_mcu_c: tuple = (15.0, 70.0)
    temp_safety_c: tuple = (15.0, 60.0)
    temp_ta_c: tuple = (15.0, 60.0)
    temp_imu_c: tuple = (15.0, 60.0)
    #: Laser temperature must stay below the console's own trip point.
    laser_temp_c: tuple = (10.0, 40.0)

    # Console fans: driven at fan_test_pct, each tach must reach fan_min_rpm.
    fan_test_pct: int = 100
    fan_min_rpm: int = 4000
    fan_spinup_s: float = 3.0

    # Camera supply rails, V (on-die monitor) and die temperature, C.
    # Nominal 2.8 / 1.8 / 1.2 V, +/-10 %.
    camera_avdd_v: Optional[tuple] = (2.52, 3.08)
    camera_dovdd_v: Optional[tuple] = (1.62, 1.98)
    camera_dvdd_v: Optional[tuple] = (1.08, 1.32)
    camera_temp_c: tuple = (10.0, 75.0)

    # Accelerometer at rest: |a| in g (ICM-20948 at +/-16 g, 2048 LSB/g).
    accel_lsb_per_g: float = ACCEL_LSB_PER_G
    accel_g: Optional[tuple] = (0.8, 1.2)

    # Scan.
    scan_duration_s: float = 5.0
    #: Lowest share of the expected frames a camera may deliver.
    min_frame_fraction: float = 0.95
    #: Most frames a camera may skip inside the scan.
    max_missing_frames: int = 0
    #: Laser light at a camera: mean with the laser minus mean without, DN.
    min_light_dn: Optional[float] = None
    #: Laser output photodiode current during laser pulses, mA.
    min_laser_pdc_ma: Optional[float] = None
    #: Lowest share of the expected trigger pulses the console must count.
    min_trigger_fraction: float = 0.9

    # Console supplies are in CONSOLE_SUPPLIES (per channel).
    supplies: tuple = CONSOLE_SUPPLIES
    #: Expected state of each readable power-good input (POWER_GOOD_SIGNALS);
    #: None records them without judging.
    power_good_expected: Optional[dict] = field(
        default_factory=lambda: {"seed_pos_pg": True})


def _finite(value) -> Optional[float]:
    try:
        number = float(value)
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None


def _quiet(fn: Callable, *args, **kwargs):
    """Call ``fn`` with stdout swallowed (some SDK reads print raw packets)."""
    with contextlib.redirect_stdout(io.StringIO()):
        return fn(*args, **kwargs)


def _version_text(value) -> str:
    text = "" if value is None else str(value).strip()
    return "" if text in ("", "v0.0.0") else text


# ---------------------------------------------------------------------------
# Scan capture: per-camera frame statistics from the raw channel
# ---------------------------------------------------------------------------

@dataclass
class CameraFrames:
    """What one camera delivered during the scan."""
    counts: dict = field(default_factory=dict)       # frame type -> frames
    frame_ids: set = field(default_factory=set)
    light_sum: float = 0.0
    dark_sum: float = 0.0
    temperature_c: Optional[float] = None

    @property
    def total(self) -> int:
        return sum(self.counts.values())

    def mean(self, frame_type: str) -> Optional[float]:
        n = self.counts.get(frame_type, 0)
        if not n:
            return None
        return (self.light_sum if frame_type == "light" else self.dark_sum) / n

    def mean_all(self) -> Optional[float]:
        """Mean over every measured frame (for a scan with the laser off)."""
        n = self.counts.get("light", 0) + self.counts.get("dark", 0)
        return (self.light_sum + self.dark_sum) / n if n else None

    @property
    def missing(self) -> int:
        """Frames skipped between the first and the last frame received."""
        if not self.frame_ids:
            return 0
        return (max(self.frame_ids) - min(self.frame_ids) + 1) - len(self.frame_ids)


def histogram_mean(bins) -> Optional[float]:
    """Mean pixel value (DN) of one 1024-bin histogram, None if it is empty."""
    total = 0
    weighted = 0
    for value, count in enumerate(bins):
        count = int(count)
        total += count
        weighted += value * count
    return weighted / total if total else None


class FrameStatsSink:
    """Pipeline sink on the ``raw`` channel: counts and means per camera.

    The raw channel carries every frame as received, already labelled
    warm-up / dark (laser off) / light (laser on) by the pipeline.
    """

    channels = frozenset({"raw"})

    def __init__(self) -> None:
        self.cameras: dict[tuple[str, int], CameraFrames] = {}

    def on_scan_start(self, meta) -> None:
        self.cameras.clear()

    def consume(self, channel: str, batch) -> None:
        if channel != "raw":
            return
        abs_ids = getattr(batch, "abs_frame_ids", None)
        temps = getattr(batch, "temperature_c", None)
        for i, side_idx, cam_id, frame_type in batch.iter_rows():
            if side_idx not in (0, 1) or frame_type == "stale":
                continue
            cam = self.cameras.setdefault((SIDES[side_idx], cam_id), CameraFrames())
            cam.counts[frame_type] = cam.counts.get(frame_type, 0) + 1
            if abs_ids is not None:
                cam.frame_ids.add(int(abs_ids[i]))
            if frame_type in ("light", "dark"):
                mean = histogram_mean(batch.raw_histograms[i, side_idx, cam_id, :])
                if mean is not None:
                    if frame_type == "light":
                        cam.light_sum += mean
                    else:
                        cam.dark_sum += mean
            if temps is not None:
                value = _finite(temps[i, side_idx, cam_id])
                if value is not None:
                    cam.temperature_c = value

    def on_complete(self) -> None:
        pass


@dataclass
class ScanCapture:
    """Everything measured during the one laser scan."""
    started: bool = False
    error: str = ""
    duration_s: float = 0.0
    laser: bool = True                                # False: camera-only scan
    cameras: dict = field(default_factory=dict)       # (side, cam) -> CameraFrames
    pdc_light_ma: list = field(default_factory=list)
    pdc_dark_ma: list = field(default_factory=list)
    fsync_pulses: Optional[int] = None
    lsync_pulses: Optional[int] = None


# ---------------------------------------------------------------------------
# The runner
# ---------------------------------------------------------------------------

class ServiceRunner:
    """Runs every check against a started ``MotionInterface``.

    Args:
        iface: started interface (``console``, ``left``, ``right``,
            ``scan_workflow``, ``start_configure_camera_sensors``,
            ``apply_laser_power``).
        sides: sensor modules that are part of the unit under test. A module
            listed here that is not connected is a failure.
        limits: thresholds; defaults to :class:`ServiceLimits`.
        say: prints an operator line.
        detail: prints an engineer-facing line (hidden unless Verbose).
        laser: False skips everything that fires the laser.
        sleep: injectable for tests.
    """

    READY_TIMEOUT_S = 20.0
    CONFIGURE_TIMEOUT_S = 120.0
    ATTEST_TIMEOUT_S = 15.0
    STEPS = 6

    def __init__(self, iface, *, sides=SIDES, limits: Optional[ServiceLimits] = None,
                 say: Callable[[str], None] = print,
                 detail: Optional[Callable[[str], None]] = None,
                 laser: bool = True,
                 sleep: Callable[[float], None] = time.sleep,
                 clock: Callable[[], float] = time.monotonic) -> None:
        self.iface = iface
        self.sides = tuple(s for s in SIDES if s in sides)
        self.limits = limits or ServiceLimits()
        self._say = say
        self._detail = detail or (lambda message: None)
        self._laser = laser
        self._sleep = sleep
        self._clock = clock
        self.report = ServiceReport()
        self.left_as: list[str] = []
        self._console_ok = False
        self._sensor_ok: dict[str, bool] = {}
        self._cameras_ready: dict[str, int] = {}      # side -> mask of usable cameras
        self._step = 0

    # ── plumbing ────────────────────────────────────────────────────────

    def _next_step(self, text: str) -> None:
        self._step += 1
        self._say(f"Step {self._step} of {self.STEPS}: {text}")

    def _section(self, key: str, title: str, part: str, intro: str = "") -> Section:
        return self.report.section(key, title, part, intro)

    def _close(self, section: Section) -> None:
        """Print the one-line outcome of a finished section, and its problems."""
        counts = ", ".join(
            f"{section.count(s)} {label}" for s, label in (
                (PASS, "passed"), (FAIL, "failed"), (SKIP, "not tested"),
                (WARN, "warnings")) if section.count(s))
        self._say(f"  {section.status:<10} {section.part}: {section.title}"
                  + (f" ({counts})" if counts else ""))
        for check in section.checks:
            line = f"{check.status}: {check.name}"
            if check.measured:
                line += f" = {check.measured}"
            if check.allowed:
                line += f" (allowed: {check.allowed})"
            if check.status in (FAIL, SKIP, WARN):
                self._say(f"      {line}")
                if check.note:
                    self._say(f"        {check.note}")
            else:
                self._detail(line)

    def _guard(self, section: Section, key: str, name: str, fn: Callable[[], Any]) -> Any:
        """Run one check body; an exception becomes a FAIL row, never a crash."""
        try:
            return fn()
        except Exception as exc:  # noqa: BLE001 - every failure is a result
            logger.debug("service check %s raised", key, exc_info=True)
            section.add(Check(key, name, FAIL, "no reading", "",
                              f"The test could not be completed: {exc}"))
            return None

    def _skip_section(self, key: str, title: str, part: str, reason: str) -> None:
        section = self._section(key, title, part)
        section.add(skipped(f"{key}.all", title, reason))
        self._close(section)

    # ── run ─────────────────────────────────────────────────────────────

    def run(self) -> ServiceReport:
        self._next_step("Finding the console and the sensor modules ...")
        self._connect()

        self._next_step("Checking the console: supplies, chips, fans, laser "
                        "electronics ...")
        self._console_checks()

        self._next_step("Checking the sensor modules ...")
        for side in self.sides:
            self._sensor_checks(side)

        self._next_step("Turning on and checking the cameras. This can take "
                        "one minute ...")
        self._camera_checks()

        self._next_step("Running a short scan with the laser ON ...")
        self._scan_checks()

        self._next_step("Final safety checks ...")
        self._final_checks()
        return self.report

    # ── step 1: connection and identity ─────────────────────────────────

    def _connect(self) -> None:
        iface = self.iface
        deadline = self._clock() + self.READY_TIMEOUT_S
        while self._clock() < deadline:
            states = self._connected()
            if states["console"] and all(states[s] for s in self.sides):
                break
            self._sleep(0.5)
        states = self._connected()
        self._console_ok = states["console"]
        self._sensor_ok = {s: states[s] for s in self.sides}

        self._identify("console", PART_CONSOLE, iface.console, self._console_ok)
        for side in self.sides:
            self._identify(side, PART_SENSOR[side], getattr(iface, side),
                           self._sensor_ok[side])

    def _connected(self) -> dict:
        try:
            console, left, right = self.iface.is_device_connected()
        except Exception:  # noqa: BLE001
            console = left = right = False
        return {"console": bool(console), "left": bool(left), "right": bool(right)}

    def _identify(self, key: str, part: str, device, connected: bool) -> None:
        section = self._section(
            f"{key}.identity", "Connection and identity", part,
            "The part answers over USB and reports who it is.")
        unit = Unit(part=part, connected=connected)
        self.report.units.append(unit)
        cable = ("USB cable to the PC" if key == "console"
                 else "sensor cable to the console")
        section.add(flag_check(
            f"{key}.connected", "Detected over USB", connected,
            good="detected", bad="NOT DETECTED", expected="detected",
            note=f"The {part.lower()} did not appear on USB. Check its power, "
                 f"the {cable} and the USB driver, then run again. If it still "
                 "does not appear, the part cannot communicate."))
        if not connected:
            self._close(section)
            return

        def ping():
            section.add(flag_check(
                f"{key}.ping", "Answers a test message", bool(device.ping()),
                good="answered", bad="NO ANSWER",
                note="The part is on USB but its processor does not answer."))
        self._guard(section, f"{key}.ping", "Answers a test message", ping)

        def version():
            text = _version_text(device.get_version())
            unit.firmware = text
            section.add(Check(f"{key}.firmware", "Firmware version",
                              INFO if text else FAIL, text or "no reading", "",
                              "" if text else "The firmware version could not "
                              "be read.", text or None))
        self._guard(section, f"{key}.firmware", "Firmware version", version)

        def serial():
            text = (device.read_serial_number() or "").strip()
            unit.serial = text
            section.add(Check(
                f"{key}.serial", "Serial number",
                INFO if text else WARN, text or "not programmed", "",
                "" if text else "No serial number is stored in this part. "
                "Record the serial number from its label.", text or None))
        self._guard(section, f"{key}.serial", "Serial number", serial)

        def hardware_id():
            text = device.get_hardware_id()
            if isinstance(text, (bytes, bytearray)):
                text = bytes(text).hex()
            unit.hardware_id = text or ""
            section.add(Check(
                f"{key}.hardware_id", "Processor ID", INFO if text else FAIL,
                text or "no reading", "",
                "" if text else "The processor ID could not be read.", text))
        self._guard(section, f"{key}.hardware_id", "Processor ID", hardware_id)

        if key == "console":
            self._console_identity(section, unit)
        else:
            self._sensor_identity(section, unit, device, key)
        self._close(section)

    def _console_identity(self, section: Section, unit: Unit) -> None:
        console = self.iface.console

        def boot():
            boot_info = console.get_boot_info()
            if boot_info is None:
                section.add(info("console.image", "Firmware image type",
                                 "not reported by this firmware"))
                return
            factory = boot_info.factory_image
            image = ("not reported" if factory is None
                     else "Factory" if factory else "Release")
            unit.extra["image"] = image
            section.add(info("console.image", "Firmware image type", image))
            mode = getattr(boot_info.boot_mode, "name", str(boot_info.boot_mode))
            section.add(info("console.boot_mode", "Start-up mode",
                             mode.replace("_", " ").lower()))
        self._guard(section, "console.image", "Firmware image type", boot)

        def board():
            board_id = console.read_board_id()
            unit.extra["board_id"] = board_id
            section.add(info("console.board_id", "Board revision ID", board_id))
        self._guard(section, "console.board_id", "Board revision ID", board)

        def odometer():
            minutes = console.get_system_odometer_minutes()
            pulses = console.get_laser_odometer_pulses()
            section.add(info(
                "console.hours", "Total powered-on time",
                "not reported" if minutes is None else f"{minutes / 60.0:.1f} hours"))
            section.add(info(
                "console.laser_pulses", "Total laser pulses fired",
                "not reported" if pulses is None else f"{pulses:,}"))
        self._guard(section, "console.hours", "Usage counters", odometer)

        def config():
            cfg = console.read_config()
            section.add(flag_check(
                "console.config", "Stored settings can be read", cfg is not None,
                good="readable", bad="NOT READABLE",
                note="The console's stored settings could not be read. Its "
                     "settings memory may be blank or damaged."))
        self._guard(section, "console.config", "Stored settings can be read", config)

    def _sensor_identity(self, section: Section, unit: Unit, sensor, side: str) -> None:
        def history():
            record = sensor.get_reset_history()
            if record is None:
                section.add(info(f"{side}.last_shutdown", "How the last session ended",
                                 "not reported by this firmware"))
                return
            from omotion.reset_history import describe_shutdown
            section.add(info(f"{side}.last_shutdown", "How the last session ended",
                             describe_shutdown(record)))
            section.add(info(f"{side}.boot_count", "Restarts since power-on",
                             record.get("boot_count")))
        self._guard(section, f"{side}.last_shutdown", "How the last session ended",
                    history)

    # ── step 2: console ─────────────────────────────────────────────────

    def _console_checks(self) -> None:
        if not self._console_ok:
            self._skip_section("console.all", "Console electrical checks",
                               PART_CONSOLE, "The console is not connected.")
            return
        self._console_i2c()
        self._console_power_good()
        self._console_supplies()
        self._console_temperatures()
        self._console_fans()
        self._console_tec()
        self._console_laser_electronics()

    def _console_i2c(self) -> None:
        console = self.iface.console
        section = self._section(
            "console.chips", "Chips on the console board", PART_CONSOLE,
            "Every chip on the console's internal buses must answer. A chip "
            "that does not answer is faulty, not powered, or not soldered.")
        note = ("This chip does not answer. The console main board needs "
                "repair or replacement.")

        def health():
            snapshot = console.get_i2c_health(rescan=True)
            if snapshot is None:
                section.add(Check("console.chips.scan", "Chip scan", FAIL,
                                  "no reading", "",
                                  "The console did not report its chip scan "
                                  "(old firmware, or a communication fault)."))
                return
            rows = [
                ("mux0", "Bus switch 1 (TCA9548)", snapshot.get("mux0")),
                ("mux1", "Bus switch 2 (TCA9548)", snapshot.get("mux1")),
                ("seed_cfg_fpga", "Seed laser driver, setup port",
                 snapshot.get("seed_cfg_fpga")),
                ("gpio_exp", "Power-status reader (PCA9535)", snapshot.get("gpio_exp")),
                ("pdu_adc0", "Supply voltage monitor (ADS7828)", snapshot.get("pdu_adc0")),
                ("pdu_adc1", "Supply current monitor (ADS7828)", snapshot.get("pdu_adc1")),
                ("tec_adc", "Laser cooler monitor (ADS7924)", snapshot.get("tec_adc")),
                ("fan", "Fan controller (MAX6663)", snapshot.get("fan")),
            ]
            temps = list(snapshot.get("temps") or [])
            for i, label in enumerate(("processor", "safety area", "laser amplifier")):
                rows.append((f"temp{i + 1}",
                             f"Temperature sensor {i + 1}, {label} (MAX31875)",
                             temps[i] if i < len(temps) else None))
            fpgas = snapshot.get("fpgas") or {}
            for fpga in CONSOLE_FPGAS:
                rows.append((f"fpga_{fpga.key}", f"{fpga.name} chip",
                             fpgas.get(fpga.key)))
            for key, name, present in rows:
                section.add(flag_check(
                    f"console.chips.{key}", name,
                    None if present is None else bool(present),
                    good="answers", bad="NO ANSWER", expected="answers", note=note))
        self._guard(section, "console.chips.scan", "Chip scan", health)

        def versions():
            for fpga in CONSOLE_FPGAS:
                data, length = console.read_i2c_packet(
                    mux_index=MUX, channel=fpga.channel, device_addr=FPGA_ADDR,
                    reg_addr=fpga.version_reg, read_len=4)
                if data is None or not length or length < 4:
                    section.add(Check(
                        f"console.fpga_version.{fpga.key}",
                        f"{fpga.name} chip, program version", FAIL, "no reading",
                        "", "The chip's program version could not be read."))
                    continue
                rev, minor, major, fpga_id = bytes(data[:4])
                section.add(info(
                    f"console.fpga_version.{fpga.key}",
                    f"{fpga.name} chip, program version",
                    f"{major}.{minor}.{rev} (ID 0x{fpga_id:02X})"))
        self._guard(section, "console.fpga_version", "Laser chip program versions",
                    versions)
        self._close(section)

    def _console_power_good(self) -> None:
        console = self.iface.console
        section = self._section(
            "console.power_good", "Power-good signals", PART_CONSOLE,
            "A power supply on the console board reports whether its "
            "output is in regulation. On this board revision only the seed "
            "laser supply can be read; the other supplies are checked by "
            "their measured voltage.")
        expected = self.limits.power_good_expected

        def read():
            data, length = console.read_i2c_packet(
                mux_index=MUX, channel=CH_PDU, device_addr=GPIO_EXPANDER_ADDR,
                reg_addr=0x00, read_len=2)
            if data is None or not length or length < 2:
                section.add(Check("console.power_good.read", "Power-good signals",
                                  FAIL, "no reading", "",
                                  "The power-status reader did not answer."))
                return
            word = int(data[0]) | (int(data[1]) << 8)
            self._detail(f"power-good inputs raw 0x{word:04X}")
            for bit, key, name, net in POWER_GOOD_SIGNALS:
                state = bool(word & (1 << bit))
                text = "good" if state else "NOT good"
                want = None if expected is None else expected.get(key)
                if want is None:
                    section.add(Check(f"console.power_good.{key}",
                                      f"{name} ({net})", INFO, text, "", "", state))
                else:
                    section.add(flag_check(
                        f"console.power_good.{key}", f"{name} ({net})",
                        state == bool(want), good=text, bad=text,
                        expected="good" if want else "NOT good",
                        note="This supply does not report a good output. The "
                             "console main board needs repair or replacement."))
            section.add(info(
                "console.power_good.raw", "Power-status reader, raw value",
                f"0x{word:04X}"))
        self._guard(section, "console.power_good.read", "Power-good signals", read)
        self._close(section)

    def _console_supplies(self) -> None:
        console = self.iface.console
        section = self._section(
            "console.supplies", "Power supply voltages and currents", PART_CONSOLE,
            "The console measures its own supplies. Values are with the "
            "laser idle.")

        def read():
            mon = _quiet(console.read_pdu_mon)
            if mon is None:
                section.add(Check("console.supplies.read", "Supply monitor", FAIL,
                                  "no reading", "",
                                  "The supply monitor did not answer."))
                return
            self._detail("supply monitor ADC volts: "
                         + ", ".join(f"{v:.4f}" for v in mon.volts))
            for supply in self.limits.supplies:
                adc = _finite(mon.volts[supply.index])
                value = None if adc is None else supply.convert(adc)
                section.add(range_check(
                    f"console.supplies.{supply.key}",
                    f"{supply.name} ({supply.net})", value,
                    lo=supply.lo, hi=supply.hi, unit=supply.unit, decimals=2,
                    note="This supply is out of range. The console main board "
                         "(power section) needs repair or replacement."))
        self._guard(section, "console.supplies.read", "Supply monitor", read)
        self._close(section)

    def _console_temperatures(self) -> None:
        console = self.iface.console
        limits = self.limits
        section = self._section(
            "console.temperatures", "Board temperatures", PART_CONSOLE,
            "Three temperature sensors on the console board. Test at room "
            "temperature.")

        def read():
            t1, t2, t3 = console.get_temperatures()
            for key, name, value, (lo, hi) in (
                ("mcu", "Processor area", t1, limits.temp_mcu_c),
                ("safety", "Safety area", t2, limits.temp_safety_c),
                ("ta", "Laser amplifier area", t3, limits.temp_ta_c),
            ):
                section.add(range_check(
                    f"console.temperature.{key}", f"{name} temperature",
                    _finite(value), lo=lo, hi=hi, unit="C", decimals=1,
                    note="Temperature out of range. Let the unit reach room "
                         "temperature and check the fans; if it repeats, the "
                         "sensor or the board is faulty."))
        self._guard(section, "console.temperature", "Board temperatures", read)
        self._close(section)

    def _console_fans(self) -> None:
        console = self.iface.console
        limits = self.limits
        section = self._section(
            "console.fans", "Fans", PART_CONSOLE,
            f"The fans are driven at {limits.fan_test_pct} % and each one "
            "must report its speed.")

        def run():
            applied = console.set_fan_speed(limits.fan_test_pct)
            if applied != limits.fan_test_pct:
                section.add(Check("console.fans.drive", "Fan speed command", FAIL,
                                  "refused", "accepted",
                                  "The console refused the fan speed command."))
                return
            self.left_as.append(f"console fans at {limits.fan_test_pct} %")
            self._sleep(limits.fan_spinup_s)
            for index in (1, 2, 3):
                rpm = console.get_fan_rpm(index)
                section.add(range_check(
                    f"console.fans.fan{index}",
                    f"Fan {index} speed (connector {FAN_CONNECTORS[index]})",
                    None if rpm is None else float(rpm),
                    lo=float(limits.fan_min_rpm), unit="RPM", decimals=0,
                    note=f"Fan {index} is stopped or slow. Check that it is "
                         f"plugged into connector {FAN_CONNECTORS[index]} and "
                         "turns freely; replace the fan."))
        self._guard(section, "console.fans", "Fans", run)
        self._close(section)

    def _console_tec(self) -> None:
        console = self.iface.console
        limits = self.limits
        section = self._section(
            "console.tec", "Laser temperature control (TEC)", PART_CONSOLE,
            "The laser is held at a fixed temperature by a cooler. The laser "
            "cannot fire while the cooler reports a fault.")

        def run():
            vout, temp_set, current, voltage, good = console.tec_status()
            section.add(flag_check(
                "console.tec.good", "Cooler status", bool(good),
                good="OK", bad="TRIPPED", expected="OK",
                note="The laser over-temperature protection has tripped. Let "
                     "the unit cool and run again; if it repeats, the cooler, "
                     "its sensor or the laser module is faulty."))
            lo, hi = limits.laser_temp_c
            section.add(range_check(
                "console.tec.laser_temp", "Laser temperature",
                _finite(tec_thermistor_voltage_to_celsius(float(vout))),
                lo=lo, hi=hi, unit="C", decimals=1,
                note="The laser temperature is outside its working range. "
                     "The cooler or its temperature sensor is faulty."))
            target = _finite(tec_thermistor_voltage_to_celsius(float(temp_set)))
            section.add(info("console.tec.target_temp", "Laser target temperature",
                             "no reading" if target is None else f"{target:.1f} C"))
            amps = _finite(tec_current_to_amps(float(current)))
            volts = _finite(tec_voltage_to_volts(float(voltage)))
            section.add(info("console.tec.current", "Cooler current",
                             "no reading" if amps is None else f"{amps:.2f} A"))
            section.add(info("console.tec.voltage", "Cooler voltage",
                             "no reading" if volts is None else f"{volts:.2f} V"))
        self._guard(section, "console.tec", "Laser temperature control", run)
        self._close(section)

    def _console_laser_electronics(self) -> None:
        console = self.iface.console
        section = self._section(
            "console.laser_electronics", "Laser electronics, before firing",
            PART_CONSOLE,
            "The laser driver chips hold the right program and no safety "
            "lock-out is active.")

        def attestation():
            report = console.get_fpga_attestation()
            deadline = self._clock() + self.ATTEST_TIMEOUT_S
            while report is not None and not report.done \
                    and self._clock() < deadline:
                self._sleep(0.5)
                report = console.get_fpga_attestation()
            if report is None:
                section.add(info("console.attestation", "Laser chip program check",
                                 "not reported by this firmware"))
                return
            faults = "; ".join(report.faults())
            faulted = [d for d in getattr(report, "devices", ()) if d.faulted]
            if faulted and not any(d.status & (ST_DIGEST | ST_READ_FAIL)
                                   for d in faulted):
                # The chips hold the right program; only the per-unit safety
                # record is missing or invalid. A factory step, not a repair.
                note = ("The console does not hold a valid laser safety record "
                        "for this unit, so it keeps the laser locked. The "
                        "record is stored at the factory after Safety "
                        "Calibration (WI-00015). Run Safety Calibration and "
                        "store its record; no part needs replacing for this.")
            else:
                note = ("A laser safety chip does not hold the expected "
                        "program, or it could not be read. Reprogram the chip; "
                        "if that fails, replace the console main board.")
            section.add(flag_check(
                "console.attestation", "Laser chip program check", report.passed,
                good="passed", bad=f"FAILED ({faults or report.state_name})",
                expected="passed", note=note))
        self._guard(section, "console.attestation", "Laser chip program check",
                    attestation)

        def interlocks():
            boot_info = console.get_boot_info()
            bits = None if boot_info is None else boot_info.interlocks
            if bits is None:
                section.add(info("console.interlocks", "Laser lock-outs",
                                 "not reported by this firmware"))
                return
            reasons = [text for bit, text in INTERLOCKS if bits & bit]
            section.add(flag_check(
                "console.interlocks", "Laser lock-outs", bits == 0,
                good="none active",
                bad="ACTIVE: " + ("; ".join(reasons) or f"0x{bits:02X}"),
                expected="none active",
                note="The console refuses to fire the laser for the reason "
                     "shown. See the failed checks above for the cause."))
        self._guard(section, "console.interlocks", "Laser lock-outs", interlocks)

        self._safety_status(section, "before")
        self._close(section)

    def _safety_status(self, section: Section, when: str) -> None:
        console = self.iface.console
        for fpga in CONSOLE_FPGAS[2:]:
            key = f"console.safety_{fpga.key}.{when}"
            name = f"{fpga.name}: faults {when} the scan"

            def read(fpga=fpga, key=key, name=name):
                data, length = console.read_i2c_packet(
                    mux_index=MUX, channel=fpga.channel, device_addr=FPGA_ADDR,
                    reg_addr=SAFETY_STATUS_REG, read_len=1)
                if data is None or not length:
                    section.add(Check(key, name, FAIL, "no reading", "none",
                                      "The safety monitor did not answer."))
                    return
                status = int(data[0]) & 0x07
                faults = [text for bit, text in SAFETY_FAULTS if status & bit]
                section.add(flag_check(
                    key, name, not faults, good="none",
                    bad="; ".join(faults), expected="none",
                    note="The safety monitor has shut the laser down. If this "
                         "repeats after a power cycle, the laser driver or "
                         "the console main board is faulty."))
            self._guard(section, key, name, read)

    # ── step 3: sensor modules ──────────────────────────────────────────

    def _sensor_checks(self, side: str) -> None:
        part = PART_SENSOR[side]
        if not self._sensor_ok.get(side):
            self._skip_section(f"{side}.all", "Sensor module electrical checks",
                               part, f"The {part.lower()} is not connected.")
            return
        sensor = getattr(self.iface, side)
        limits = self.limits

        section = self._section(
            f"{side}.chips", "Chips in the sensor module", part,
            "The motion sensor, the bus switch, and each of the 8 cameras and "
            "its image chip must answer.")

        def health():
            snapshot = sensor.get_i2c_health(rescan=True)
            if snapshot is None:
                section.add(Check(f"{side}.chips.scan", "Chip scan", FAIL,
                                  "no reading", "",
                                  "The sensor module did not report its chip "
                                  "scan (old firmware, or a communication "
                                  "fault)."))
                return
            module_note = ("This chip does not answer. The sensor module "
                           "needs repair or replacement.")
            section.add(flag_check(f"{side}.chips.mux", "Bus switch (TCA9548)",
                                   bool(snapshot.get("mux")), good="answers",
                                   bad="NO ANSWER", note=module_note))
            section.add(flag_check(f"{side}.chips.imu", "Motion sensor (ICM-20948)",
                                   bool(snapshot.get("imu")), good="answers",
                                   bad="NO ANSWER", note=module_note))
            cameras = list(snapshot.get("cameras") or [])
            fpgas = list(snapshot.get("fpgas") or [])
            for cam in range(CAMERAS):
                cam_note = (f"Camera {cam + 1} of the {part.lower()} does not "
                            "answer. Replace the camera or the sensor module.")
                section.add(flag_check(
                    f"{side}.chips.camera{cam + 1}", f"Camera {cam + 1} image sensor",
                    bool(cameras[cam]) if cam < len(cameras) else None,
                    good="answers", bad="NO ANSWER", note=cam_note))
                section.add(flag_check(
                    f"{side}.chips.camera{cam + 1}_fpga", f"Camera {cam + 1} image chip",
                    bool(fpgas[cam]) if cam < len(fpgas) else None,
                    good="answers", bad="NO ANSWER", note=cam_note))
        self._guard(section, f"{side}.chips.scan", "Chip scan", health)
        self._close(section)

        section = self._section(
            f"{side}.motion", "Motion sensor and fan", part,
            "The module's motion sensor gives sensible readings while the "
            "module lies still.")

        def imu():
            accel = list(sensor.imu_get_accelerometer())
            if not any(accel):          # not started by the firmware yet
                sensor.imu_init()
                sensor.imu_on()
                accel = list(sensor.imu_get_accelerometer())
            magnitude = math.sqrt(sum(float(a) ** 2 for a in accel)) \
                / limits.accel_lsb_per_g
            lo, hi = limits.accel_g if limits.accel_g else (None, None)
            section.add(range_check(
                f"{side}.imu.gravity", "Gravity measured by the motion sensor",
                magnitude, lo=lo, hi=hi, unit="g", decimals=2,
                note="A still module must measure about 1 g. Keep the module "
                     "still and run again; if it repeats, the motion sensor "
                     "is faulty."))
            self._detail(f"{side} accelerometer raw {accel}")
            lo, hi = limits.temp_imu_c
            section.add(range_check(
                f"{side}.imu.temperature", "Sensor module temperature",
                _finite(sensor.imu_get_temperature()), lo=lo, hi=hi, unit="C",
                decimals=1,
                note="Temperature out of range. Let the module reach room "
                     "temperature and run again."))
        self._guard(section, f"{side}.imu", "Motion sensor", imu)

        def fan():
            was_on = bool(sensor.get_fan_control_status())
            accepted = bool(sensor.set_fan_control(True))
            now_on = bool(sensor.get_fan_control_status())
            section.add(flag_check(
                f"{side}.fan", "Fan switches on", accepted and now_on,
                good="on", bad="DID NOT SWITCH ON",
                note="The module's fan output did not switch on."))
            if not was_on:
                sensor.set_fan_control(False)
        self._guard(section, f"{side}.fan", "Fan switches on", fan)
        self._close(section)

    # ── step 4: cameras ─────────────────────────────────────────────────

    def _camera_checks(self) -> None:
        active = [s for s in self.sides if self._sensor_ok.get(s)]
        powered: dict[str, bool] = {}
        for side in active:
            sensor = getattr(self.iface, side)
            try:
                powered[side] = bool(sensor.enable_camera_power(0xFF))
            except Exception as exc:  # noqa: BLE001
                logger.debug("camera power on %s raised: %s", side, exc)
                powered[side] = False
        if active:
            self.left_as.append("cameras powered on and configured")

        configured = self._configure({s: 0xFF for s in active if powered.get(s)})
        self._sleep(1.5)        # one telemetry sweep of the powered cameras

        for side in self.sides:
            part = PART_SENSOR[side]
            if side not in active:
                self._skip_section(f"{side}.cameras", "Cameras", part,
                                   f"The {part.lower()} is not connected.")
                continue
            self._cameras_of(side, powered.get(side, False), configured)

    def _configure(self, masks: dict) -> Optional[str]:
        """Configure the cameras; returns an error text, or None when fine."""
        if not masks:
            return "the cameras could not be powered on"
        from omotion.ScanWorkflow import ConfigureRequest
        done = threading.Event()
        holder: dict = {}

        def on_complete(result) -> None:
            holder["result"] = result
            done.set()

        try:
            started = self.iface.start_configure_camera_sensors(
                ConfigureRequest(left_camera_mask=masks.get("left", 0),
                                 right_camera_mask=masks.get("right", 0),
                                 power_off_unused_cameras=False),
                on_complete_fn=on_complete)
        except Exception as exc:  # noqa: BLE001
            return f"camera setup could not start: {exc}"
        if not started:
            return "camera setup could not start"
        if not done.wait(self.CONFIGURE_TIMEOUT_S):
            return "camera setup did not finish in time"
        result = holder.get("result")
        if not getattr(result, "ok", False):
            return f"camera setup failed: {getattr(result, 'error', '') or 'unknown'}"
        return None

    def _cameras_of(self, side: str, powered: bool, configure_error: Optional[str]) -> None:
        sensor = getattr(self.iface, side)
        part = PART_SENSOR[side]
        limits = self.limits
        section = self._section(
            f"{side}.cameras", "Cameras", part,
            "Each of the 8 cameras powers on, loads its settings, and reports "
            "its supply voltages and temperature.")
        ready_mask = 0

        try:
            power = list(sensor.get_camera_power_status())
        except Exception:  # noqa: BLE001
            power = []
        try:
            status = sensor.get_camera_status(0xFF) or {}
        except Exception:  # noqa: BLE001
            status = {}
        try:
            telemetry = (sensor.get_camera_telemetry() or {}).get("cameras") or []
        except Exception:  # noqa: BLE001
            telemetry = []
        if configure_error:
            self._detail(f"{side}: {configure_error}")

        for cam in range(CAMERAS):
            label = f"Camera {cam + 1}"
            key = f"{side}.camera{cam + 1}"
            replace = (f"Replace camera {cam + 1} or the {part.lower()}.")
            is_on = bool(power[cam]) if cam < len(power) else None
            section.add(flag_check(
                f"{key}.power", f"{label} power", is_on if powered else False,
                good="on", bad="OFF", expected="on",
                note=f"{label} did not power on. {replace}"))
            byte = status.get(cam)
            ready = byte is not None and (byte & 0x07) == 0x07
            section.add(flag_check(
                f"{key}.setup", f"{label} setup", ready if byte is not None else None,
                good="ready", expected="ready",
                bad="NOT READY" + ("" if byte is None else f" (status 0x{byte:02X})"),
                note=f"{label} did not accept its settings"
                     + (f" ({configure_error})" if configure_error else "")
                     + f". {replace}"))
            if ready:
                ready_mask |= 1 << cam

            def uid(cam=cam, key=key, label=label):
                raw = bytes(sensor.read_camera_security_uid(cam))
                text = raw.hex().upper() if any(raw) else ""
                section.add(Check(f"{key}.id", f"{label} ID",
                                  INFO if text else WARN, text or "not readable",
                                  "", "" if text else
                                  f"{label} did not report its ID.", text or None))
            self._guard(section, f"{key}.id", f"{label} ID", uid)

            data = telemetry[cam] if cam < len(telemetry) else None
            if not data or not data.get("valid"):
                section.add(Check(f"{key}.supplies", f"{label} supply voltages",
                                  FAIL if ready else SKIP, "no reading", "",
                                  f"{label} did not report its measurements."))
                continue
            for rail, name, window in (
                ("avdd_v", "analog supply (AVDD)", limits.camera_avdd_v),
                ("dovdd_v", "interface supply (DOVDD)", limits.camera_dovdd_v),
                ("dvdd_v", "logic supply (DVDD)", limits.camera_dvdd_v),
            ):
                lo, hi = window if window else (None, None)
                section.add(range_check(
                    f"{key}.{rail}", f"{label} {name}", _finite(data.get(rail)),
                    lo=lo, hi=hi, unit="V", decimals=2,
                    note=f"{label} supply voltage out of range. {replace}"))
            lo, hi = limits.camera_temp_c
            section.add(range_check(
                f"{key}.temperature", f"{label} temperature",
                _finite(data.get("tpm_avg_c")), lo=lo, hi=hi, unit="C", decimals=1,
                note=f"{label} temperature out of range. Let the module reach "
                     "room temperature; if it repeats, replace the camera."))
        self._cameras_ready[side] = ready_mask
        self._close(section)

    # ── step 5: scan ────────────────────────────────────────────────────

    def _scan_checks(self) -> None:
        masks = {s: self._cameras_ready.get(s, 0) for s in SIDES}
        if not self._console_ok:
            self._skip_section("scan.all", "Scan", PART_SYSTEM,
                               "The console is not connected.")
            return
        if not any(masks.values()):
            self._skip_section("scan.all", "Scan", PART_SYSTEM,
                               "No camera is ready.")
            return

        # The laser part. When the laser cannot be used, the cameras are
        # still scanned with the laser off (no trigger is started), so a
        # locked-out laser does not hide a camera or cable fault.
        laser_off_reason = ""
        if not self._laser:
            laser_off_reason = ("The laser part of the test was switched off "
                                "for this run.")
            self._skip_section("laser", "Laser output", PART_CONSOLE,
                               laser_off_reason)
        else:
            laser = self._section(
                "laser", "Laser output", PART_CONSOLE,
                "The laser is switched on for a short scan. The console counts "
                "its own trigger pulses and measures the laser light with a "
                "built-in photodiode.")

            def arm():
                ok = bool(self.iface.apply_laser_power())
                reason = getattr(self.iface.console, "laser_limits_error", None)
                laser.add(flag_check(
                    "laser.settings", "Laser settings loaded and verified", ok,
                    good="verified", bad="NOT VERIFIED", expected="verified",
                    note="The console did not accept the laser settings"
                         + (f" ({reason})" if reason else "")
                         + ". The laser was not fired. See the laser "
                           "electronics checks for the cause."))
                return ok
            armed = self._guard(laser, "laser.settings",
                                "Laser settings loaded and verified", arm)
            if armed:
                self._say("*** The laser is ON. Do not move the sensor modules. ***")
                capture = self._capture(masks, laser=True)
                self._say("The laser is OFF.")
                self._laser_results(laser, capture)
                self._close(laser)
            else:
                laser_off_reason = ("The laser could not be switched on "
                                    "(see Laser output).")
                laser.add(skipped("laser.scan", "Scan with the laser",
                                  "The laser settings were not verified."))
                self._close(laser)

        if laser_off_reason:
            self._say("Running a short scan with the laser OFF to check the "
                      "camera pictures ...")
            capture = self._capture(masks, laser=False)
        for side in self.sides:
            self._frame_results(side, masks.get(side, 0), capture,
                                laser_off_reason)

    def _capture(self, masks: dict, *, laser: bool) -> ScanCapture:
        """One scan. ``laser=False`` runs the cameras on their own frame
        timing: the console trigger, and so the laser, is never started."""
        from omotion.ScanWorkflow import ScanRequest
        capture = ScanCapture(duration_s=float(self.limits.scan_duration_s),
                              laser=laser)
        sink = FrameStatsSink()
        console = self.iface.console
        poller = getattr(console, "telemetry", None)

        def on_pdc(sample) -> None:
            (capture.pdc_dark_ma if sample.dark_slot
             else capture.pdc_light_ma).append(float(sample.pdc_mA))

        if not laser:
            poller = None
        if poller is not None:
            poller.add_pdc_listener(on_pdc)
        try:
            request = ScanRequest(
                subject_id="SERVICE_MODE",
                duration_sec=capture.duration_s,
                left_camera_mask=masks.get("left", 0),
                right_camera_mask=masks.get("right", 0),
                disable_laser=not laser,
                sinks=[sink],
                skip_default_storage=True,
                raw_save_max_duration_s=None,
            )
            workflow = self.iface.scan_workflow
            if not workflow.start_scan(request):
                capture.error = (f"the scan did not start: "
                                 f"{workflow.last_scan_error or 'refused'}")
                return capture
            capture.started = True
            workflow.await_complete(timeout_sec=capture.duration_s + 30.0)
            if workflow.running:
                with contextlib.suppress(Exception):
                    workflow.cancel_scan()
                capture.error = "the scan did not finish in time"
            elif workflow.last_scan_error:
                capture.error = f"the scan failed: {workflow.last_scan_error}"
            if laser:
                self._sleep(0.3)    # the console's deferred final pulse
                with contextlib.suppress(Exception):
                    capture.fsync_pulses = int(console.get_fsync_pulsecount())
                with contextlib.suppress(Exception):
                    capture.lsync_pulses = int(console.get_lsync_pulsecount())
        except Exception as exc:  # noqa: BLE001
            capture.error = f"the scan stopped with an error: {exc}"
        finally:
            if poller is not None:
                with contextlib.suppress(Exception):
                    poller.remove_pdc_listener(on_pdc)
            # Whatever happened, the laser must not be left firing.
            with contextlib.suppress(Exception):
                console.stop_trigger()
        capture.cameras = dict(sink.cameras)
        return capture

    def _laser_results(self, section: Section, capture: ScanCapture) -> None:
        limits = self.limits
        section.add(flag_check(
            "laser.scan", "Scan with the laser ran to the end",
            capture.started and not capture.error,
            good="completed", bad="DID NOT COMPLETE", expected="completed",
            note=f"The scan could not run: {capture.error or 'unknown reason'}."))
        expected = capture.duration_s * FRAME_RATE_HZ
        low = limits.min_trigger_fraction * expected
        section.add(range_check(
            "laser.camera_triggers", "Camera trigger pulses sent by the console",
            None if capture.fsync_pulses is None else float(capture.fsync_pulses),
            lo=low, unit="pulses", decimals=0,
            note="The console did not send the expected camera trigger "
                 "pulses. The console main board is faulty."))
        section.add(range_check(
            "laser.laser_triggers", "Laser trigger pulses sent by the console",
            None if capture.lsync_pulses is None else float(capture.lsync_pulses),
            lo=low - (SCAN_WARMUP_FRAMES + 2), unit="pulses", decimals=0,
            note="The console did not send the expected laser trigger "
                 "pulses. The console main board is faulty."))

        def average(values: list) -> Optional[float]:
            return sum(values) / len(values) if values else None

        light = average(capture.pdc_light_ma)
        dark = average(capture.pdc_dark_ma)
        if light is None:
            section.add(Check(
                "laser.photodiode", "Laser light at the built-in photodiode",
                FAIL if limits.min_laser_pdc_ma is not None else INFO,
                "no reading", "",
                "The console reported no photodiode readings during the scan."))
        else:
            section.add(range_check(
                "laser.photodiode", "Laser light at the built-in photodiode",
                light, lo=limits.min_laser_pdc_ma, unit="mA", decimals=1,
                note="The laser gave too little light. The laser module, its "
                     "driver or its fibre is faulty."))
        section.add(info(
            "laser.photodiode_dark", "Photodiode reading with the laser off",
            "no reading" if dark is None else f"{dark:.1f} mA"))

    def _frame_results(self, side: str, mask: int, capture: ScanCapture,
                       laser_off_reason: str = "") -> None:
        part = PART_SENSOR[side]
        limits = self.limits
        if not self._sensor_ok.get(side):
            self._skip_section(f"{side}.frames", "Camera pictures during the scan",
                               part, f"The {part.lower()} is not connected.")
            return
        with_laser = capture.laser
        section = self._section(
            f"{side}.frames", "Camera pictures during the scan", part,
            "Every camera must deliver its pictures without gaps, and must "
            "see the laser light (the module must be on the phantom)."
            if with_laser else
            "Every camera must deliver its pictures without gaps. This scan "
            "ran with the laser off, so the laser light was not measured.")
        if not with_laser:
            section.add(flag_check(
                f"{side}.scan", "Scan with the laser off ran to the end",
                capture.started and not capture.error,
                good="completed", bad="DID NOT COMPLETE", expected="completed",
                note=f"The scan could not run: {capture.error or 'unknown reason'}."))
        expected = capture.duration_s * FRAME_RATE_HZ
        low = math.floor(limits.min_frame_fraction * expected)
        for cam in range(CAMERAS):
            label = f"Camera {cam + 1}"
            key = f"{side}.camera{cam + 1}"
            if not mask & (1 << cam):
                section.add(skipped(f"{key}.frames", f"{label} pictures received",
                                    f"{label} was not ready (see Cameras)."))
                continue
            frames = capture.cameras.get((side, cam), CameraFrames())
            replace = f"Replace camera {cam + 1} or the {part.lower()}."
            section.add(range_check(
                f"{key}.frames", f"{label} pictures received", float(frames.total),
                lo=float(low), unit="pictures", decimals=0,
                note=f"{label} delivered too few pictures in "
                     f"{capture.duration_s:g} s. {replace}"))
            section.add(range_check(
                f"{key}.missing", f"{label} pictures missing", float(frames.missing),
                hi=float(limits.max_missing_frames), unit="pictures", decimals=0,
                note=f"{label} skipped pictures during the scan. Check the "
                     f"sensor cable. {replace}"))
            if not with_laser:
                level = frames.mean_all()
                section.add(info(
                    f"{key}.dark_level", f"{label} picture level, laser off",
                    "no reading" if level is None else f"{level:.1f}"))
                continue
            light, dark = frames.mean("light"), frames.mean("dark")
            section.add(info(
                f"{key}.dark_level", f"{label} picture level, laser off",
                "no reading" if dark is None else f"{dark:.1f}"))
            if light is None or dark is None:
                section.add(Check(
                    f"{key}.light", f"{label} laser light seen",
                    FAIL if limits.min_light_dn is not None else INFO,
                    "no reading", "",
                    f"{label} gave no usable pictures to measure the light."))
            else:
                section.add(range_check(
                    f"{key}.light", f"{label} laser light seen", light - dark,
                    lo=limits.min_light_dn, unit="", decimals=1,
                    note=f"{label} sees too little laser light. Check that "
                         "the module sits flat on the phantom and that the "
                         "laser fibre is connected. If the other cameras are "
                         "fine, this camera or its optics is faulty."))
        if not with_laser:
            section.add(skipped(f"{side}.light", "Laser light seen by the cameras",
                                laser_off_reason or "The laser was not fired."))
        self._close(section)

    # ── step 6: after the scan ──────────────────────────────────────────

    def _final_checks(self) -> None:
        if not self._console_ok:
            return
        console = self.iface.console
        section = self._section(
            "console.after_scan", "Laser electronics, after firing", PART_CONSOLE,
            "After the laser has fired, no safety fault may be latched.")
        if self._laser:
            self._safety_status(section, "after")

        def tec():
            *_rest, good = console.tec_status()
            section.add(flag_check(
                "console.tec.good_after", "Cooler status after the scan",
                bool(good), good="OK", bad="TRIPPED", expected="OK",
                note="The laser over-temperature protection tripped during "
                     "the scan. The cooler or the laser module is faulty."))
        self._guard(section, "console.tec.good_after",
                    "Cooler status after the scan", tec)
        for side in self.sides:
            if self._sensor_ok.get(side):
                self._stream_errors(section, side)
        self._close(section)

    def _stream_errors(self, section: Section, side: str) -> None:
        sensor = getattr(self.iface, side)
        part = PART_SENSOR[side]

        def read():
            stats = sensor.get_diag_stats()
            if stats is None:
                return
            overruns = sum(int(n) for n in stats.get("cam_overrun_count") or [])
            self._detail(f"{side} diagnostics: {stats}")
            section.add(info(f"{side}.overruns",
                             f"{part}: camera data overruns (last scan)", overruns))
        self._guard(section, f"{side}.overruns", f"{part}: camera data overruns", read)
