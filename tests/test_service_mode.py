"""Service Mode: checks, result model, report writers and the script.

No hardware. A fake unit (console, two sensor modules, a scan workflow that
feeds the frame sink) is healthy by default; each test breaks one thing and
looks for exactly that in the report.
"""

import json
from types import SimpleNamespace

import numpy as np
import pytest

from omotion.pipeline.batch import FrameBatch
from omotion.service import checks as service_checks
from omotion.service.checks import (
    CONSOLE_SUPPLIES,
    FrameStatsSink,
    ServiceLimits,
    ServiceRunner,
    Supply,
    histogram_mean,
)
from omotion.service.model import (
    FAIL,
    INFO,
    PASS,
    SKIP,
    WARN,
    ServiceReport,
    flag_check,
    range_check,
)
from omotion.service.report import render_html, render_text, report_dict, write_report

pytestmark = pytest.mark.unit

FRAME_RATE = 40
PEDESTAL = 64
LIGHT_LEVEL = 300


# ---------------------------------------------------------------------------
# Fake unit
# ---------------------------------------------------------------------------

class FakePoller:
    def __init__(self):
        self.listeners = []

    def add_pdc_listener(self, fn):
        self.listeners.append(fn)

    def remove_pdc_listener(self, fn):
        self.listeners.remove(fn)

    def emit(self, pdc_ma, dark_slot):
        for fn in list(self.listeners):
            fn(SimpleNamespace(pdc_mA=pdc_ma, dark_slot=dark_slot))


class FakeConsole:
    def __init__(self):
        self.telemetry = FakePoller()
        self.connected = True
        self.version = "1.8.2"
        self.serial = "CON0001"
        self.health = {
            "version": 1, "mux0": True, "mux1": True, "seed_cfg_fpga": True,
            "gpio_exp": True, "pdu_adc0": True, "pdu_adc1": True,
            "tec_adc": True, "fan": True, "temps": [True, True, True],
            "fpgas": {"ta": True, "seed": True, "ee": True, "opt": True},
            "all_present": True,
        }
        # Both as read from a bench console (QXO410100029, 2026-12-11).
        self.power_good = 0x00A0
        self.pdu_volts = [0.5031, 0.4542, 0.7949, 0.8168, 0.4499, 0.5501,
                          1.1056, 1.0885, 0.1306, 0.2234, 0.0971, 0.0031,
                          0.0171, 0.0232, 2.1276, 0.2198]
        self.temperatures = (30.0, 31.0, 32.0)
        self.fan_rpm = {1: 6000, 2: 6100, 3: 5900}
        self.fan_pct = 10
        self.tec = ("1.229500", "1.229500", "1.250000", "1.300000", True)
        self.safety = {6: 0x00, 7: 0x00}
        self.interlocks = 0
        self.attest = SimpleNamespace(done=True, passed=True, state_name="pass",
                                      faults=lambda: [])
        self.laser_limits_error = None
        self.fsync = 200
        self.lsync = 190
        self.trigger_stops = 0

    def ping(self):
        return True

    def get_version(self):
        return self.version

    def read_serial_number(self):
        return self.serial

    def get_hardware_id(self):
        return "00112233445566778899aabbccddeeff"

    def get_boot_info(self):
        return SimpleNamespace(factory_image=False, interlocks=self.interlocks,
                               boot_mode=SimpleNamespace(name="BARE_METAL"))

    def read_board_id(self):
        return 3

    def get_system_odometer_minutes(self):
        return 600

    def get_laser_odometer_pulses(self):
        return 123456

    def read_config(self):
        return SimpleNamespace(json_data={})

    def get_i2c_health(self, rescan=False):
        return self.health

    def read_i2c_packet(self, *, mux_index, channel, device_addr, reg_addr, read_len):
        if device_addr == service_checks.GPIO_EXPANDER_ADDR:
            return self.power_good.to_bytes(2, "little"), 2
        if reg_addr == service_checks.SAFETY_STATUS_REG:
            return bytes([self.safety[channel]]), 1
        return bytes([3, 2, 1, 0x40 + channel]), 4          # version register

    def read_pdu_mon(self):
        return SimpleNamespace(raws=[0] * 16, volts=list(self.pdu_volts))

    def get_temperatures(self):
        return self.temperatures

    def set_fan_speed(self, pct):
        self.fan_pct = pct
        return pct

    def get_fan_rpm(self, index):
        return self.fan_rpm[index]

    def tec_status(self):
        return self.tec

    def get_fpga_attestation(self, start=False):
        return self.attest

    def get_fsync_pulsecount(self):
        return self.fsync

    def get_lsync_pulsecount(self):
        return self.lsync

    def stop_trigger(self):
        self.trigger_stops += 1
        return True


def _telemetry_camera(**overrides):
    cam = {"valid": True, "avdd_v": 2.8, "dovdd_v": 1.8, "dvdd_v": 1.2,
           "tpm_avg_c": 40.0}
    cam.update(overrides)
    return cam


class FakeSensor:
    def __init__(self, side):
        self.side = side
        self.health = {"version": 1, "mux": True, "imu": True,
                       "cameras": [True] * 8, "fpgas": [True] * 8,
                       "cameras_expected": 0xFF, "all_present": True}
        self.accel = [-64, 28, 2173]     # a bench module at rest
        self.fan_on = False
        self.power = [False] * 8
        self.status = {i: 0x00 for i in range(8)}
        self.telemetry = [_telemetry_camera() for _ in range(8)]
        self.serial = f"SEN-{side}"

    def ping(self):
        return True

    def get_version(self):
        return "1.6.2"

    def read_serial_number(self):
        return self.serial

    def get_hardware_id(self):
        return "ffeeddccbbaa99887766554433221100"

    def get_reset_history(self):
        return None

    def get_i2c_health(self, rescan=False):
        # As on the bench: a camera's image chip that is already powered and
        # loaded with its program does not answer the scan.
        health = dict(self.health)
        health["fpgas"] = [present and not self.power[i]
                           for i, present in enumerate(self.health["fpgas"])]
        return health

    def disable_camera_power(self, mask):
        for i in range(8):
            if mask & (1 << i):
                self.power[i] = False
                self.status[i] = 0x00
        return True

    def imu_get_accelerometer(self):
        return list(self.accel)

    def imu_init(self):
        return True

    def imu_on(self):
        return True

    def imu_get_temperature(self):
        return 30.0

    def get_fan_control_status(self):
        return self.fan_on

    def set_fan_control(self, on):
        self.fan_on = bool(on)
        return True

    def enable_camera_power(self, mask):
        self.power = [bool(mask & (1 << i)) for i in range(8)]
        return True

    def get_camera_power_status(self):
        return list(self.power)

    def get_camera_status(self, mask):
        return {i: self.status[i] for i in range(8) if mask & (1 << i)}

    def get_camera_telemetry(self):
        return {"cameras": self.telemetry}

    def read_camera_security_uid(self, cam):
        return bytes([self.side == "left", cam + 1, 0xAA, 0xBB, 0xCC, 0xDD])

    def get_diag_stats(self):
        return {"cam_overrun_count": [0] * 8}


def make_batch(*, masks, n_frames, drop=(), unlit=()):
    """One raw batch: frames 1..n for every enabled camera of both sides.

    Frames 1..9 warm-up, 10 dark, the rest light. ``drop`` is a set of
    ``(side, cam, frame)`` not delivered; ``unlit`` cameras see no laser.
    """
    rows = []
    for frame in range(1, n_frames + 1):
        frame_type = ("warmup" if frame <= 9 else "dark" if frame == 10
                      else "light")
        for side_idx, side in enumerate(("left", "right")):
            for cam in range(8):
                if not masks.get(side, 0) & (1 << cam):
                    continue
                if (side, cam, frame) in drop:
                    continue
                lit = frame_type == "light" and (side, cam) not in unlit
                rows.append((side_idx, cam, frame, frame_type,
                             LIGHT_LEVEL if lit else PEDESTAL))
    n = len(rows)
    histograms = np.zeros((n, 2, 8, 1024), dtype=np.uint32)
    temps = np.full((n, 2, 8), 41.5, dtype=np.float32)
    for i, (side_idx, cam, _frame, _type, level) in enumerate(rows):
        histograms[i, side_idx, cam, level] = 1000
    return FrameBatch(
        cam_ids=np.array([r[1] for r in rows], dtype=np.int8),
        frame_ids=np.array([r[2] % 256 for r in rows], dtype=np.uint8),
        raw_histograms=histograms,
        temperature_c=temps,
        timestamp_s=np.array([r[2] / FRAME_RATE for r in rows], dtype=np.float64),
        pdc=None, tcm=None, tcl=None,
        side_ids=np.array([r[0] for r in rows], dtype=np.int8),
        abs_frame_ids=np.array([r[2] for r in rows], dtype=np.int64),
        frame_type=np.array([r[3] for r in rows]),
    )


class FakeScanWorkflow:
    def __init__(self, unit):
        self.unit = unit
        self.running = False
        self.last_scan_error = None
        self.requests = []
        self.refuse = False
        self.drop = set()
        self.unlit = set()

    def start_scan(self, request):
        self.requests.append(request)
        if self.refuse:
            self.last_scan_error = "console refused to start the trigger"
            return False
        masks = {"left": request.left_camera_mask,
                 "right": request.right_camera_mask}
        n_frames = int(request.duration_sec * FRAME_RATE)
        for sink in request.sinks:
            sink.on_scan_start(None)
            sink.consume("raw", make_batch(masks=masks, n_frames=n_frames,
                                           drop=self.drop, unlit=self.unlit))
            sink.on_complete()
        poller = self.unit.console.telemetry
        poller.emit(self.unit.pdc_dark_ma, True)
        for _ in range(5):
            poller.emit(self.unit.pdc_light_ma, False)
        return True

    def await_complete(self, timeout_sec=None):
        return True

    def cancel_scan(self):
        pass


class FakeUnit:
    """Stands in for a started MotionInterface."""

    def __init__(self):
        self.console = FakeConsole()
        self.left = FakeSensor("left")
        self.right = FakeSensor("right")
        self.connected = {"console": True, "left": True, "right": True}
        self.scan_workflow = FakeScanWorkflow(self)
        self.configure_error = None
        self.laser_ok = True
        self.laser_applied = 0
        self.pdc_light_ma = 250.0
        self.pdc_dark_ma = 2.0
        self.started = False
        self.stopped = False

    def start(self):
        self.started = True

    def stop(self):
        self.stopped = True

    def is_device_connected(self):
        return (self.connected["console"], self.connected["left"],
                self.connected["right"])

    def start_configure_camera_sensors(self, request, on_complete_fn=None):
        for side, mask in (("left", request.left_camera_mask),
                           ("right", request.right_camera_mask)):
            sensor = getattr(self, side)
            for cam in range(8):
                if mask & (1 << cam) and not sensor.status.get(f"broken{cam}"):
                    sensor.status[cam] = 0x07
        on_complete_fn(SimpleNamespace(ok=self.configure_error is None,
                                       error=self.configure_error or ""))
        return True

    def apply_laser_power(self):
        self.laser_applied += 1
        return self.laser_ok


#: Limits with every judged value switched on, so a healthy fake passes all.
def full_limits(**overrides):
    limits = ServiceLimits(
        min_light_dn=50.0, min_laser_pdc_ma=100.0,
        fan_spinup_s=0.0, scan_duration_s=5.0)
    for name, value in overrides.items():
        setattr(limits, name, value)
    return limits


def run_unit(unit=None, **kwargs):
    unit = unit or FakeUnit()
    lines = []
    clock = iter(range(100000))
    runner = ServiceRunner(
        unit, limits=kwargs.pop("limits", None) or full_limits(),
        say=lines.append, detail=lambda m: lines.append("# " + m),
        sleep=lambda s: None, clock=lambda: float(next(clock)), **kwargs)
    report = runner.run()
    return report, runner, lines


def check(report, key):
    found = [c for _s, c in report.checks() if c.key == key]
    assert len(found) == 1, f"{key}: {len(found)} rows"
    return found[0]


def failed_keys(report):
    return sorted(c.key for _s, c in report.checks() if c.status == FAIL)


# ---------------------------------------------------------------------------
# Model
# ---------------------------------------------------------------------------

def test_range_check_judges_both_limits():
    assert range_check("k", "n", 5.0, lo=4.0, hi=6.0, unit="V").status == PASS
    low = range_check("k", "n", 3.9, lo=4.0, hi=6.0, unit="V", note="bad")
    assert (low.status, low.measured, low.allowed, low.note) == (
        FAIL, "3.90 V", "4.00 to 6.00 V", "bad")
    assert range_check("k", "n", 6.1, lo=4.0, hi=6.0).status == FAIL
    assert range_check("k", "n", 9.0, lo=4.0).allowed == "at least 4.00"
    assert range_check("k", "n", 9.0, hi=4.0).status == FAIL


def test_range_check_without_limits_records_only():
    row = range_check("k", "n", 5.0, unit="V", note="unused")
    assert (row.status, row.allowed, row.note) == (INFO, "", "")


@pytest.mark.parametrize("value", [None, float("nan"), float("inf"), "x"])
def test_range_check_fails_a_reading_that_is_not_a_number(value):
    row = range_check("k", "n", value, lo=1.0, hi=2.0)
    assert (row.status, row.measured) == (FAIL, "no reading")


def test_flag_check_none_is_a_failure():
    assert flag_check("k", "n", True).status == PASS
    assert flag_check("k", "n", False, note="why").note == "why"
    assert flag_check("k", "n", None).status == FAIL
    assert flag_check("k", "n", False, fail_status=WARN).status == WARN


def test_verdict_needs_no_failure_and_nothing_untested():
    report = ServiceReport()
    section = report.section("a", "A", "Console")
    assert report.verdict == FAIL                    # nothing was tested
    section.add(range_check("a.1", "one", 1.0, lo=0.0))
    assert report.verdict == PASS
    section.add(service_checks.skipped("a.2", "two", "why"))
    assert report.verdict == FAIL
    assert [c.key for _s, c in report.problems()] == ["a.2"]


def test_histogram_mean():
    bins = [0] * 1024
    bins[100], bins[200] = 3, 1
    assert histogram_mean(bins) == pytest.approx(125.0)
    assert histogram_mean([0] * 1024) is None


# ---------------------------------------------------------------------------
# A healthy unit
# ---------------------------------------------------------------------------

def test_healthy_unit_passes_every_check():
    unit = FakeUnit()
    report, runner, lines = run_unit(unit)
    assert failed_keys(report) == []
    assert report.count(SKIP) == 0 and report.count(WARN) == 0
    assert report.verdict == PASS
    assert [u.part for u in report.units] == [
        "Console", "Left sensor module", "Right sensor module"]
    assert report.units[0].serial == "CON0001"
    assert report.units[0].firmware == "1.8.2"
    # one laser scan, all 16 cameras, laser stopped afterwards
    (request,) = unit.scan_workflow.requests
    assert (request.left_camera_mask, request.right_camera_mask) == (0xFF, 0xFF)
    assert request.disable_laser is False and request.skip_default_storage
    assert unit.laser_applied == 1
    assert unit.console.trigger_stops >= 1
    assert unit.console.telemetry.listeners == []
    assert unit.console.fan_pct == 100
    assert "console fans at 100 %" in runner.left_as
    assert any(line.startswith("Step 6 of 6") for line in lines)


def test_healthy_unit_measurements_are_reported():
    report, _runner, _lines = run_unit()
    assert check(report, "left.camera1.frames").measured == "200 pictures"
    assert check(report, "left.camera1.missing").measured == "0 pictures"
    assert check(report, "right.camera8.light").value == pytest.approx(
        LIGHT_LEVEL - PEDESTAL)
    assert check(report, "laser.photodiode").value == pytest.approx(250.0)
    assert check(report, "laser.photodiode_dark").measured == "2.0 mA"
    # The firmware samples the ADC channels in the order 0, 1, 4, 5, 2, 3,
    # 6, 7, and the negative rails come through an inverting amplifier.
    measured = {key: check(report, f"console.supplies.{key}").measured
                for key in ("console_v", "tec_v", "ee_v", "opt_v", "seed_v",
                            "seed_neg_v", "vta_v", "ta_neg_v", "main_v",
                            "ee_i", "seed_i", "main_i")}
    assert measured == {
        "console_v": "5.53 V", "tec_v": "5.00 V", "ee_v": "4.95 V",
        "opt_v": "6.05 V", "seed_v": "8.74 V", "seed_neg_v": "-8.17 V",
        "vta_v": "12.16 V", "ta_neg_v": "-10.88 V", "main_v": "23.40 V",
        "ee_i": "0.07 A", "seed_i": "0.39 A", "main_i": "0.88 A"}
    assert check(report, "console.supplies.seed_neg_v").allowed == \
        "-10.12 to -7.48 V"
    assert check(report, "console.supplies.main_i").status == INFO
    assert check(report, "console.power_good.seed_pos_pg").status == PASS
    assert check(report, "console.power_good.raw").measured == "0x00A0"
    assert "J18" in check(report, "console.fans.fan1").name
    assert check(report, "console.fpga_version.ta").measured == "1.2.3 (ID 0x44)"
    assert check(report, "console.hours").measured == "10.0 hours"
    assert check(report, "left.imu.gravity").measured == "1.06 g"


def test_limits_left_unset_record_without_judging():
    unset = tuple(Supply(s.index, s.key, s.name, s.net, s.kind, scale=s.scale)
                  for s in CONSOLE_SUPPLIES)
    report, _runner, _lines = run_unit(limits=ServiceLimits(
        fan_spinup_s=0.0, supplies=unset, power_good_expected=None,
        camera_avdd_v=None, min_light_dn=None))
    assert report.verdict == PASS
    for key in ("console.supplies.vta_v", "console.power_good.seed_pos_pg",
                "left.camera1.avdd_v", "left.camera1.light", "laser.photodiode"):
        assert check(report, key).status == INFO


# ---------------------------------------------------------------------------
# Faults
# ---------------------------------------------------------------------------

def test_console_not_connected_fails_and_skips_its_checks():
    unit = FakeUnit()
    unit.connected["console"] = False
    report, _runner, _lines = run_unit(unit)
    assert report.verdict == FAIL
    assert check(report, "console.connected").status == FAIL
    assert check(report, "console.all.all").status == SKIP
    assert check(report, "scan.all.all").status == SKIP
    assert unit.scan_workflow.requests == []       # no laser without a console
    assert unit.laser_applied == 0


def test_missing_sensor_is_a_failure_of_that_module_only():
    unit = FakeUnit()
    unit.connected["right"] = False
    report, _runner, _lines = run_unit(unit)
    assert check(report, "right.connected").status == FAIL
    assert check(report, "right.cameras.all").status == SKIP
    assert check(report, "right.frames.all").status == SKIP
    assert report.failed_parts() == ["Right sensor module"]
    (request,) = unit.scan_workflow.requests
    assert (request.left_camera_mask, request.right_camera_mask) == (0xFF, 0x00)
    assert check(report, "left.camera1.frames").status == PASS


def test_sensor_not_expected_is_not_tested_at_all():
    unit = FakeUnit()
    unit.connected["right"] = False
    report, _runner, _lines = run_unit(unit, sides=("left",))
    assert report.verdict == PASS
    assert all(not c.key.startswith("right.") for _s, c in report.checks())


def test_missing_serial_number_is_a_warning():
    unit = FakeUnit()
    unit.console.serial = ""
    report, _runner, _lines = run_unit(unit)
    assert check(report, "console.serial").status == WARN
    assert report.verdict == PASS


def test_console_chip_that_does_not_answer():
    unit = FakeUnit()
    unit.console.health["tec_adc"] = False
    unit.console.health["fpgas"]["opt"] = False
    report, _runner, _lines = run_unit(unit)
    assert failed_keys(report) == ["console.chips.fpga_opt", "console.chips.tec_adc"]
    assert check(report, "console.chips.tec_adc").measured == "NO ANSWER"


def test_supply_out_of_range_names_the_rail_and_its_limits():
    unit = FakeUnit()
    unit.console.pdu_volts[6] = 0.2
    report, _runner, _lines = run_unit(unit)
    row = check(report, "console.supplies.vta_v")
    assert (row.status, row.measured, row.allowed) == (
        FAIL, "2.20 V", "10.80 to 13.20 V")
    assert "VTA_VSNS" in row.name
    assert failed_keys(report) == ["console.supplies.vta_v"]


def test_power_good_signal_low():
    unit = FakeUnit()
    unit.console.power_good &= ~(1 << 5)
    report, _runner, _lines = run_unit(unit)
    assert failed_keys(report) == ["console.power_good.seed_pos_pg"]
    # The inputs that float on this board revision are not judged.
    assert not [c for _s, c in report.checks()
                if c.key.startswith("console.power_good.") and "tec" in c.key]


def test_stopped_fan():
    unit = FakeUnit()
    unit.console.fan_rpm[2] = 0
    report, _runner, _lines = run_unit(unit)
    row = check(report, "console.fans.fan2")
    assert (row.status, row.measured, row.allowed) == (
        FAIL, "0 RPM", "at least 4000 RPM")


def test_tec_trip_and_hot_laser():
    unit = FakeUnit()
    unit.console.tec = ("2.450000", "1.229500", "1.25", "1.3", False)
    report, _runner, _lines = run_unit(unit)
    assert check(report, "console.tec.good").measured == "TRIPPED"
    assert check(report, "console.tec.laser_temp").status == FAIL
    assert check(report, "console.tec.good_after").status == FAIL


def test_active_interlock_and_failed_attestation():
    unit = FakeUnit()
    unit.console.interlocks = 0x44
    unit.console.attest = SimpleNamespace(
        done=True, passed=False, state_name="fail",
        faults=lambda: ["EE: digest mismatch"])
    report, _runner, _lines = run_unit(unit)
    locked = check(report, "console.interlocks")
    assert locked.status == FAIL
    assert "over-temperature" in locked.measured and "program check" in locked.measured
    assert "EE: digest mismatch" in check(report, "console.attestation").measured


def test_safety_fault_latched_by_the_scan():
    unit = FakeUnit()
    original = unit.scan_workflow.start_scan

    def start_scan(request):
        unit.console.safety[7] = 0x05
        return original(request)
    unit.scan_workflow.start_scan = start_scan
    report, _runner, _lines = run_unit(unit)
    assert check(report, "console.safety_opt.before").status == PASS
    after = check(report, "console.safety_opt.after")
    assert after.status == FAIL
    assert "current or power" in after.measured and "closer together" in after.measured
    assert check(report, "console.safety_ee.after").status == PASS


def test_cameras_left_on_by_an_earlier_session_still_pass_the_chip_scan():
    unit = FakeUnit()
    unit.right.power = [True] * 8
    unit.right.status = {i: 0x07 for i in range(8)}
    report, _runner, _lines = run_unit(unit)
    assert check(report, "right.chips.camera1_fpga").status == PASS
    assert report.verdict == PASS


def test_camera_chip_missing_and_camera_not_ready():
    unit = FakeUnit()
    unit.left.health["cameras"][2] = False
    unit.left.status["broken2"] = True
    unit.left.telemetry[2] = {"valid": False}
    report, _runner, _lines = run_unit(unit)
    assert check(report, "left.chips.camera3").status == FAIL
    assert check(report, "left.camera3.setup").status == FAIL
    assert check(report, "left.camera3.supplies").status == SKIP
    assert check(report, "left.camera3.frames").status == SKIP
    (request,) = unit.scan_workflow.requests
    assert request.left_camera_mask == 0xFB        # scanned without camera 3
    assert check(report, "left.camera4.frames").status == PASS
    assert report.failed_parts() == ["Left sensor module"]


def test_camera_supply_voltage_out_of_range():
    unit = FakeUnit()
    unit.right.telemetry[5] = _telemetry_camera(avdd_v=2.41)
    report, _runner, _lines = run_unit(unit)
    row = check(report, "right.camera6.avdd_v")
    assert (row.status, row.measured, row.allowed) == (
        FAIL, "2.41 V", "2.52 to 3.08 V")
    assert failed_keys(report) == ["right.camera6.avdd_v"]


def test_camera_that_drops_frames():
    unit = FakeUnit()
    unit.scan_workflow.drop = {("left", 4, f) for f in range(50, 90)}
    report, _runner, _lines = run_unit(unit)
    assert check(report, "left.camera5.frames").measured == "160 pictures"
    assert check(report, "left.camera5.frames").allowed == "at least 190 pictures"
    assert check(report, "left.camera5.missing").measured == "40 pictures"
    assert failed_keys(report) == ["left.camera5.frames", "left.camera5.missing"]


def test_camera_that_sees_no_laser_light():
    unit = FakeUnit()
    unit.scan_workflow.unlit = {("right", 0)}
    report, _runner, _lines = run_unit(unit)
    row = check(report, "right.camera1.light")
    assert (row.status, row.measured, row.allowed) == (FAIL, "0.0", "at least 50.0")
    assert "phantom" in row.note
    assert failed_keys(report) == ["right.camera1.light"]


def test_weak_laser_and_missing_trigger_pulses():
    unit = FakeUnit()
    unit.pdc_light_ma = 3.0
    unit.console.fsync = 0
    unit.console.lsync = 0
    report, _runner, _lines = run_unit(unit)
    assert failed_keys(report) == ["laser.camera_triggers", "laser.laser_triggers",
                                   "laser.photodiode"]
    assert check(report, "laser.camera_triggers").allowed == "at least 180 pulses"


def test_laser_settings_not_verified_never_fires():
    unit = FakeUnit()
    unit.laser_ok = False
    unit.console.laser_limits_error = "EE_PULSE_WIDTH_UL read back 0"
    report, _runner, lines = run_unit(unit)
    # No scan of any kind: starting the trigger is what fires the laser.
    assert unit.scan_workflow.requests == []
    assert not any("laser is ON" in line for line in lines)
    row = check(report, "laser.settings")
    assert row.status == FAIL and "EE_PULSE_WIDTH_UL" in row.note
    assert check(report, "laser.scan").status == SKIP
    frames = check(report, "left.frames.all")
    assert frames.status == SKIP and "trigger" in frames.note
    assert not [c for _s, c in report.checks() if "Replace camera" in c.note]


def test_missing_safety_record_is_named_as_a_factory_step():
    from omotion.fpga_attest import (ATTEST_FAIL, ST_NOT_CHECKED, ST_UFM_BLANK,
                                     FpgaAttestDevice, FpgaAttestReport)

    def device(index, status):
        return FpgaAttestDevice(index, status, 0, 0, 0, 0, 0, b"", b"")
    unit = FakeUnit()
    unit.console.attest = FpgaAttestReport(
        1, ATTEST_FAIL, 100, True, 1, 0,
        (device(0, ST_NOT_CHECKED), device(1, ST_NOT_CHECKED),
         device(2, ST_UFM_BLANK), device(3, ST_UFM_BLANK)))
    report, _runner, _lines = run_unit(unit)
    row = check(report, "console.attestation")
    assert row.status == FAIL
    assert "no safety record" in row.measured
    assert "Safety Calibration" in row.note and "replac" in row.note
    assert "Reprogram" not in row.note


def test_scan_refused_by_the_console():
    unit = FakeUnit()
    unit.scan_workflow.refuse = True
    report, _runner, _lines = run_unit(unit)
    row = check(report, "laser.scan")
    assert row.status == FAIL and "refused to start the trigger" in row.note
    assert check(report, "left.camera1.frames").status == FAIL
    assert unit.console.trigger_stops >= 1


def test_no_laser_option_leaves_the_scan_untested():
    unit = FakeUnit()
    report, _runner, _lines = run_unit(unit, laser=False)
    assert unit.scan_workflow.requests == [] and unit.laser_applied == 0
    assert check(report, "scan.all.all").status == SKIP
    assert report.verdict == FAIL
    assert all(not c.key.endswith(".after") for _s, c in report.checks())


def test_a_read_that_raises_becomes_a_failed_row_and_the_run_continues():
    unit = FakeUnit()

    def boom():
        raise OSError("serial port closed")
    unit.console.get_temperatures = boom
    report, _runner, _lines = run_unit(unit)
    row = check(report, "console.temperature")
    assert row.status == FAIL and "serial port closed" in row.note
    assert check(report, "console.fans.fan1").status == PASS
    assert check(report, "left.camera1.frames").status == PASS


def test_problems_are_printed_for_the_operator_and_passes_are_detail():
    unit = FakeUnit()
    unit.console.fan_rpm[1] = 100
    _report, _runner, lines = run_unit(unit)
    text = "\n".join(lines)
    assert "FAIL: Fan 1 speed (connector J18) = 100 RPM (allowed: at least 4000 RPM)" in text
    assert "# PASS: Fan 2 speed" in text
    assert "*** The laser is ON." in text and "The laser is OFF." in text


# ---------------------------------------------------------------------------
# Frame sink
# ---------------------------------------------------------------------------

def test_frame_sink_counts_types_and_ignores_stale_frames():
    sink = FrameStatsSink()
    sink.on_scan_start(None)
    batch = make_batch(masks={"left": 0x01, "right": 0x00}, n_frames=30)
    batch.frame_type[0] = "stale"
    sink.consume("final", batch)                   # not its channel
    assert sink.cameras == {}
    sink.consume("raw", batch)
    cam = sink.cameras[("left", 0)]
    assert cam.counts == {"warmup": 8, "dark": 1, "light": 20}
    assert cam.mean("light") == pytest.approx(LIGHT_LEVEL)
    assert cam.mean("dark") == pytest.approx(PEDESTAL)
    assert cam.temperature_c == pytest.approx(41.5)
    assert cam.missing == 0


# ---------------------------------------------------------------------------
# Report writers
# ---------------------------------------------------------------------------

def broken_report():
    unit = FakeUnit()
    unit.console.fan_rpm[1] = 100
    unit.console.serial = ""
    unit.left.health["cameras"][2] = False
    unit.left.status["broken2"] = True
    report, runner, _lines = run_unit(unit)
    report.run_info.update({"run_id": "20260101T000000Z", "operator": "tester",
                            "date_local": "2026-01-01 08:00", "left_as":
                            list(runner.left_as), "elapsed": "90 s",
                            "sdk_version": "omotion test"})
    return report


def test_text_report_leads_with_the_result_and_the_problems():
    text = render_text(broken_report())
    assert text.index("RESULT: FAIL") < text.index("PROBLEMS FOUND") \
        < text.index("ALL CHECKS")
    assert "[FAIL] Console / Fan 1 speed" in text
    assert "Measured: 100 RPM  (allowed: at least 4000 RPM)" in text
    assert "[NOT TESTED] Left sensor module / Camera 3 pictures received" in text
    assert "WARNINGS" in text and "Serial number: not programmed" in text
    assert "- console fans at 100 %" in text


def test_html_report_is_self_contained_and_escapes_values():
    report = broken_report()
    report.sections[0].checks[0].note = "<script>alert(1)</script>"
    page = render_html(report)
    assert page.startswith("<!DOCTYPE html>")
    assert '<div class="word">FAIL</div>' in page
    assert "<script>" not in page and "&lt;script&gt;" in page
    assert "http://" not in page and "https://" not in page
    assert "Parts with a failed check: <strong>Console, Left sensor module" in page
    assert "Problems found" in page and "How the unit was left" in page


def test_json_report_carries_raw_values_and_counts():
    data = report_dict(broken_report())
    assert data["schema"] == "openmotion.service_report/1"
    assert data["result"] == "FAIL"
    assert data["summary"]["failed_parts"] == ["Console", "Left sensor module"]
    rows = {c["key"]: c for s in data["sections"] for c in s["checks"]}
    assert rows["console.fans.fan1"] == {
        "key": "console.fans.fan1", "name": "Fan 1 speed (connector J18)",
        "result": "FAIL",
        "measured": "100 RPM", "allowed": "at least 4000 RPM",
        "note": rows["console.fans.fan1"]["note"], "value": 100.0}
    json.dumps(data)                                # everything serialises


def test_write_report_writes_all_four_files(tmp_path):
    paths = write_report(broken_report(), folder=tmp_path / "out", stem="unit-x")
    assert sorted(p.name for p in paths.values()) == [
        "unit-x.csv", "unit-x.html", "unit-x.json", "unit-x.txt"]
    rows = paths["csv"].read_text(encoding="utf-8-sig").splitlines()
    assert rows[0] == "part,section,check,result,measured,allowed,note,key"
    assert any(",FAIL,100 RPM,at least 4000 RPM," in row for row in rows)
    assert json.loads(paths["json"].read_text(encoding="utf-8"))["result"] == "FAIL"


# ---------------------------------------------------------------------------
# The operator script
# ---------------------------------------------------------------------------

@pytest.fixture
def script(monkeypatch):
    from omotion.scripts import service_mode

    units = []

    def interface_factory(**kwargs):
        unit = FakeUnit()
        unit.kwargs = kwargs
        units.append(unit)
        return unit

    def runner_factory(iface, **kwargs):
        return ServiceRunner(iface, sleep=lambda s: None, **kwargs)

    monkeypatch.setattr(service_mode, "interface_factory", interface_factory)
    monkeypatch.setattr(service_mode, "runner_factory", runner_factory)
    service_mode.units = units
    return service_mode


def run_script(script, tmp_path, *argv, prepare=None):
    lines = []
    if prepare is not None:
        original = script.interface_factory

        def factory(**kwargs):
            unit = original(**kwargs)
            prepare(unit)
            return unit
        script.interface_factory = factory

    def no_prompts(prompt):
        raise AssertionError(f"Service Mode must not ask: {prompt}")
    code = script.main(["--output-dir", str(tmp_path), "--operator", "tester",
                        *argv], input_func=no_prompts, output_func=lines.append)
    return code, lines


def test_script_passes_a_healthy_unit_and_writes_the_report(script, tmp_path):
    code, lines = run_script(script, tmp_path)
    assert code == 0
    assert lines[-1] == "Final result: PASS"
    assert "Nothing was written to the device." in lines
    (unit,) = script.units
    assert unit.started and unit.stopped
    assert unit.kwargs == {"operator_id": "tester"}
    (folder,) = tmp_path.iterdir()
    assert folder.name.startswith("service-")
    names = sorted(p.name for p in folder.iterdir())
    assert [n.rsplit(".", 1)[1] for n in names] == ["csv", "html", "json", "txt"]
    assert all(n.startswith("CON0001-service-report-") for n in names)
    data = json.loads(next(folder.glob("*.json")).read_text(encoding="utf-8"))
    assert data["result"] == "PASS"
    assert data["run"]["operator"] == "tester"
    assert data["run"]["sensors_expected"] == ["left", "right"]
    assert data["run"]["left_as"] == ["console fans at 100 %",
                                      "cameras powered on and configured"]
    saved = [line for line in lines if line.startswith("Saved report (")]
    assert len(saved) == 4


def test_script_fails_a_faulty_unit_and_names_the_part(script, tmp_path):
    def prepare(unit):
        unit.console.fan_rpm[3] = 0

    code, lines = run_script(script, tmp_path, prepare=prepare)
    assert code == 1
    assert lines[-1] == "Final result: FAIL"
    assert "Parts with a failed check: Console" in lines
    assert any("FAIL: Fan 3 speed (connector J6) = 0 RPM" in line for line in lines)


def test_script_sensor_selection_and_no_laser(script, tmp_path):
    def prepare(unit):
        unit.connected["left"] = False

    code, lines = run_script(script, tmp_path, "--sensors", "right",
                             "--no-laser", prepare=prepare)
    (unit,) = script.units
    assert unit.scan_workflow.requests == []
    assert code == 1                                # the scan was not tested
    data = json.loads(next(tmp_path.glob("*/*.json")).read_text(encoding="utf-8"))
    assert data["run"]["laser_tested"] is False
    assert [u["part"] for u in data["units"]] == ["Console", "Right sensor module"]
    assert not any("laser will turn ON" in line for line in lines)


def test_script_still_writes_a_report_when_the_run_crashes(script, tmp_path):
    def prepare(unit):
        def boom():
            raise RuntimeError("USB stack died")
        unit.is_device_connected = boom
        unit.start = boom

    code, lines = run_script(script, tmp_path, prepare=prepare)
    assert code == 1
    assert any("stopped with an error: USB stack died" in line for line in lines)
    data = json.loads(next(tmp_path.glob("*/*.json")).read_text(encoding="utf-8"))
    assert data["result"] == "FAIL"
    assert script.units[0].stopped                  # always released


def test_script_rejects_a_silly_scan_length(script, tmp_path):
    code, lines = run_script(script, tmp_path, "--scan-seconds", "600")
    assert code == 1 and script.units == []
    assert lines[-1] == "Final result: FAIL"
