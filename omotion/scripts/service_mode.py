"""Service Mode: one-shot electrical and functional test of a unit.

Checks everything the unit can measure about itself and writes a report a
repair technician can read: every check with PASS or FAIL, the measured
value and the allowed range, and for each problem what it means and what to
do. It asks no questions.

What is tested:

* console: USB link, firmware and chip program versions, every chip on its
  internal buses, power-good signals, supply voltages and currents, board
  temperatures, fans, the laser cooler (TEC), the laser chip program check
  and the laser safety monitors;
* each sensor module: USB link, firmware version, every chip (motion sensor,
  8 cameras and their image chips), motion sensor readings, fan output;
* each camera: power, setup, ID, its three supply voltages, temperature;
* a short scan with the laser ON: every camera delivers its pictures
  without gaps and sees the laser light, the console counts its trigger
  pulses and measures the laser light with its built-in photodiode, and no
  safety fault is left latched.

Setup: console powered and on USB, both sensor modules plugged into the
console and lying still on the phantom. Close every other program that
talks to the unit first: USB access is exclusive.

Nothing is written to the unit (no settings, calibration or firmware). The
cameras are left powered and the console fans at full speed.

LASER SAFETY: the laser fires for about 5 seconds at the unit's normal
settings. Keep the sensor modules on the phantom. --no-laser skips that part
(the report then says it was not tested, and the result is FAIL).

When the laser is not fired (--no-laser, or the console keeps it locked),
the cameras are still scanned with the laser off, so the pictures from every
camera are checked either way. Only the laser light is then not tested.

Exit code 0 when every check passed, 1 otherwise. See docs/ServiceMode.md.
"""

from __future__ import annotations

import argparse
import datetime as dt
import getpass
import platform
import time
from pathlib import Path
from typing import Callable, Sequence

import omotion
from omotion.MotionInterface import MotionInterface
from omotion.calibration.reporting import _safe_component
from omotion.calibration.script_support import (
    emit_detail as _emit_detail,
    forward_library_logging,
    utc_run_id as _run_id,
)
from omotion.service.checks import PART_SYSTEM, ServiceLimits, ServiceRunner
from omotion.service.model import FAIL, PASS, SKIP, WARN, Check
from omotion.service.report import write_report

interface_factory = MotionInterface
runner_factory = ServiceRunner

SENSOR_CHOICES = {
    "both": ("left", "right"),
    "left": ("left",),
    "right": ("right",),
    "none": (),
}

SETUP_TEXT = ("console on USB, sensor modules plugged into the console and "
              "lying still on the phantom")


def _parser() -> argparse.ArgumentParser:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--output-dir", default="./service_out",
                        help="folder the report is written under")
    parser.add_argument("--operator",
                        help="name recorded in the report (default: the "
                             "logged-in user)")
    parser.add_argument("--sensors", choices=sorted(SENSOR_CHOICES),
                        default="both",
                        help="sensor modules that belong to the unit under "
                             "test; a listed module that is not connected "
                             "is a failure (default: both)")
    parser.add_argument("--no-laser", action="store_true",
                        help="do not fire the laser; the cameras are "
                             "scanned with the laser off and the laser "
                             "checks are reported as not tested")
    parser.add_argument("--scan-seconds", type=float,
                        default=ServiceLimits.scan_duration_s,
                        help="length of the laser scan (default %(default)s)")
    return parser


def _operator(value: str | None) -> str:
    if value and value.strip():
        return value.strip()
    try:
        return getpass.getuser().strip() or "unknown"
    except Exception:
        return "unknown"


def main(
    argv: Sequence[str] | None = None,
    *,
    input_func: Callable[[str], str] | None = None,   # unused: no prompts
    output_func: Callable[[str], None] | None = None,
) -> int:
    output_func = print if output_func is None else output_func
    forward_library_logging()
    args = _parser().parse_args(argv)
    if not 2.0 <= args.scan_seconds <= 60.0:
        output_func("Problem: --scan-seconds must be between 2 and 60.")
        output_func("Final result: FAIL")
        return 1

    operator = _operator(args.operator)
    sides = SENSOR_CHOICES[args.sensors]
    limits = ServiceLimits(scan_duration_s=float(args.scan_seconds))
    run_id = _run_id()
    started = time.monotonic()
    started_local = dt.datetime.now().astimezone()

    output_func("Service Mode: automatic test of the whole unit.")
    output_func(f"Setup needed: {SETUP_TEXT}.")
    if not args.no_laser:
        output_func("The laser will turn ON for a few seconds near the end.")

    iface = interface_factory(operator_id=operator)
    runner = runner_factory(
        iface, sides=sides, limits=limits, say=output_func,
        detail=lambda message: _emit_detail(output_func, message),
        laser=not args.no_laser)
    report = runner.report
    try:
        iface.start()
        report = runner.run()
    except Exception as exc:  # noqa: BLE001 - the report must still be written
        output_func(f"Service Mode stopped with an error: {exc}")
        report.section("run", "Test run", PART_SYSTEM).add(Check(
            "run.error", "Test ran to the end", FAIL, "stopped", "completed",
            f"The test stopped early with an error: {exc}"))
    finally:
        # Whatever happened, the laser must not be left firing. Not sent to
        # a console that is not there: it would only log an error.
        try:
            if iface.is_device_connected()[0]:
                iface.console.stop_trigger()
        except Exception:
            pass
        try:
            iface.stop()
        except Exception:
            pass

    elapsed = time.monotonic() - started
    console_serial = next(
        (u.serial for u in report.units if u.part == "Console" and u.serial), "")
    report.run_info.update({
        "run_id": run_id,
        "date_local": started_local.strftime("%Y-%m-%d %H:%M %Z").strip(),
        "date_utc": started_local.astimezone(dt.timezone.utc).isoformat(
            timespec="seconds"),
        "operator": operator,
        "computer": platform.node(),
        "sdk_version": f"omotion {getattr(omotion, '__version__', 'unavailable')}",
        "elapsed": f"{elapsed:.0f} s",
        "setup": SETUP_TEXT,
        "sensors_expected": list(sides),
        "laser_tested": not args.no_laser,
        "left_as": list(runner.left_as),
    })

    output_root = Path(args.output_dir) / f"service-{run_id}"
    stem = (f"{_safe_component(console_serial)}-" if console_serial else "") \
        + f"service-report-{run_id}"
    code = 0 if report.verdict == PASS else 1
    try:
        paths = write_report(report, folder=output_root, stem=stem)
        for label, path in paths.items():
            output_func(f"Saved report ({label}): {path}")
    except Exception as exc:  # noqa: BLE001
        output_func(f"Problem: the report could not be written: {exc}")
        code = 1

    output_func("")
    output_func(f"Checks: {report.count(PASS)} passed, {report.count(FAIL)} "
                f"failed, {report.count(SKIP)} not tested, "
                f"{report.count(WARN)} warnings.")
    failed_parts = report.failed_parts()
    if failed_parts:
        output_func("Parts with a failed check: " + ", ".join(failed_parts))
    for item in runner.left_as:
        output_func(f"Left as: {item}")
    output_func("Nothing was written to the device.")
    output_func(f"Final result: {'PASS' if code == 0 else 'FAIL'}")
    return code


if __name__ == "__main__":
    raise SystemExit(main())
