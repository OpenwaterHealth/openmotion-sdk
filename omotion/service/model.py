"""Result model for Service Mode: one row per check, grouped in sections.

Kept free of hardware and I/O so the report writers and the tests work on
plain data. Every check carries what a repair technician needs to read it
without knowing the design: a plain name, the measured value, the allowed
range, and (when it is not a pass) what the result means and what to do.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Any, Optional

PASS = "PASS"
FAIL = "FAIL"
#: Not a hardware defect by itself, but something a person must look at
#: (a missing serial number, an error left in the console's log).
WARN = "WARNING"
#: Recorded for the record; there is no limit to judge it against.
INFO = "INFO"
#: The check could not run because something it depends on failed first.
SKIP = "NOT TESTED"

STATUSES = (PASS, FAIL, WARN, INFO, SKIP)


@dataclass
class Check:
    key: str                 # stable machine id, e.g. "console.supply.vta"
    name: str                # plain name shown to the technician
    status: str
    measured: str = ""       # measured value with its unit, as text
    allowed: str = ""        # the limit it was judged against, as text
    note: str = ""           # what a non-pass result means / what to do
    value: Any = None        # the raw measured value, for the JSON record

    def __post_init__(self) -> None:
        if self.status not in STATUSES:
            raise ValueError(f"unknown status {self.status!r}")


@dataclass
class Section:
    key: str
    title: str
    part: str                # the assembly this section tests
    intro: str = ""          # one plain sentence: what this section checks
    checks: list[Check] = field(default_factory=list)

    def add(self, check: Check) -> Check:
        self.checks.append(check)
        return check

    def count(self, status: str) -> int:
        return sum(1 for c in self.checks if c.status == status)

    @property
    def status(self) -> str:
        """Worst status in the section: FAIL, then NOT TESTED, WARNING, PASS."""
        for status in (FAIL, SKIP, WARN):
            if self.count(status):
                return status
        return PASS if self.count(PASS) else INFO


@dataclass
class Unit:
    """Identity of one assembly under test (for the report header)."""
    part: str
    connected: bool
    serial: str = ""
    firmware: str = ""
    hardware_id: str = ""
    extra: dict = field(default_factory=dict)


@dataclass
class ServiceReport:
    run_info: dict = field(default_factory=dict)
    units: list[Unit] = field(default_factory=list)
    sections: list[Section] = field(default_factory=list)

    def section(self, key: str, title: str, part: str, intro: str = "") -> Section:
        section = Section(key=key, title=title, part=part, intro=intro)
        self.sections.append(section)
        return section

    def checks(self) -> list[tuple[Section, Check]]:
        return [(s, c) for s in self.sections for c in s.checks]

    def count(self, status: str) -> int:
        return sum(s.count(status) for s in self.sections)

    def problems(self) -> list[tuple[Section, Check]]:
        """Failed and not-tested checks, failures first."""
        rows = self.checks()
        return ([r for r in rows if r[1].status == FAIL]
                + [r for r in rows if r[1].status == SKIP])

    def warnings(self) -> list[tuple[Section, Check]]:
        return [r for r in self.checks() if r[1].status == WARN]

    @property
    def verdict(self) -> str:
        """PASS only when nothing failed and nothing was left untested."""
        if self.count(FAIL) or self.count(SKIP):
            return FAIL
        return PASS if self.count(PASS) else FAIL

    def failed_parts(self) -> list[str]:
        """Assemblies with at least one failed check, in report order."""
        parts: list[str] = []
        for section, check in self.checks():
            if check.status == FAIL and section.part not in parts:
                parts.append(section.part)
        return parts


# ---------------------------------------------------------------------------
# Check constructors
# ---------------------------------------------------------------------------

def _fmt(value: float, unit: str, decimals: int) -> str:
    text = f"{value:.{decimals}f}"
    return f"{text} {unit}".strip()


def describe_range(lo: Optional[float], hi: Optional[float], unit: str,
                   decimals: int) -> str:
    if lo is not None and hi is not None:
        return f"{lo:.{decimals}f} to {hi:.{decimals}f} {unit}".strip()
    if lo is not None:
        return f"at least {_fmt(lo, unit, decimals)}"
    if hi is not None:
        return f"at most {_fmt(hi, unit, decimals)}"
    return ""


def range_check(key: str, name: str, value: Optional[float], *,
                lo: Optional[float] = None, hi: Optional[float] = None,
                unit: str = "", decimals: int = 2, note: str = "") -> Check:
    """Judge a number against ``lo``/``hi`` (either may be None).

    No limits at all records the value as INFO. A missing or non-finite
    value fails: a reading that cannot be taken is a fault to report.
    """
    allowed = describe_range(lo, hi, unit, decimals)
    if value is None or not isinstance(value, (int, float)) \
            or not math.isfinite(float(value)):
        return Check(key, name, FAIL, "no reading", allowed,
                     note or "The value could not be read.", None)
    value = float(value)
    measured = _fmt(value, unit, decimals)
    if lo is None and hi is None:
        return Check(key, name, INFO, measured, "", "", value)
    ok = (lo is None or value >= lo) and (hi is None or value <= hi)
    return Check(key, name, PASS if ok else FAIL, measured, allowed,
                 "" if ok else note, value)


def flag_check(key: str, name: str, ok: Optional[bool], *,
               good: str = "OK", bad: str = "FAULT", expected: str = "",
               note: str = "", fail_status: str = FAIL) -> Check:
    """Judge a yes/no result. ``None`` (could not be read) is a failure."""
    if ok is None:
        return Check(key, name, FAIL, "no reading", expected or good,
                     note or "The value could not be read.", None)
    if ok:
        return Check(key, name, PASS, good, expected or good, "", True)
    return Check(key, name, fail_status, bad, expected or good, note, False)


def info(key: str, name: str, measured: Any, note: str = "") -> Check:
    text = "" if measured is None else str(measured)
    return Check(key, name, INFO, text, "", note, measured)


def skipped(key: str, name: str, reason: str) -> Check:
    return Check(key, name, SKIP, "", "", reason, None)
