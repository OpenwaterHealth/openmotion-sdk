"""Service Mode report writers: HTML (to read and print), text, CSV, JSON.

The HTML report is the one a repair technician opens: the result first, then
the problems with what each one means and what to do, then every check with
its measured value and allowed range. It is one self-contained file (no
images, scripts or network) so it can be e-mailed or attached to an RMA.
The JSON carries the same rows with the raw values for a database; the CSV
is the check table alone; the text file is the HTML's content for a
terminal or a ticket.
"""

from __future__ import annotations

import csv
import html
import json
from pathlib import Path

from .model import FAIL, INFO, PASS, SKIP, WARN, ServiceReport

SCHEMA = "openmotion.service_report/1"

_STATUS_CLASS = {PASS: "pass", FAIL: "fail", WARN: "warn", INFO: "info",
                 SKIP: "skip"}

#: Shown under the result so a reader knows how to act on it.
VERDICT_TEXT = {
    PASS: "Every check passed. No fault was found in the parts tested.",
    FAIL: "At least one check failed or could not be run. See \"Problems "
          "found\" below.",
}

STATUS_LEGEND = (
    (PASS, "the measured value is inside the allowed range"),
    (FAIL, "the measured value is outside the allowed range, or the part "
           "did not answer"),
    (SKIP, "the check could not run because an earlier check failed"),
    (WARN, "not a fault by itself, but someone must look at it"),
    (INFO, "recorded for the record; there is no limit"),
)


def report_dict(report: ServiceReport) -> dict:
    """The whole report as plain JSON-able data."""
    return {
        "schema": SCHEMA,
        "result": report.verdict,
        "summary": {
            "passed": report.count(PASS),
            "failed": report.count(FAIL),
            "not_tested": report.count(SKIP),
            "warnings": report.count(WARN),
            "recorded": report.count(INFO),
            "failed_parts": report.failed_parts(),
        },
        "run": dict(report.run_info),
        "units": [
            {"part": u.part, "connected": u.connected, "serial": u.serial,
             "firmware": u.firmware, "hardware_id": u.hardware_id, **u.extra}
            for u in report.units
        ],
        "sections": [
            {
                "key": s.key, "title": s.title, "part": s.part,
                "result": s.status, "description": s.intro,
                "checks": [
                    {"key": c.key, "name": c.name, "result": c.status,
                     "measured": c.measured, "allowed": c.allowed,
                     "note": c.note, "value": _jsonable(c.value)}
                    for c in s.checks
                ],
            }
            for s in report.sections
        ],
    }


def _jsonable(value):
    if value is None or isinstance(value, (bool, int, float, str)):
        return value
    if isinstance(value, (bytes, bytearray)):
        return bytes(value).hex()
    if isinstance(value, (list, tuple)):
        return [_jsonable(v) for v in value]
    if isinstance(value, dict):
        return {str(k): _jsonable(v) for k, v in value.items()}
    return str(value)


# ---------------------------------------------------------------------------
# Text
# ---------------------------------------------------------------------------

def render_text(report: ServiceReport) -> str:
    run = report.run_info
    lines = [
        "OPEN-MOTION SERVICE REPORT",
        "=" * 72,
        f"RESULT: {report.verdict}",
        VERDICT_TEXT[report.verdict],
        "",
        f"Checks: {report.count(PASS)} passed, {report.count(FAIL)} failed, "
        f"{report.count(SKIP)} not tested, {report.count(WARN)} warnings, "
        f"{report.count(INFO)} recorded",
        "",
    ]
    for label, key in (("Date", "date_local"), ("Operator", "operator"),
                       ("Computer", "computer"), ("Run ID", "run_id"),
                       ("Software", "sdk_version"), ("Test time", "elapsed")):
        if run.get(key):
            lines.append(f"{label + ':':<11}{run[key]}")
    lines += ["", "PARTS TESTED", "-" * 72]
    for unit in report.units:
        if not unit.connected:
            lines.append(f"{unit.part}: NOT DETECTED")
            continue
        lines.append(f"{unit.part}: serial {unit.serial or 'not programmed'}, "
                     f"firmware {unit.firmware or 'unknown'}")
    problems = report.problems()
    lines += ["", "PROBLEMS FOUND", "-" * 72]
    if not problems:
        lines.append("None.")
    for section, check in problems:
        lines.append(f"[{check.status}] {section.part} / {check.name}")
        detail = check.measured or "no reading"
        if check.allowed:
            detail += f"  (allowed: {check.allowed})"
        lines.append(f"    Measured: {detail}")
        if check.note:
            lines.append(f"    {check.note}")
    warnings = report.warnings()
    if warnings:
        lines += ["", "WARNINGS", "-" * 72]
        for section, check in warnings:
            lines.append(f"{section.part} / {check.name}: {check.measured}")
            if check.note:
                lines.append(f"    {check.note}")
    lines += ["", "ALL CHECKS", "-" * 72]
    for section in report.sections:
        lines.append("")
        lines.append(f"{section.part}: {section.title}  [{section.status}]")
        for check in section.checks:
            row = f"  {check.status:<11}{check.name:<52}{check.measured}"
            if check.allowed:
                row += f"  (allowed: {check.allowed})"
            lines.append(row.rstrip())
    if run.get("left_as"):
        lines += ["", "LEFT AS", "-" * 72]
        lines += [f"- {item}" for item in run["left_as"]]
    lines.append("")
    return "\n".join(lines)


# ---------------------------------------------------------------------------
# HTML
# ---------------------------------------------------------------------------

_CSS = """
:root { --ink:#1a1d21; --muted:#5b6470; --line:#d5dae0; --bg:#ffffff;
  --pass:#12693a; --pass-bg:#e4f4ea; --fail:#a3160f; --fail-bg:#fce8e6;
  --warn:#7a4d00; --warn-bg:#fff2d6; --info:#3d4753; --info-bg:#eef1f4;
  --skip:#5a3d8a; --skip-bg:#efe9f8; }
* { box-sizing: border-box; }
body { margin: 0; background: #f3f5f7; color: var(--ink);
  font: 14px/1.45 -apple-system, "Segoe UI", "Noto Sans", "Microsoft JhengHei",
  Arial, sans-serif; }
main { max-width: 1000px; margin: 0 auto; padding: 24px; background: var(--bg); }
h1 { font-size: 22px; margin: 0 0 4px; }
h2 { font-size: 17px; margin: 28px 0 8px; padding-bottom: 4px;
  border-bottom: 2px solid var(--ink); }
h3 { font-size: 15px; margin: 20px 0 4px; }
p { margin: 4px 0 8px; }
.muted { color: var(--muted); }
.verdict { margin: 16px 0; padding: 16px 20px; border: 3px solid; border-radius: 6px; }
.verdict .word { font-size: 40px; font-weight: 700; letter-spacing: 1px; line-height: 1.1; }
.verdict.pass { color: var(--pass); background: var(--pass-bg); border-color: var(--pass); }
.verdict.fail { color: var(--fail); background: var(--fail-bg); border-color: var(--fail); }
.verdict p { color: var(--ink); margin: 6px 0 0; }
table { border-collapse: collapse; width: 100%; margin: 6px 0 10px; }
th, td { border: 1px solid var(--line); padding: 5px 8px; text-align: left;
  vertical-align: top; }
th { background: #eef1f4; font-weight: 600; }
td.num { white-space: nowrap; }
.tag { display: inline-block; min-width: 86px; padding: 1px 8px; border-radius: 3px;
  font-weight: 700; font-size: 12px; text-align: center; border: 1px solid; }
.tag.pass { color: var(--pass); background: var(--pass-bg); border-color: var(--pass); }
.tag.fail { color: #fff; background: var(--fail); border-color: var(--fail); }
.tag.warn { color: var(--warn); background: var(--warn-bg); border-color: var(--warn); }
.tag.info { color: var(--info); background: var(--info-bg); border-color: #aab3bd; }
.tag.skip { color: var(--skip); background: var(--skip-bg); border-color: var(--skip); }
tr.fail td { background: #fff6f5; }
tr.skip td { background: #f8f5fc; }
.note { color: var(--muted); font-size: 13px; }
.problem { border: 1px solid var(--line); border-left: 6px solid var(--fail);
  padding: 8px 12px; margin: 8px 0; }
.problem.skip { border-left-color: var(--skip); }
.problem.warn { border-left-color: var(--warn); }
.problem .what { font-weight: 600; }
.wrap { overflow-x: auto; }
table.legend { width: auto; }
table.legend td { border: 0; padding: 2px 10px 2px 0; color: var(--muted); font-size: 13px; }
.cols { display: flex; flex-wrap: wrap; gap: 4px 28px; }
@media print { body { background: #fff; } main { padding: 0; max-width: none; }
  h2 { break-after: avoid; } tr, .problem { break-inside: avoid; } }
"""


def _e(value) -> str:
    return html.escape("" if value is None else str(value))


def _tag(status: str) -> str:
    return f'<span class="tag {_STATUS_CLASS[status]}">{_e(status)}</span>'


def render_html(report: ServiceReport) -> str:
    run = report.run_info
    verdict = report.verdict
    out: list[str] = [
        "<!DOCTYPE html>", '<html lang="en">', "<head>", '<meta charset="utf-8">',
        '<meta name="viewport" content="width=device-width, initial-scale=1">',
        f"<title>Open-Motion service report {_e(run.get('run_id', ''))}</title>",
        f"<style>{_CSS}</style>", "</head>", "<body>", "<main>",
        "<h1>Open-Motion service report</h1>",
        '<p class="muted">Automatic electrical and functional test of the '
        "console, the sensor modules, the cameras and the laser.</p>",
        f'<div class="verdict {_STATUS_CLASS[verdict]}">',
        f'<div class="word">{_e(verdict)}</div>',
        f"<p>{_e(VERDICT_TEXT[verdict])}</p>",
        f"<p><strong>{report.count(PASS)}</strong> passed &nbsp; "
        f"<strong>{report.count(FAIL)}</strong> failed &nbsp; "
        f"<strong>{report.count(SKIP)}</strong> not tested &nbsp; "
        f"<strong>{report.count(WARN)}</strong> warning(s) &nbsp; "
        f"<strong>{report.count(INFO)}</strong> recorded</p>",
    ]
    failed_parts = report.failed_parts()
    if failed_parts:
        out.append("<p>Parts with a failed check: <strong>"
                   + _e(", ".join(failed_parts)) + "</strong></p>")
    out.append("</div>")

    out.append('<div class="cols">')
    for label, key in (("Date", "date_local"), ("Operator", "operator"),
                       ("Computer", "computer"), ("Run ID", "run_id"),
                       ("Software", "sdk_version"), ("Test time", "elapsed")):
        if run.get(key):
            out.append(f"<div><span class=\"muted\">{_e(label)}:</span> "
                       f"{_e(run[key])}</div>")
    out.append("</div>")
    if run.get("setup"):
        out.append(f'<p class="note">Test setup: {_e(run["setup"])}</p>')

    out += ["<h2>Parts tested</h2>", '<div class="wrap"><table>',
            "<tr><th>Part</th><th>Detected</th><th>Serial number</th>"
            "<th>Firmware</th><th>Processor ID</th></tr>"]
    for unit in report.units:
        out.append(
            f"<tr><td>{_e(unit.part)}</td>"
            f"<td>{'yes' if unit.connected else _tag(FAIL) + ' no'}</td>"
            f"<td>{_e(unit.serial or ('not programmed' if unit.connected else ''))}</td>"
            f"<td>{_e(unit.firmware)}</td><td>{_e(unit.hardware_id)}</td></tr>")
    out.append("</table></div>")

    out.append("<h2>Problems found</h2>")
    problems = report.problems()
    if not problems:
        out.append("<p>None.</p>")
    for section, check in problems:
        measured = _e(check.measured or "no reading")
        allowed = f" &nbsp; Allowed: <strong>{_e(check.allowed)}</strong>" \
            if check.allowed else ""
        out.append(
            f'<div class="problem {_STATUS_CLASS[check.status]}">'
            f'<div class="what">{_tag(check.status)} &nbsp; {_e(section.part)}: '
            f"{_e(check.name)}</div>"
            f"<div>Measured: <strong>{measured}</strong>{allowed}</div>"
            f'<div class="note">{_e(check.note)}</div></div>')
    warnings = report.warnings()
    if warnings:
        out.append("<h3>Warnings</h3>")
        for section, check in warnings:
            out.append(
                '<div class="problem warn">'
                f'<div class="what">{_tag(WARN)} &nbsp; {_e(section.part)}: '
                f"{_e(check.name)}: {_e(check.measured)}</div>"
                f'<div class="note">{_e(check.note)}</div></div>')

    out.append("<h2>All checks</h2>")
    out.append('<table class="legend">')
    out += [f"<tr><td>{_tag(s)}</td><td>{_e(text)}</td></tr>"
            for s, text in STATUS_LEGEND]
    out.append("</table>")
    for section in report.sections:
        out.append(f"<h3>{_e(section.part)}: {_e(section.title)} &nbsp; "
                   f"{_tag(section.status)}</h3>")
        if section.intro:
            out.append(f'<p class="note">{_e(section.intro)}</p>')
        out.append('<div class="wrap"><table>'
                   "<tr><th>Check</th><th>Result</th><th>Measured</th>"
                   "<th>Allowed</th><th>What it means</th></tr>")
        for check in section.checks:
            cls = _STATUS_CLASS[check.status]
            row_class = f' class="{cls}"' if check.status in (FAIL, SKIP) else ""
            out.append(
                f"<tr{row_class}><td>{_e(check.name)}</td><td>{_tag(check.status)}</td>"
                f'<td class="num">{_e(check.measured)}</td>'
                f'<td class="num">{_e(check.allowed)}</td>'
                f'<td class="note">{_e(check.note)}</td></tr>')
        out.append("</table></div>")

    if run.get("left_as"):
        out.append("<h2>How the unit was left</h2><ul>")
        out += [f"<li>{_e(item)}</li>" for item in run["left_as"]]
        out.append("</ul>")
    out.append('<p class="note">Nothing was written to the unit: no settings, '
               "calibration or firmware were changed by this test.</p>")
    out += ["</main>", "</body>", "</html>"]
    return "\n".join(out)


# ---------------------------------------------------------------------------
# Files
# ---------------------------------------------------------------------------

def write_report(report: ServiceReport, *, folder: Path, stem: str) -> dict:
    """Write every format into ``folder``; returns ``{label: path}``."""
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    paths = {
        "html": folder / f"{stem}.html",
        "text": folder / f"{stem}.txt",
        "csv": folder / f"{stem}.csv",
        "json": folder / f"{stem}.json",
    }
    paths["html"].write_text(render_html(report), encoding="utf-8")
    paths["text"].write_text(render_text(report), encoding="utf-8")
    paths["json"].write_text(
        json.dumps(report_dict(report), indent=2, ensure_ascii=False),
        encoding="utf-8")
    with paths["csv"].open("w", newline="", encoding="utf-8-sig") as handle:
        writer = csv.writer(handle)
        writer.writerow(["part", "section", "check", "result", "measured",
                         "allowed", "note", "key"])
        for section, check in report.checks():
            writer.writerow([section.part, section.title, check.name,
                             check.status, check.measured, check.allowed,
                             check.note, check.key])
    return paths
