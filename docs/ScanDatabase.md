# Scan Database

Open-Motion persists each scan's **corrected science record** to a
per-installation SQLite database. This document covers the rationale,
configuration, schema, lifecycle, and how to inspect the data.

## TL;DR

* **One file per installation** (typically `<scan_data>/scans.db`) that accumulates
  every scan as its own row in a `sessions` table.
* **Two data tables** — `sessions` (one row per scan) and `session_data`
  (corrected per-camera per-frame BFI/BVI/contrast/mean — the final-branch
  output of the science pipeline).
* **The DB stores corrected data only.** Raw histograms are written exclusively
  to the per-side raw CSVs (the pipeline's `Tee("raw")` → `CsvSink`); realtime
  ("live") values exist only on the in-process channels feeding the GUI and are
  never persisted. Databases created by older SDKs may contain a `session_raw`
  table and live-valued `session_data` rows — see "Legacy databases" below.
* **Opt-in at SDK construction.** Default off. Apps pass `scan_db_path=...` to
  `MotionInterface(...)`; when set, every scan writes to that file. When unset,
  the SDK falls back to writing the corrected CSV so there is always at least
  one persisted record.

## Configuration

The DB is enabled at SDK construction:

```python
from omotion import MotionInterface

iface = MotionInterface(scan_db_path="/path/to/scans.db")
iface.start()
```

`scan_db_path=None` (the default) means no DB sink is constructed; the SDK
forces the corrected CSV on instead.

The Open-Motion Bloodflow app exposes this via `app_config.json`:

| Key | Type | Default | Description |
| --- | --- | --- | --- |
| `scanDbEnabled` | bool | `false` | Toggles the SDK sink on. **Startup-only** — changing it at runtime requires an app restart because the path is fixed at `MotionInterface` construction. When `true`, the path is `<output_base>/scan_data/scans.db`. |
| `writeRawData` | bool | `false` | Raw-histogram persistence switch — gates the pipeline's `Tee("raw")`, which feeds the raw CSVs (the only raw target). |
| `writeRawDataDurationSec` | float \| null | `null` | Cap for how long raw data is recorded per scan (the raw tee's `max_duration_s`). `null` means full scan duration. |

## Configuration semantics — final-branch only

`session_data` holds the pipeline's **final-branch** output: the
interval-corrected values emitted on the `"final"` channel after each dark
interval closes (linear dark interpolation between bounding darks, shot-noise
correction, BFI/BVI calibration, and the quadratic-stencilled dark row — see
[`SciencePipeline.md`](SciencePipeline.md) §5.7). The realtime values shown
live in the GUI use a forward-predicted dark baseline and are deliberately
not stored.

Consequences:

* DB rows trail the scan by up to one dark interval (~15 s at defaults). An
  unclean shutdown (crash, power loss) loses that tail — accepted trade-off.
* The record is gapless at 40 Hz except warmup frames (1..`discard_count`)
  and the scan's terminal dark frame.

## Schema

`omotion.ScanDatabase` creates three tables and three indexes on first open. The
schema lives in [`omotion/ScanDatabase.py`](../omotion/ScanDatabase.py); this is
a reference rendering.

### `sessions`

One row per scan, written by `ScanDBSink.on_scan_start()`. The row gets
`session_end` populated when the scan completes (success or cancel).

```sql
CREATE TABLE sessions (
    id             INTEGER PRIMARY KEY,
    session_label  TEXT    NOT NULL,    -- "{scan_id}_{subject_id}" — matches CSV naming
    session_start  REAL    NOT NULL,    -- wall-clock seconds (time.time()) at scan start
    session_end    REAL,                -- wall-clock seconds at scan end
    session_notes  TEXT,                -- free text
    session_meta   TEXT                 -- JSON blob, see "Session metadata" below
);
```

#### Session metadata

`session_meta` is a JSON blob stamped at scan start by the pipeline's
`ScanDBSink.on_scan_start()` (see `omotion/pipeline/sinks.py`). Stored as
text and re-parsed on read.

```json
{
  "scan_id": "20260610_104500",
  "subject_id": "owUCEKHF",
  "operator": "tech1",
  "started_at_iso": "2026-06-10T10:45:00Z",
  "duration_sec": 3600,
  "data_semantics": "final",
  "sdk_flags": {
    "reduced_mode": false,
    "left_camera_mask": 102,
    "right_camera_mask": 102
  }
}
```

* `data_semantics: "final"` marks the session as holding final-branch
  (interval-corrected) values. **Sessions missing this key were written by
  older SDKs whose `session_data` held realtime (live-branch) values** —
  readers should treat the missing key as "legacy live-valued data".
* `sdk_flags.reduced_mode` drives the column layout chosen by
  `materialize_corrected_csv` (see "Playback" below).

### `session_data`

The corrected per-camera per-frame data — the load-bearing analytical surface.

```sql
CREATE TABLE session_data (
    id               INTEGER PRIMARY KEY,
    session_id       INTEGER NOT NULL REFERENCES sessions(id) ON DELETE CASCADE,
    cam_id           INTEGER NOT NULL,                      -- 0-indexed (0..7); -1 = side average
    side             INTEGER NOT NULL CHECK(side IN (0, 1)),-- 0 = left, 1 = right
    frame_id         INTEGER NOT NULL DEFAULT -1,           -- absolute (unwrapped) frame id
    timestamp_s      REAL    NOT NULL,                      -- seconds since scan start
    bfi              REAL,
    bvi              REAL,
    contrast         REAL,
    mean             REAL,
    quality          TEXT DEFAULT 'ok'
);

CREATE INDEX idx_session_data_session_time  ON session_data(session_id, timestamp_s);
CREATE INDEX idx_session_data_session_cam   ON session_data(session_id, side, cam_id, timestamp_s);
CREATE INDEX idx_session_data_session_frame ON session_data(session_id, frame_id);
```

Notes:

* **`cam_id = -1` means "side average"** — the reduced-mode spatial average
  across the side's enabled cameras, emitted by `SideAverageStage` on the
  `"final"` channel. In reduced mode these are the *only* rows written; in
  normal mode only per-camera rows (`cam_id` 0..7) exist.
* Metric values are stored rounded (matching the corrected CSV writer's
  precision policy). Non-finite values (NaN) are stored as NULL; a frame with
  no finite metric at all is skipped.
* `quality` is a `;`-separated list of flags, for example
  `ts_corrected;low_light`. A row with no flag reads `ok`. The flags are:
  * `ts_corrected`: the frame's timestamp was re-anchored;
  * `nan_filled`: a placeholder for a frame that never arrived;
  * `low_light`: an unlit camera. The frame sat at its dark level, so `bvi`
    is NULL (from the near-0 mean it would read 10, the top of the scale).
    `mean`, `contrast` and `bfi` are stored as computed: `contrast` and `bfi`
    are often NULL anyway, and otherwise far outside a lit camera's range
    (BFI down to the −10⁴ range). Filter on this flag. A side-average row
    counts the camera toward `contrast`, `bfi` and `mean`, but not `bvi`.
    See `SciencePipeline.md` §5.8.4–5.8.5.
  * `poor_contact`, `ambient_light`: the live contact-quality warning that was
    raised for this camera at this frame, i.e. what the operator was shown.
    With the default debounce (the bloodflow-app's too), `poor_contact` is
    raised once the rolling light average has sat below the camera's light
    threshold for 10 consecutive light frames (about 0.25 s), and cleared
    after 80 consecutive good ones (about 2 s); an unlit frame counts as poor
    contact.
    `ambient_light` is judged on dark frames only (about every 15 s), so it is
    raised and cleared one dark frame at a time. Both are written only when
    the scan request set `contact_quality` (the bloodflow-app always does), and
    only on per-camera rows. See `SciencePipeline.md` §5.12 and §11.3.

  Flags are always listed in that order, so the same set of flags is always
  the same string, for example `ts_corrected;poor_contact`. A side-average row
  (`cam_id = -1`) carries every pipeline flag of its cameras but never a
  contact-quality flag. `omotion.pipeline.quality_flags` parses and joins the
  lists.
* `timestamp_s` is **seconds since scan start**, not firmware-clock seconds.
* `cam_id` is **0-indexed**. The corrected CSV column names use 1-indexed
  cameras (e.g. `bfi_l3` is camera 3 (1-indexed) = `cam_id=2` (0-indexed)).
* Left and right sensors have **independent firmware clocks**. The shared
  t0 captures whichever side fires first; the other side's per-row
  timestamp can therefore be offset by a few ms from its sibling's.

### IMU columns on `session_data`

Schema v3 (bloodflow-app#783) adds three nullable columns to `session_data`:

```sql
ALTER TABLE session_data ADD COLUMN imu_n_samples   INTEGER;  -- IMU samples since the side's previous frame
ALTER TABLE session_data ADD COLUMN imu_accel_dev_g REAL;     -- mean of |a - 2 s running mean a|  (g)
ALTER TABLE session_data ADD COLUMN imu_gyro_dps    REAL;     -- mean of |omega|  (deg/s)
```

`imu_accel_dev_g` measures change, not tilt: each accelerometer sample is
compared with that side's own running mean over the previous 2 s, so gravity
and the chip's per-axis offset cancel (~1-3 mg at rest in any pose; no
calibration). A held new pose settles back to ~0 within 2 s.
`imu_gyro_dps` is `|omega|` with no bias removal (~1-2 deg/s at rest).

They are filled when the scan ran with `ScanRequest.imu_motion=True`:
`ImuFrameStage` averages each side's IMU samples per frame and stamps the
result onto the corrected frames when their dark interval closes, so the
values travel with the rows `ScanDBSink` writes. The IMU is per sensor
module, so every camera row of a side/frame carries the same values (in
reduced mode there is one `cam_id = -1` row per side/frame). The IMU and the
frames both run at 40 Hz on separate clocks, so `imu_n_samples` is usually 1
and sometimes 0 or 2; with 0 the two values are NULL. All three are NULL
for rows of scans recorded without the IMU, rows of a side with no IMU
stream, and all pre-migration rows.

`ScanDatabase.get_imu_frames(session_id, side=None, t_lo=None, t_hi=None)`
(or the iterator `iter_imu_frames`) collapses them to one dict per
`(side, frame_id)`, ordered by side then time, with keys `session_id, side,
frame_id, timestamp_s, n_samples, accel_dev_g, gyro_dps` and an inclusive
`timestamp_s` range.

### `database_settings`

A tiny key/value table for per-DB settings that have to outlive a single
process. Currently unused by the writer; reserved for a future
`schema_version` key.

```sql
CREATE TABLE database_settings (
    key    TEXT PRIMARY KEY,
    value  TEXT NOT NULL
);
```

## Lifecycle

`ScanDBSink` (in `omotion/pipeline/sinks.py`) is a channel-subscribed pipeline
sink — see [`SciencePipeline.md`](SciencePipeline.md) §8.2.

```
MotionInterface.start_scan(request)
        │
        │  ScanWorkflow auto-injects ScanDBSink when
        │  MotionInterface(scan_db_path=...) is set
        ▼
ScanRunner
        │  on_scan_start(meta)  ──► INSERT INTO sessions (label, meta...)
        │
        │  per closed dark interval (~15 s):
        │    IntervalClosed → "final" channel → ScanDBSink._consume_final()
        │       └── buffered rows → insert_session_data_rows (executemany)
        │
        ▼  scan ends (cancel, error, or duration reached)
on_complete()
        ├── flush remaining buffered rows
        ├── UPDATE sessions SET session_end = ...
        └── close the connection
```

* The sink is **critical**: if the DB can't be opened at scan start, the scan
  is aborted rather than run with no durable record
  (`ScanRunner.CriticalSinkError`).
* Rows buffer in memory (default 200) and flush via a single `executemany`
  transaction.
* `on_complete()` is idempotent.

## Querying

The DB is a plain SQLite file. Any tooling that speaks SQLite works.

### `sqlite3` CLI

```sh
sqlite3 /path/to/scans.db <<'SQL'
.headers on
.mode column

SELECT id, session_label,
       session_end - session_start AS duration_s,
       json_extract(session_meta, '$.subject_id')      AS subject,
       json_extract(session_meta, '$.data_semantics')  AS semantics
FROM sessions
ORDER BY session_start DESC
LIMIT 10;

-- BFI/BVI per camera for the most recent scan
SELECT side, cam_id, COUNT(*) n, MIN(bfi) bfi_lo, MAX(bfi) bfi_hi
FROM session_data
WHERE session_id = (SELECT MAX(id) FROM sessions)
GROUP BY side, cam_id
ORDER BY side, cam_id;
SQL
```

### `omotion.ScanDatabase` (Python)

```python
from omotion import ScanDatabase

db = ScanDatabase(db_path="/path/to/scans.db")
try:
    for s in db.iter_sessions():
        print(s["session_label"], s["session_meta"])

    sid = ...  # session id of interest
    for batch in db.stream_session_data(sid):
        for row in batch:
            print(row["side"], row["cam_id"], row["timestamp_s"], row["bfi"])
finally:
    db.close()
```

`session_meta` is automatically JSON-decoded into a Python dict by
`get_session` / `iter_sessions`.

## Relationship to the CSV outputs

| File | Source | Contents |
| --- | --- | --- |
| `{ts}_{subject}_{side}_mask{XX}_raw.csv` | `Tee("raw")` → `CsvSink` | **The only raw-histogram record.** Gated and capped by `ScanRequest.raw_save_max_duration_s` (`0` omits the raw tee, `None` writes the whole scan). |
| `{ts}_{subject}.csv` (corrected) | `"final"` channel → `CsvSink` | Same final-branch values as `session_data`. Opt-in when the DB is active (`writeCorrectedCsv`); forced on when no DB is configured. |
| `{ts}_{subject}_telemetry.csv` | `_TelemetryCsvWriter` listener on `ConsoleTelemetryPoller` (not a pipeline sink) | Console telemetry snapshots. Gated by `ScanRequest.write_telemetry_csv`. |
| `scans.db / session_data` | `"final"` channel → `ScanDBSink` | The corrected record (this document). |

The corrected CSV and `session_data` are fed by the same `"final"` channel, so
their values agree. One subtlety: the corrected CSV uses the minimum of left
and right timestamps for a merged row, while `session_data` stores per-side
rows with each side's own timestamp.

## Playback — rebuild a corrected CSV from the DB

`omotion.materialize_corrected_csv(db_path, session_id, output_path)`
reads `session_data` for a session and writes a corrected-format CSV
to disk that is **value-equivalent** to what `CsvSink` would have
written live. This exists so a session recorded with `csvEnabled=false`
(DB-only mode — no on-disk CSV) can still be fed to existing CSV-based
tooling like `plot_corrected_scan.py`.

```python
from omotion import materialize_corrected_csv
materialize_corrected_csv(
    "scan_data/scans.db",
    session_id=6,
    output_path="scan_data/.playback_sid6.csv",
)
```

What's preserved exactly:

- Column ordering — full 82-col layout, or the reduced 6-col layout
  (read from `session_meta.sdk_flags.reduced_mode`).
- Per-frame row layout — one row per distinct `frame_id`, merged
  across all (side, cam) cells.
- Per-frame `timestamp_s` — minimum of all contributing samples,
  same rule as `CsvSink`.
- `bfi`, `bvi`, `contrast`, `mean` and `temp` cell values.

Differences from the live `CsvSink` file:

- A NULL value is an empty cell; `CsvSink` writes the in-memory NaN as
  `nan`.
- `timestamp_s` carries the DB's 6-decimal rounding; reduced-mode
  values are rounded to 6 decimals.
- `include_quality=True` (normal mode only) appends
  `quality_l1` … `quality_r8`. The bloodflow-app's History → Export
  CSV always passes it.
- In reduced mode, a side value stored as NULL currently comes out as
  `0.0` instead of an empty cell.
- `temp_*` cells are empty for sessions recorded before schema v2
  added `session_data.temp` (issue #221).
- `include_imu=True` (both modes) appends the per-frame IMU motion
  averages (`imu_*`, schema v3) per side, after every other column:
  `imu_n_samples_left`, `imu_accel_dev_g_left`, `imu_gyro_dps_left`, then
  the same three for `right`. Cells are empty for a scan recorded without
  `ScanRequest.imu_motion`, and the two averages are empty for a frame
  whose interval held no IMU sample (`imu_n_samples` 0). Without the flag
  the IMU data is left out; read it with `ScanDatabase.get_imu_frames` or
  `iter_session_data`.

Pre-#92 Step F sessions raise `RuntimeError` — their `frame_id` rows
are all the sentinel `-1`, so the row layout can't be reconstructed.
Callers should fall back to the on-disk corrected CSV in that case.

## Legacy databases

Databases written by older SDK versions can differ in three ways. Current
code opens them safely (`CREATE TABLE IF NOT EXISTS` is idempotent and
schema migrations only ever ADD columns), but readers should know:

* **`session_raw` table** — older SDKs wrote raw histogram blobs to the DB.
  Current code neither reads nor writes that table; the data is left
  untouched. (The blobs may be zlib-compressed, indicated by the
  `compress_raw_hist` key in `database_settings`.)
* **Live-valued `session_data`** — sessions whose `session_meta` lacks
  `data_semantics` hold realtime (live-branch) values written per-frame,
  with dark frames skipped. They are *not* the corrected record.
* **`session_raw_id` column** — old `session_data` rows may carry a
  (now-meaningless) foreign key into `session_raw`. New DBs are created
  without the column; inserts name their columns explicitly so both layouts
  accept writes.

## Schema versioning and migrations

The schema version lives in **`PRAGMA user_version`** and migrations are
registered in [`omotion/db_schema.py`](../omotion/db_schema.py).
`ScanDatabase._init_schema()` calls `db_schema.upgrade()` on every open, so **a
database written by an older SDK is migrated in place the first time newer code
opens it** — that is how an app update applies a schema change. A database
already at the current version costs one `PRAGMA` read and writes nothing, so
read-only and archived databases still open.

Each migration runs in its own transaction together with its version bump, so an
interrupted update leaves the database at the last fully-applied version rather
than half-migrated. A database from a *newer* SDK raises `SchemaTooNewError`
rather than being opened and written by code that does not understand it.

> An earlier draft of this doc proposed a `schema_version` key in
> `database_settings`. `PRAGMA user_version` was chosen instead: it is readable
> before any table exists (so it works for a brand-new file), it is transactional
> with the DDL in the same transaction, and it does not depend on a table that
> might itself need migrating. Note `assert_writable()` also rewrites
> `user_version` to its current value as a no-op write probe — that is
> compatible, since it never changes the value.

**Adding a migration** (see the module docstring for the full checklist):

1. Write `_migration_00N_<name>(conn)` using individual `conn.execute()` calls.
   **Never use `executescript` inside a migration** — it issues an implicit
   `COMMIT`, which breaks the surrounding transaction and the all-or-nothing
   guarantee.
2. Append `(N, "description", fn)` to `MIGRATIONS` and bump `SCHEMA_VERSION`.
3. Write it defensively (`IF NOT EXISTS`, `_add_column_if_missing`) — databases
   in the field predate versioning and report version 0 while already carrying
   the v1 schema, so migration 1 must be a no-op on them.

**Only real, used schema belongs in `MIGRATIONS`.** Every entry lands in every
database in the field permanently, so an unused table or column becomes debt
that cannot be cleanly removed. The registry currently holds only the baseline
migration; the runner is verified in `tests/test_db_schema.py` two ways — against
a **synthetic** migration registered by monkeypatch (adds a table and alters an
existing one), and against a **checked-in legacy database**,
`tests/fixtures/legacy_scans_v0.db`. That fixture is a real pre-versioning,
pre-`frame_id` scan DB (regenerate with
`python tests/fixtures/generate_legacy_scan_db.py`), so the upgrade is exercised
against a genuine on-disk file rather than one synthesized in the test. It is
frozen on purpose and copied before use — never migrated in place.

Migrations apply identically to encrypted databases (clinical builds); SQLCipher
is stock SQLite above the cipher layer.

#### #92 Step F: `session_data.frame_id`

`session_data` originally did not carry `frame_id`, only `timestamp_s`.
Step F added the column so `materialize_corrected_csv` can merge by
the same key the live CSV writer uses (per-side clock skew makes
timestamp-based merging unreliable). `_init_schema()` runs an
idempotent `ALTER TABLE … ADD COLUMN frame_id INTEGER NOT NULL
DEFAULT -1` on legacy DBs; rows from pre-Step-F sessions get the
sentinel value `-1` and `materialize_corrected_csv` refuses to
reconstruct from them. Fresh DBs created on the post-Step-F SDK get
the column natively and a `(session_id, frame_id)` index for fast
lookups.
