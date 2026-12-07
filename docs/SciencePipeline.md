# Open-Motion Science Pipeline — Technical Reference

**Implementation:** `omotion/pipeline/` — a stage-based, channel-dispatched pipeline package. The entry point is `omotion.pipeline.factory.default_pipeline()`, which composes the canonical chain of stages used by every live scan and CSV replay.

**Audience:**

1. **Scientists and engineers** who need a mathematically precise description of every transformation between the FPGA's raw 1024-bin histogram and the BFI/BVI values that appear in the corrected CSV, the scan DB, and the live UI.
2. **Contributors** extending a stage, adding a new sink, or wiring a new source. The "Architecture overview", "Stages", "Channels", and "Sinks" sections describe the contracts you must satisfy.
3. **Auditors** who need a static, end-to-end account of how raw acquisition data becomes the clinical output. Every transformation, every fallback, and every guard rail described below is implemented in the cited file at the cited line; the field-ownership table (§2) lists which stage is permitted to write each field of the in-flight `FrameBatch`.

---

## 1. Architecture overview

A scan is driven by a `ScanRunner` (`omotion/pipeline/runner.py`). It pulls `FrameBatch` objects from a `Source`, passes each batch through a `Pipeline` of `Stage`s, and dispatches the resulting events to subscribed `Sink`s on named channels.

```
┌────────────┐   FrameBatch  ┌─────────────────────────────────────────┐
│   Source   ├──────────────►│           Pipeline (Stage list)         │
│ (live USB, │  N frames per │ Classify → TelemetryIngest* → Tee(raw) →│
│ CSV)       │  batch        │ TimestampRepair → NoiseFloor → Moments →│
└────────────┘               │ PedestalSub → DarkCorrection →          │
                             │ ShotNoise → BfiBvi → DarkFrameHold →    │
                             │ SideAvg → Tee(live)                     │
                             └──────────────┬──────────────────────────┘
                                            │ batch.events (LiveEmit /
                                            │ IntervalClosed / diagnostics)
                                            ▼
                              ┌──────────────────────────┐
                              │       ScanRunner         │
                              │  channel-based dispatch  │
                              └─┬─────┬──────┬─────┬────┘
                                │     │      │     │
                              raw  live(_side) final diagnostics
                                │     │      │     │
                                ▼     ▼      ▼     ▼
                                  Sinks (CsvSink, ScanDBSink,
                                  DiagnosticsLogSink, app
                                  live/final plot sinks, …)
```

(*TelemetryIngest is present when a `TelemetryAggregator` is wired — every
live scan with a running console telemetry poller. The poller also feeds the
per-scan telemetry CSV via a separate listener, outside the pipeline. See §9.)

The pipeline is **pure transformation**: stages mutate a typed `FrameBatch` dataclass in place and append events to `batch.events`. They never perform I/O. All side effects — file writes, UI emission, DB inserts — happen in sinks downstream of the runner.

Three things characterise this design and make it auditable:

- **One owner per field.** Each field on `FrameBatch` is written by exactly one stage. The ownership table (§2) is part of the contract; tests assert it.
- **No global mutable state.** Per-scan state (pedestal values, calibration arrays, dark history) is constructor-injected into stages and reset by `Pipeline.reset()` at scan start.
- **Channel-based output.** Sinks declare which channels they care about (`channels: set[str]`). The runner dispatches each `LiveEmit` / `IntervalClosed` event to the matching sinks. Adding a new consumer is a class with a `channels` set and a `consume(channel, payload)` method; no pipeline code changes.

---

## 2. The FrameBatch

`omotion/pipeline/batch.py` defines `FrameBatch`, the typed data carrier that flows through every stage. All per-frame fields are NumPy arrays of shape `(N, …)`, where N is the batch size (typically 10–100 frames). Stages mutate the batch in place for performance — no per-batch allocation churn.

### 2.1 Field ownership

| Field | Shape | Owner stage | Meaning |
|---|---|---|---|
| `cam_ids` | `(N,)` int8 | Source (parse) | Camera index 0..7 |
| `frame_ids` | `(N,)` uint8 | Source (parse) | Firmware rolling 8-bit counter |
| `side_ids` | `(N,)` int8 | Source (parse) | Sensor module: 0 left, 1 right |
| `packet_ids` | `(N,)` int64 | Source (parse) | Per-side source-packet ordinal; rows from one packet share an id |
| `raw_histograms` | `(N, 2, 8, 1024)` uint32 | Source (parse) | Raw 1024-bin histogram per side × cam; mutated in place by NoiseFloorStage |
| `temperature_c` | `(N, 2, 8)` float32 | Source (parse) | Sensor-reported temperature |
| `timestamp_s` | `(N,)` float64 | Source (parse) | Sensor timestamp; normalised to scan start by `_BaseSource` |
| `pdc` | `(N,)` float32 \| None | TelemetryIngestStage (or replay source) | PDC reading (mA) at the frame's capture time; NaN before the first telemetry sample; None when no aggregator is wired |
| `tcm` | `(N,)` int64 \| None | TelemetryIngestStage (or replay source) | MCU trigger counter (lsync pulses) |
| `tcl` | `(N,)` int64 \| None | TelemetryIngestStage (or replay source) | Laser trigger counter |
| `abs_frame_ids` | `(N,)` int64 | FrameClassificationStage | Monotonic unwrapped frame counter |
| `frame_type` | `(N,)` `<U8` | FrameClassificationStage | One of `"warmup"`, `"dark"`, `"light"`, `"stale"` |
| `quality` | `(N,)` `<U14` | TimestampRepairStage | `"ok"`, `"ts_corrected"` (timestamp rewritten), or `"nan_filled"` (synthetic gap placeholder) — see §5.4 |
| `mean_raw` | `(N, 2, 8)` float32 | MomentsStage | First moment μ₁ of raw histogram (NaN where count == 0) |
| `std_raw` | `(N, 2, 8)` float32 | MomentsStage | √(μ₂ − μ₁²) of raw histogram |
| `contrast_raw` | always `None` | MomentsStage | Reserved; pedestal-subtracted contrast is computed downstream |
| `subtracted_mean` | `(N, 2, 8)` float32 | PedestalSubtractionStage | `max(0, mean_raw − pedestal)` |
| `dark_baseline_rt` | `(N, 2, 8)` float32 | DarkCorrectionStage | Realtime-predicted dark baseline û₁ (NaN before first dark) |
| `mean_dc_rt` | `(N, 2, 8)` float32 | DarkCorrectionStage | `mean_raw − û₁` (best-effort dark-subtracted mean) |
| `std_dc_rt` | `(N, 2, 8)` float32 | DarkCorrectionStage | √(std_raw² − σ̂²) (best-effort dark-subtracted std) |
| `std_sn_rt` | `(N, 2, 8)` float32 | ShotNoiseCorrectionStage | std after Poisson shot-noise removal |
| `contrast_sn_rt` | `(N, 2, 8)` float32 | ShotNoiseCorrectionStage | `std_sn_rt / mean_dc_rt`, **NaN** where mean ≤ 0 or non-finite (no measurement — see §5.9) |
| `bfi_live` | `(N, 2, 8)` float32 | BfiBviStage | BFI from realtime corrected (K, μ₁) via calibration |
| `bvi_live` | `(N, 2, 8)` float32 | BfiBviStage | BVI from realtime corrected mean via calibration |
| `events` | `list[BatchEvent]` | Stages append | Out-of-band events: `LiveEmit`, `IntervalClosed`, diagnostics. Reduced-mode side averages ride here too: realtime as `LiveEmit(channel="live_side", SideAverageSample)`, corrected as synthetic `IntervalClosed` intervals whose frames carry `cam_id=-1` (see §5.11) |

### 2.2 BatchEvent types

Stages produce events when something doesn't fit cleanly into per-frame arrays. The runner inspects `batch.events` after the pipeline returns and dispatches each event to the right channel.

| Event | Producer | Routed to |
|---|---|---|
| `LiveEmit(channel, payload)` | `Tee` stages, `SideAverageStage` (realtime path, `"live_side"`), `ContactQualityStage` (`"contact_quality"`) | The named channel's sinks |
| `IntervalClosed(corrected_batch)` | `DarkCorrectionStage` (per-camera; enriched + stencilled downstream), `SideAverageStage` (reduced-mode `cam_id=-1` side averages) | `"final"` channel sinks |
| `DarkIntegrityWarning(...)` | `DarkIntegrityGuard` (inside DarkCorrectionStage) | `"diagnostics"` |
| `StencilFallback(...)` | `DarkFrameQuadraticStencil` (inside DarkFrameHoldStage) | `"diagnostics"` |
| `PipelineError(...)` | `ScanRunner` (a stage raised; the batch was dropped, state preserved) | `"diagnostics"` |
| `TimestampMisalignmentWindow(...)` | `TimestampRepairStage` (per-side coalesced window; the terminal stop-frame artifact — the firmware's laser-off frame fires ~150 ms off-grid at every scan stop — is reclassified at INFO and NOT reported) | `"diagnostics"` |
| `FrameIdConsensusCorrection(...)` | `FrameClassificationStage` — one camera's wire frame_id repaired to the packet majority before unwrap; frame data preserved (§5.1) | `"diagnostics"` |
| `FrameIdPacketAnomaly(...)` | `FrameClassificationStage` — packet frame_ids disagree with no strict majority; the inconsistent frames are quarantined per camera (§5.1) | `"diagnostics"` |
| `FrameQuarantined(...)` | `FrameClassificationStage` — one row failed the counter/clock adjudication; includes packet, wire, prior absolute frame/clock anchor, step, elapsed-time, and reason evidence (§5.1) | `"diagnostics"` |
| `CameraStreamGap(...)` | `FrameClassificationStage` — an enabled camera was absent from more than eight source packets, or subsequently resumed; includes side/camera, packet/timestamp bounds, state, and missed count (§5.1) | `"diagnostics"` |
| `TimestampRepairInputAnomaly(...)` | `TimestampRepairStage` — a packet timestamp was reused across captures (frozen clock); one event per (side, value) (§5.4) | `"diagnostics"` |
| `FrameGapFillAnomaly(...)` | `TimestampRepairStage` — a per-camera abs_frame_id gap was back-filled with `nan_filled` placeholders (§5.4) | `"diagnostics"` |
| `TerminalDarkResult(...)` | `DarkCorrectionStage.on_scan_stop` | `"diagnostics"` |
| `TriggerStateEvent(...)` | `ScanWorkflow` (out of band, via `ScanRunner.dispatch_event`) | `"diagnostics"` |

---

## 3. The Stage protocol

`omotion/pipeline/pipeline.py` defines the contract:

```python
@runtime_checkable
class Stage(Protocol):
    name: str
    def process(self, batch: FrameBatch) -> FrameBatch: ...
    def reset(self) -> None: ...
```

Stages may also implement an optional `on_scan_stop(batch)` lifecycle hook (used by `DarkCorrectionStage` for the terminal-dark flush — see §6.6).

`Pipeline.process(batch)` calls each stage's `process()` in order. `Pipeline.reset()` calls every stage's `reset()` and is invoked at scan start / replay reuse. If a stage raises mid-scan, `ScanRunner` drops that batch but preserves stage state so the next batch can resume the existing frame and dark-history sequence.

The full chain assembled by `default_pipeline()` is:

```
FrameClassificationStage
TelemetryIngestStage                                       # when telemetry wired
Tee("raw", max_duration_s=…)                              # conditional
TimestampRepairStage
NoiseFloorStage
MomentsStage
PedestalSubtractionStage
DarkCorrectionStage
ShotNoiseCorrectionStage
BfiBviStage
DarkFrameHoldStage
SideAverageStage             (reduced mode; emits LiveEmit "live_side" +
                              cam_id=-1 IntervalClosed → "final")
ContactQualityStage          (when ScanRequest.contact_quality is set; emits
                              LiveEmit "contact_quality", stamps quality)
Tee("live", filter=ft not in {"warmup","stale"})
```

---

## 4. Hardware context

- **Cameras:** up to 8 OX02C1B cameras per sensor module, up to 2 sensor modules (left + right), 16 cameras max.
- **Frame rate:** 40 Hz, frame sync controlled by the console MCU.
- **Histogram:** 1024 bins per camera per frame, 32-bit counts. A valid frame's bin sum equals its pixel count plus a constant 6-count sentinel — **2,457,606** for the full 1920 × 1280 frame, or **2,201,606** for the debug-cropped 1720 × 1280 frame (`DEBUG_FLAG_CAMERA_CROP`, sensor-fw #86). The parser validates against the set `EXPECTED_HISTOGRAM_SUMS` in `omotion/MotionProcessing.py` (`EXPECTED_HISTOGRAM_SUM` remains the full-frame single value); frames matching none of the valid totals are dropped before they reach the pipeline. Science moments are normalized by the per-frame pixel count, so they are unaffected by which geometry is streaming.
- **Dark frame protocol:** the firmware deterministically cuts laser illumination on a fixed schedule (see the frame-type table in §5.1). The pipeline never has to infer dark/light from the data.
- **Frame ID:** each histogram packet carries an 8-bit rolling counter (0–255). The pipeline unwraps this per `(side, cam_id)` pair (§5.1).
- **Pedestal:** the camera-reported value at zero illumination. Per-side, firmware-version-keyed: 64.0 DN for sensor firmware ≤ 1.5.2, 128.0 DN after. `omotion/pipeline/pedestal.py` resolves this from the connected sensors at scan start (`SensorPedestals.from_sensors(left, right)`).

---

## 5. Stage reference

The remaining sections describe each stage's math and side effects. The order matches the pipeline order built by `default_pipeline()`.

### 5.1 FrameClassificationStage

**File:** `omotion/pipeline/stages/classify.py`. **Writes:** `abs_frame_ids`, `frame_type`.

Per `(side, cam_id)` pair, the stage maintains a `_FrameUnwrapper`. The side
comes from `batch.side_ids`, which the source sets authoritatively — it is
never inferred from the histogram payload (a zero-filled row would misroute
to side 0).

**Packet consensus (before unwrapping).** `LiveUsbSource` preserves the parser's
packet boundary as `batch.packet_ids`; cameras in one USB packet must agree on
frame_id. Timestamp equality is deliberately not used as packet identity,
because a frozen sensor clock can repeat one value across multiple packets.
When one camera disagrees and
a strict majority exists (≥ 3 cameras), the dissenting rows are repaired to
the majority value — the frame's histogram data is good, only its label
byte was corrupted in flight, so repairing beats discarding
(`FrameIdConsensusCorrection`, zero data loss). The correction feeds the
unwrapper only; `batch.frame_ids` — and therefore the raw CSV — always
keeps the wire value. A disagreement with no strict majority (two cameras,
or a tie) emits `FrameIdPacketAnomaly` and falls through to the per-camera
check below, which quarantines exactly the inconsistent frames.

**Frame-ID unwrap.** The firmware's 8-bit counter wraps from 255 → 0; the
unwrapper turns it into a monotonic `abs_frame_id = epoch * 256 + raw`.
Both the counter and the capture timestamp travel over a noise-exposed link
(FPGA → MCU), so the unwrapper treats them as **two witnesses to the same
event**. Counter state and the trusted clock anchor are kept separately: a
single-step timestamp outlier may advance the counter without becoming the
next clock anchor. Each frame's
*signed* 8-bit step from the last accepted frame,
`step = ((raw - last_raw + 128) & 0xFF) - 128`, is judged in order:

1. **`step ≤ 0` (backward or duplicate)** → rejected as `"stale"`. Covers
   leftover buffer contents at scan start (raw `1, 255, 173, 4, 5 …`),
   mid-scan counter blips, and corrupted frame_ids that happen to read
   backward. Unwrapper state is untouched, so the next genuine frame
   resumes the sequence.
2. **Single forward step** → accepted. When its timestamp disagrees with the
   trusted clock anchor, the counter advances but the clock anchor does not;
   TimestampRepairStage repairs that one timestamp without poisoning future
   classification.
3. **Forward step 2–8** → accepted only when elapsed time supports the full
   step (slack: 12 ms or 10 % of the claimed duration, whichever is larger).
   This admits bounded real packet loss but rejects a shared off-by-one frame
   id whose timestamp stayed on the ordinary cadence.
4. **Forward step > 8, or any step the clock contradicts** → quarantined. If
   the device clock places the frame at an absolute id whose low byte is its
   wire id (`clock_abs + round(elapsed / 25 ms)`, ±1 for crystal drift over
   long gaps), that id is held as a resynchronization candidate. If the next
   row advances by exactly one frame and 25 ms, the stream re-anchors there
   with the epoch taken from the clock; otherwise the candidate is discarded
   and the prior accepted state remains intact. A corrupted frame id fails the
   first test (its low byte won't match the clock); one jointly corrupted
   counter/timestamp pair (for example `frame_id +64`, `timestamp +1.6 s`)
   fails the second, because the next clean row doesn't continue it. A real
   gap of any length, one camera or a whole module, passes both, and only
   its first resumed row is lost. Before #286 this path also required the
   source-packet delivery monitor to have seen that camera go missing, which
   a whole-module gap never shows (there are no packets at all), so a
   module-wide skip of more than eight frames locked the side out until the
   8-bit id wrapped (6.4 s) and left its absolute ids 256 low for the rest of
   the scan. The epoch also comes from the clock for gaps past 127 frames,
   which the 8-bit id alone cannot express (a gap of 256·n + 1 frames reads
   as a single +1 step).

There is an unavoidable boundary: a small counter jump (2–8) accompanied by
the exactly matching clock jump is indistinguishable from real bounded packet
loss without a third independent capture witness. It is accepted and the
missing ids are represented as NaN gaps; the raw rows and diagnostics preserve
the evidence. The hard bound makes that ambiguity finite and fail-closed for
larger claims.

**Stale-first guard.** The very first accepted frame for any `(side, cam_id)`
must have `raw_frame_id == 1`. Any other leading value is quarantined without
seeding state, so a garbage prefix cannot wedge or offset the unwrapper; a
later `1` starts the sequence normally.

**Camera delivery warning.** The factory passes the enabled left/right camera
masks into this stage. For every source packet, the stage compares its camera
rows to that side's enabled mask. Eight consecutive missing captures produce
no alert; the ninth emits one error-level log and a `CameraStreamGap` event
with `state="missing"`. Continued absence is coalesced. The next row from that camera
emits one recovery log and `CameraStreamGap(state="resumed")` with the total
missed count. These are early observability signals only: the existing
prolonged-loss/disconnect path remains responsible for halting the scan.

Every rejection emits `FrameQuarantined`, is counted by reason (first example
logged live, totals summarised at scan stop), and is labelled `"stale"`.
Science stages and live tees exclude stale rows. The raw tee and `CsvSink`
retain them intentionally, preserving the wire evidence needed in post.

**Frame-type labelling.** With `d = discard_count` (default 9) and `Δ = dark_interval` (default 600):

| Condition | `frame_type` |
|---|---|
| unwrapper rejected the frame (rule 1 or 4 above), or leading stale run | `"stale"` |
| `abs_id ≤ d` | `"warmup"` |
| `abs_id == d + 1` OR (`abs_id > d + 1` AND `(abs_id - 1) mod Δ == 0`) | `"dark"` |
| otherwise | `"light"` |

Under the defaults, dark frames occur at `n = 10, 601, 1201, 1801, …`. Every other frame with `n > d` is `"light"`.

### 5.2 TelemetryIngestStage

**File:** `omotion/pipeline/telemetry.py`. **Writes:** `pdc`, `tcm`, `tcl`.
Present only when `default_pipeline(telemetry=...)` receives a
`TelemetryAggregator` (every live scan with a running console telemetry
poller; omitted for replays and tests).

Stamps each frame with the most recent `TelemetrySample` at-or-before the
frame's capture time: `pdc[i]` (photodiode current, mA), `tcm[i]` (MCU
trigger count), `tcl[i]` (laser trigger count). Frames before the first
sample get `pdc = NaN`, `tcm = tcl = 0`. The raw CSV writes the NaN `pdc` as
a blank cell but the zero counters as `0.0` (§8.1).

**Clock bridging.** Frame timestamps are sensor-firmware clock normalised
to scan start; telemetry samples carry host `time.time()`. The stage
captures `wall_offset = time.time() − first_frame_ts` on its first
non-empty batch — alignment error is bounded by the source's flush
latency (~0.25 s), comfortably inside the poller's ~10 Hz cadence.

`reset()` re-anchors the offset but deliberately does **not** clear the
aggregator — telemetry history is owned by the scan, not the pipeline pass.

### 5.3 Tee("raw")

**File:** `omotion/pipeline/tee.py`. **Writes:** appends `LiveEmit(channel="raw", payload=batch)`.

Positional marker. Routes a snapshot of the full wire FrameBatch — including
warmup and quarantined `"stale"` rows — to any sink subscribed to `"raw"`
(e.g. `CsvSink`). One gate can suppress emission:

- `max_duration_s` — once the batch's first timestamp exceeds this cap, no further raw emission (used to bound raw-CSV file size on long clinical scans)

If `raw_save_max_duration_s=0` is passed to `default_pipeline()`, the raw tee is omitted entirely.

### 5.4 TimestampRepairStage

**File:** `omotion/pipeline/stages/timestamp_repair.py`. **Writes:** `quality`;
rewrites `timestamp_s` in place for flagged frames; inserts synthetic
`nan_filled` rows (the only case that rebuilds the batch); appends
`TimestampMisalignmentWindow` diagnostics events.

Sits after the raw tee so the raw CSV always records the *pre-repair* wire
capture (the tee snapshots for exactly this reason), and before the science
stages so everything downstream sees repaired time.

**Division of labour with §5.1:** a corrupted frame *counter* is quarantined
by the unwrapper and never reaches this stage. This stage owns the other
corruption: frames whose counter is honest but whose *timestamp* is not
(the stage's original design case). Each frame is checked by cadence:

- **Cadence deviation.** Per `(side, cam)`, a frame's
  `Δt` from the last good frame should be `fid_gap × T` where `T` is the
  frame period (started at 25 ms, refined by an EMA over clean single-step
  intervals to track the real ~25.02 ms cadence). Deviation beyond
  `tolerance_s` (default 8 ms) flags the frame. An `abs_frame_id`
  regression here (impossible for unwrapper-accepted frames) is flagged
  rather than trusted.

Packet/frame-id integrity is not re-derived here. It was already decided in
§5.1 from `packet_ids`; grouping equal timestamps here would turn a frozen
clock into a false frame-id anomaly.

**Correction.** A flagged frame's timestamp is rewritten by interpolating
between the camera's last good frame and the next good frame in the batch
(distributed by frame-id count). A right-anchor candidate is only trusted
if its own timestamp is consistent with the left anchor at the nominal
cadence — otherwise a yet-to-be-flagged corrupt frame could anchor the
correction. With no usable right anchor the fallback is
`left_ts + gap × T`. Corrected rows get `quality = "ts_corrected"`.

**Gap placeholders.** A gap in a camera's `abs_frame_id` sequence (frames
lost to USB, or quarantined by §5.1) is back-filled with synthetic rows —
zero histograms, `frame_type = "light"`, `quality = "nan_filled"`,
timestamps interpolated across the gap — and reported per gap as a
`FrameGapFillAnomaly`. Downstream, the zero histogram yields NaN moments,
so placeholders render as honest gaps: sinks store NULLs and the realtime
side average skips them (§5.11).

**Frozen-clock evidence.** When the frame counter advances but the packet
timestamp is a reuse of the camera's previous wire value, one
`TimestampRepairInputAnomaly` is emitted per (side, frozen value); the
affected frames are re-timestamped through the normal correction path.

**Misalignment windows.** Contiguous flagged runs are tracked per side and
reported as one coalesced record each: a `TimestampMisalignmentWindow`
event on the `"diagnostics"` channel (always — the scan DB summary must be
complete) and one WARNING log line, throttled to one per side per 2 s with
a suppressed-window count on the next emitted line. The throttle exists
because sustained intermittent corruption churns windows on nearly every
bad→good alternation — unthrottled, the "coalesced" design degrades into a
per-frame log flood (the sdk#220 sustained-corruption presentation). Scan stop
flushes with the throttle bypassed.

**Terminal stop frame.** The firmware's laser-off frame fires ~150 ms off
the 25 ms grid at every scan stop. A window still open at `on_scan_stop`
in which every flagged frame is the last its camera produced (one per
camera), all cameras share the same final wire frame id, and every residual
is between 75 and 250 ms is reclassified as this expected artifact: logged at INFO and
excluded from the misalignment record. A scan-level summary WARNING
(window count, frames re-timestamped, frames NaN-filled, % of scan
affected) closes out any scan where a genuine correction occurred.

### 5.5 NoiseFloorStage

**File:** `omotion/pipeline/stages/noise_floor.py`. **Writes:** mutates `raw_histograms` in place (no new field).

Zeroes histogram bins whose count is strictly below `threshold` (default 10). Implemented as a single `np.putmask`:

```
np.putmask(raw_histograms, raw_histograms < threshold, 0)
```

**Rationale:** low-count bins are dominated by read noise. Zeroing them before moment computation tightens μ₁ and σ against detector noise tails without affecting bins carrying real photon counts.

### 5.6 MomentsStage

**File:** `omotion/pipeline/stages/moments.py`. **Writes:** `mean_raw`, `std_raw`. Leaves `contrast_raw = None`.

Fully vectorised across `(N, 2, 8)`:

```
k          = arange(1024)
counts     = h.sum(axis=-1)                    # (N, 2, 8)
safe       = where(counts > 0, counts, 1)
μ₁         = einsum('nsci,i->nsc', h, k)    / safe
μ₂         = einsum('nsci,i->nsc', h, k²)   / safe
var        = max(μ₂ − μ₁², 0)                  # numerical floor
σ          = √var
mean_raw   = where(counts > 0, μ₁, NaN)
std_raw    = σ
```

`contrast_raw` is intentionally left `None`. The valid speckle contrast definition is `K = σ / (μ₁ − pedestal)`, and MomentsStage doesn't know the pedestal; pedestal-subtracted contrast is computed downstream by `ShotNoiseCorrectionStage` (after `mean_dc_rt` is available).

### 5.7 PedestalSubtractionStage

**File:** `omotion/pipeline/stages/pedestal_sub.py`. **Writes:** `subtracted_mean`.

Per-side pedestal subtraction with a clamp at zero:

```
subtracted_mean = max(0, mean_raw − pedestal)        # per-side broadcast (1, 2, 1)
```

`subtracted_mean` is the right quantity for measuring **ambient light on a dark frame** — its baseline is the zero-light pedestal, so any non-zero value is stray light leaking onto the sensor. `ContactQualityWorkflow` reads it that way for its AMBIENT_LIGHT threshold on dark frames (§11.2). For light frames, the right "intensity" quantity is `mean_dc_rt` (mean above the just-measured dark baseline, not above pedestal) — the live UI emits it, and `_ContactQualitySink` reads it for the POOR_CONTACT threshold. The dark-correction path uses `mean_raw` (un-pedestal-subtracted) directly, because the pedestal cancels exactly when you subtract one dark mean from one light mean — both terms carry the same pedestal.

### 5.8 DarkCorrectionStage

**File:** `omotion/pipeline/stages/dark.py`. **Writes:** `dark_baseline_rt`, `mean_dc_rt`, `std_dc_rt`. Appends `IntervalClosed` and `DarkIntegrityWarning` events.

This is the largest stage. It runs **two parallel corrections**:

- **Realtime (per-frame, predicted)** — produces `dark_baseline_rt`, `mean_dc_rt`, `std_dc_rt` on every light frame using the rolling dark history. Available immediately; lower fidelity at interval boundaries. Used by the live UI.
- **Batched (per dark-interval, interpolated)** — buffers all light frames in the open interval, and when the closing dark arrives, emits `IntervalClosed` carrying a raw `CorrectedInterval` (dark-subtracted mean/std only). The event is then **mutated in place by the downstream stages in the same pass**: `ShotNoiseCorrectionStage` applies shot-noise correction (§5.8.5 math), `BfiBviStage` upgrades it to an `EnrichedCorrectedInterval` with calibrated BFI/BVI, and `DarkFrameHoldStage` prepends the quadratic-stencilled dark row (§5.8.6). By the time the runner dispatches it to the `"final"` channel it is the fully corrected interval. Used by the corrected CSV, the scan DB, and any consumer that needs reproducible offline-grade output.

The realtime predictor and the batched corrector share one `DarkHistory` (a per-`(side, cam_id)` ring buffer of `DarkObservation(t, u1, std)`, default capacity 4).

#### 5.8.1 DarkIntegrityGuard (dark frames)

A genuine dark frame's μ₁ should be within ~5 DN of the sensor pedestal. Any higher and the laser likely wasn't actually off (firmware off-by-one, unwrapper alignment quirk). The guard appends a `DarkIntegrityWarning(side, cam_id, abs_frame_id, u1, pedestal, threshold)` event — a diagnostic, not a drop signal. The frame is still appended to history and used downstream.

#### 5.8.2 HybridRealtimePredictor — realtime baseline

**Why this exists.** The batched corrector waits for both bounding darks of an interval before emitting, then linearly interpolates the dark baseline backward across the interval. That's accurate but lagged by up to one full dark interval (~15 s at default settings). The realtime stream emits **immediately** with a forward-estimate of where the next dark *would* fall, so the operator's live trace is continuously dark-corrected.

**Algorithm.** Given the rolling history `D` for one camera and a target light-frame time `t`:

```
case |D| == 0  (warmup, no darks yet):
    no realtime correction emitted for this frame
    (mean_dc_rt[i, side, cam] = NaN)

case |D| == 1  (warmup, one dark):
    û₁ = D[-1].u1                              # zero-order hold
    σ̂  = D[-1].std                             # zero-order hold

case |D| >= 2  (steady state):
    û₁ = mean( last min(3, |D|) entries of D.u1 )      # avg of last 3 (ZOH if fewer)
    let a = D[-2], b = D[-1]
    let Δt = b.t − a.t
    if Δt <= 0:
        σ̂ = b.std                              # degenerate timestamps → ZOH
    else:
        slope = (b.std − a.std) / Δt
        σ̂ = b.std + slope · (t − b.t)         # linear extrapolation in time
```

In plain terms: the **mean baseline** is an average of the last few darks (stable against single-frame noise); the **std baseline** is linearly extrapolated forward from the two most recent darks (tracks slow drift in dark noise across an interval). When only one dark exists, both fall back to a zero-order hold so a realtime sample can be emitted as soon as the very first scheduled dark has arrived (relaxed from a prior "wait for two darks" rule).

**Application.** Given the predicted `(û₁, σ̂)`:

```
mean_dc_rt[i, side, cam]      = mean_raw − û₁
σ²_raw                          = std_raw²
σ²_dc                           = max(0, σ²_raw − σ̂²)
std_dc_rt[i, side, cam]        = √σ²_dc
dark_baseline_rt[i, side, cam] = û₁
```

`mean_dc_rt` and `std_dc_rt` feed ShotNoiseCorrectionStage (§5.9) and ultimately BfiBviStage (§5.10), producing the per-frame realtime BFI/BVI seen by the live UI.

The pedestal cancels exactly in `mean_raw − û₁` because both terms carry the same pedestal; no explicit pedestal subtraction occurs in this path.

#### 5.8.3 PendingInterval — batched buffering

For each `(side, cam_id)` the stage holds a `PendingInterval` with:

- `_left: _DarkBoundary` — the most recent dark observation (sets the interval's left edge)
- `_light: list[_LightSample]` — all light frames received since `_left` was set
- `_right: _DarkBoundary` — the next dark observation (closes the interval)

On every dark frame: append to history and either set `_left` (first dark) or set `_right` and flush. On every light frame: append to `_light`.

When `_right` is set, `flush()` returns a closed `Interval` and rolls `_left ← _right` for the next pass.

#### 5.8.4 LinearInterpolation — batched correction (§8.1, §8.2)

For each light frame `lf` in the closed interval `[D_prev, D_next]`:

```
t_frac        = (lf.t − D_prev.t) / (D_next.t − D_prev.t)        ∈ [0, 1]
baseline_u1   = D_prev.u1  + t_frac · (D_next.u1  − D_prev.u1)
baseline_var  = D_prev.std² + t_frac · (D_next.std² − D_prev.std²)

mean          = lf.u1 − baseline_u1
raw_var       = max(0, lf.u2 − lf.u1²)
corrected_var = max(0, raw_var − baseline_var)
std           = √corrected_var
```

The two clamps to zero prevent imaginary standard deviations when dark subtraction over-corrects due to statistical fluctuations. The result is a `CorrectedFrame(abs_frame_id, t, side, cam_id, mean, std, raw_u1, raw_var, dark_var)`.

**Unlit frames.** A light frame whose raw mean sits at the dark level, `u1 ≤ pedestal + 5` DN, was not lit: a covered sensor, a lifted sensor or a decoupled fiber. This is the same dark-like test the realtime path applies (`low_light_rt`, §11.3), and `DarkCorrectionStage` makes it once per frame for both paths. Such a frame keeps its `mean` (a value near 0 is a real reading) and its `std`, and `low_light` is added to its `quality` flags (a `;`-separated list, `omotion.pipeline.quality_flags`). Downstream, its contrast and BFI are computed like any frame's; its BVI is NaN (§5.8.5).

#### 5.8.5 Enrichment — shot-noise correction + BFI/BVI calibration

After linear interpolation, the in-flight `IntervalClosed` event is enriched by the **downstream stages in the same pipeline pass**: `ShotNoiseCorrectionStage` applies shot-noise correction to each `CorrectedFrame`, then `BfiBviStage` replaces the payload with an `EnrichedCorrectedInterval` of `EnrichedCorrectedFrame`s. Same math as the realtime arrays (§5.9, §5.10) but applied once per interval — the dark-frame stencil (§5.8.6) interpolates already-enriched values, not raw means.

For one corrected frame `f`:

```
g_cam         = CAMERA_GAIN_MAP[cam_id % 8]

if not isfinite(f.mean):                          # NaN-fill row
    f.std, contrast = NaN, NaN                    # (see "invalid input" below)
else:
    shot_var  = ADC_GAIN · max(0, f.mean) · g_cam
    corr_var  = f.std² − shot_var
    if corr_var < 0:                              # below the Poisson floor
        f.std, contrast = NaN, NaN                # speckle var unresolvable
    else:
        shot_std  = √corr_var
        contrast  = shot_std / f.mean   if f.mean > 0 else NaN

bfi           = (1 − (contrast − c_min) / (c_max − c_min)) · 10
bvi           = (1 − (f.mean   − i_min) / (i_max − i_min)) · 10
                if "low_light" not in f.quality else NaN   # unlit (§5.8.4)
```

When `c_min == c_max` (degenerate calibration), the fallback is identity scaling: `bfi = contrast · 10`, `bvi = mean · 10`.

**Invalid input never becomes a finite reading.** A frame with no usable signal yields `contrast = NaN`, so `bfi` comes out NaN and `ScanDBSink` stores it as NULL. Three distinct inputs reach that state:

1. a NaN-fill row standing in for a dropped frame (non-finite mean),
2. a camera whose dark-subtracted mean is `≤ 0`,
3. a frame whose measured variance falls **below the Poisson floor** (`f.std² < shot_var`). That is unphysical — the speckle variance cannot be resolved, so it is reported unresolvable rather than clamped to zero.

`bvi` is computed from the mean in every case except 1, which has no mean.

**Unlit frames are stored as computed, except BVI** (`quality` flag `low_light`, §5.8.4; decided 2026-11-09, issue #341). Case 2 is almost always an unlit frame. But an unlit frame's mean scatters around zero, and where it lands slightly *above* zero with a little residual variance, none of the three cases applies: `std / mean` comes out in the tens to thousands and BFI far below zero. A fiber-unplugged bench scan stored about 2,100 such BFI values, down to −114,060. They are kept, contrast and BFI alike, and the `low_light` flag marks them; anything that reads the stored record should filter on it. BVI is the one value an unlit frame never stores: from its ~0 mean it would read near 10, the top of the scale, on every row. A stencilled dark row next to unlit frames (§5.8.6) is flagged `low_light` and stores no BVI either.

Case 3 matters as much as cases 1 and 2: clamping to `√0 = 0` produced `contrast = 0.0` from a *positive* mean, sailing past any `mean <= 0` guard. On a pitch-dark bench scan (fiber unplugged, 9456 corrected frames) cases 1+2 accounted for 3200 frames and case 3 for a further **4151** — 44% of the scan reported as maximal flow. Emitting `0.0` instead (as the batch path did before issue #114) placed the frame at `C_min`, i.e. the *calibrated maximum*: `bfi = (1 + c_min/c_span) · 10` — 10.0 at default calibration, indistinguishable from real top-of-scale flow and silently averaged into the reduced-mode side average by `SideAverageStage`'s `nanmean`. A *measured* contrast of exactly 0 is still a real observation and still maps to BFI 10.0; only missing/undefined values are NaN. Constants:

| Symbol | Value | Defined in |
|---|---|---|
| `ADC_GAIN` | `(1024 − pedestal_height) / 11_000`. ≈ 0.0873 DN/e⁻ at pedestal 64 (FW ≤ 1.5.2); ≈ 0.0815 at pedestal 128 (current). | `omotion/pipeline/pedestal.py` (`adc_gain_for_pedestal`) |
| `CAMERA_GAIN_MAP` | `[16, 4, 2, 1, 1, 2, 4, 16]` indexed by `cam_id % 8` | `omotion/config.py` |

`ADC_GAIN` is **per-side**, derived from each sensor's pedestal at stage construction. `ShotNoiseCorrectionStage` takes a `SensorPedestals` and computes `[adc_gain_for_pedestal(left), adc_gain_for_pedestal(right)]` once, indexing by `side_idx ∈ {0, 1}` per frame — for both the realtime arrays and the in-flight intervals. Mixed-firmware sensor modules (left and right with different pedestals) get the right gain on each side.

Outer cameras (positions 0 and 7) use higher analog gain to compensate for reduced illumination at the array periphery; central cameras (3 and 4) run at unity gain.

#### 5.8.6 DarkFrameQuadraticStencil — the dark frame's own corrected value

The leading dark frame `D_prev` of the interval is included in the emitted interval. Its corrected value is not computed by baseline subtraction (its histogram *is* the baseline). Instead, **`DarkFrameHoldStage`** (which runs after `BfiBviStage`, so the interval is already enriched) fills in each metric (`mean`, `std`, `contrast`, `bfi`, `bvi`) with a 4-point quadratic stencil and prepends the resulting row:

```
v(D_prev) = (−1/6)·v(D_prev − 2)
          + ( 2/3)·v(D_prev − 1)
          + ( 2/3)·v(D_prev + 1)
          + (−1/6)·v(D_prev + 2)
```

- `v(D_prev − 1)` and `v(D_prev − 2)` come from `self._prev_interval_tail[(side, cam_id)]` — the last two `EnrichedCorrectedFrame`s of the previous interval.
- `v(D_prev + 1)` and `v(D_prev + 2)` come from the first two frames of the current enriched interval.

**Fallback chain** (in order, when neighbours are unavailable):

| Available | Formula |
|---|---|
| All four (steady state) | Full 4-point quadratic above |
| Left missing, ≥ 2 right (first interval) | `(v(+1) + v(+2)) / 2` |
| Only `v(−1)` and `v(+1)` | `(v(−1) + v(+1)) / 2` |
| Only `v(+1)` | `v(+1)` (repeat right neighbour) |
| Nothing at all | Stencil raises; `D_prev` not included |

After producing the stencil value, the stage updates `_prev_interval_tail` with the last two frames of *this* interval (excluding the prepended dark row), ready for the next pass.

#### 5.8.7 Interval emission

By dispatch time the `IntervalClosed` carries an `EnrichedCorrectedInterval` with frames in chronological order: `[D_prev_stencilled, L_1, L_2, …, L_k]`. The closing dark `D_next` is **not** in this interval — it becomes `D_prev` of the next interval and gets its stencil value then. (The scan's terminal dark therefore never receives a corrected row — the one by-design gap besides warmup.)

#### 5.8.8 Terminal-dark flush — `on_scan_stop(batch)`

The firmware guarantees the **last frame of every scan is a dark frame**, regardless of when the scan was stopped. For scans shorter than one full dark interval, that terminal dark won't fall on a scheduled dark position, so the pipeline receives it as the last buffered light frame in `pi._light`.

`on_scan_stop()` (called by `ScanRunner` after the source's iterator drains) walks every `(side, cam_id)` with buffered lights and:

1. Pops the **last entry in `pi._light`** — the hardware-guaranteed terminal dark.
2. Synthesises a `DarkObservation` using the **last scheduled dark's** `u1` and `std` (no independent moment measurement available for the terminal frame), stamped at the terminal frame's actual timestamp.
3. Removes the terminal frame from `_light` so it is not double-counted as a light.
4. Closes the synthetic interval `[D_prev, terminal_dark]` and calls `_emit_interval()` — normal stencil and enrichment apply.

This guarantees the corrected CSV / DB always has output for any scan that reached at least frame 10 (first scheduled dark) and at least one light frame.

If a camera has no dark history at all (scan stopped before frame 10), the flush is silently skipped — there is no baseline to subtract.

### 5.9 ShotNoiseCorrectionStage

**File:** `omotion/pipeline/stages/shot_noise.py`. **Writes:** `std_sn_rt`, `contrast_sn_rt`.

Vectorised Poisson-variance subtraction on the realtime path. Operates on `mean_dc_rt` and `std_dc_rt` from DarkCorrectionStage:

```
var          = std_dc_rt²
shot_var     = ADC_GAIN · max(0, mean_dc_rt) · gain_map           # broadcast (1, 1, 8)
corr_var     = var − shot_var
std_sn_rt    = where(corr_var < 0, NaN, √max(0, corr_var))        # below Poisson floor → unresolvable
contrast_sn_rt = where(mean_dc_rt > 0, std_sn_rt / mean_dc_rt, NaN)
```

`mean_dc_rt > 0` is False for NaN as well as for a non-positive mean, so a frame that never arrived and a camera with no signal above its dark baseline both fall through to NaN — contrast is undefined, not zero (§5.8.5).

`ADC_GAIN` and `CAMERA_GAIN_MAP` are the same constants used in the batched enrichment (§5.8.5). After dark subtraction the remaining variance still contains photon shot noise; subtracting the expected shot-noise contribution isolates the speckle variance, yielding a contrast `K̃` that is independent of mean photon flux. Without this correction, higher-intensity frames would appear to have artificially lower contrast.

### 5.10 BfiBviStage

**File:** `omotion/pipeline/stages/bfi_bvi.py`. **Writes:** `bfi_live`, `bvi_live`.

Affine calibration map from `(contrast_sn_rt, mean_dc_rt)` to `(BFI, BVI)`:

```
K          = contrast_sn_rt                       # (N, 2, 8)
m          = mean_dc_rt                           # (N, 2, 8)
c_span     = c_max − c_min                        # (1, 2, 8)
i_span     = i_max − i_min                        # (1, 2, 8)

bfi_live   = (1 − (K − c_min) / c_span) · 10      # where c_span > 0
bvi_live   = (1 − (m − i_min) / i_span) · 10      # where i_span > 0
```

Fallback (degenerate calibration where the span is zero): identity scaling `bfi = K · 10`, `bvi = m · 10`.

The calibration object passed to `default_pipeline()` must expose `c_min`, `c_max`, `i_min`, `i_max` as `(2, 8)` ndarrays. `omotion.Calibration.Calibration` provides this; in practice it is loaded from the console EEPROM at scan start, or computed by `CalibrationWorkflow` (§11.1).

### 5.11 Reduced-mode side averages (`SideAverageStage`)

**File:** `omotion/pipeline/stages/side_avg.py`. Active only when `metadata.reduced_mode` is True; a pass-through otherwise.

The reduced-mode per-side average is a **purely spatial** mean across the enabled cameras at one capture instant (the shared `spatial_side_average` helper) — never a temporal/rolling average. The live USB path delivers one camera per frame row, so the stage gathers a capture's cameras (sharing a `frame_id`) and emits **one value per capture per side**. One stage implements both paths:

- **Realtime path** — averages the realtime `bfi_live`/`bvi_live` → `LiveEmit(channel="live_side", SideAverageSample(t, frame_id, side, bfi, bvi))`. Drives the live reduced-mode display (immediate, best-effort). After `DarkFrameHoldStage`, so dark intervals hold steady.
- **Corrected path** — gathers the per-`(side,cam)` `EnrichedCorrectedInterval` events (`IntervalClosed`), averages the dark-corrected BFI/BVI/mean/contrast per capture, and emits one synthetic `IntervalClosed` per side whose `EnrichedCorrectedFrame`s carry **`cam_id=-1`** — the side-average convention. These ride the ordinary `"final"` channel: `ScanDBSink` persists them as the reduced-mode record (skipping per-camera frames in reduced mode), and `CsvSink` reads them for the reduced corrected CSV. A `low_light` (unlit, §5.8.4) camera drops out of the BVI average, since its BVI is NaN, but counts toward contrast, BFI and mean wherever those are defined, so it can pull the side BFI far below zero. The side row's `quality` lists every flag of its cameras, so an unlit camera stays visible in the record.

Both paths finalize a capture/window when the next begins and flush the last at `on_scan_stop`. The live and corrected averages differ by design — realtime display vs corrected record. Enabled cameras come from `metadata.left_camera_mask` / `right_camera_mask`.

### 5.12 ContactQualityStage (optional)

Added by `default_pipeline(contact_quality=CQSettings(...))`, which `ScanWorkflow` passes from `ScanRequest.contact_quality`; omitted otherwise. It runs the live contact-quality evaluator, `ContactQualityMonitor` (§11.3), over every batch's realtime values, then:

- publishes each raise or clear edge as `LiveEmit("contact_quality", ContactQualityTransition(side, cam_id, reason, value, active, abs_frame_id))`. `ContactQualityTransitionSink(on_transition)` turns those into the caller's callback, which is the live warning the operator sees;
- adds the verdict latched for each camera at each frame (`poor_contact`, `ambient_light`) to the `quality` flags of the per-camera corrected frames that close in this batch (bloodflow-app#589).

It sits after `SideAverageStage` and right before `Tee("live")`:

- The realtime values it reads are final there. Before #589 the monitor was a sink reading the same batch off `"live"`.
- An interval that closes in this batch holds frames that arrived in this batch or an earlier one. The stage judges the batch before it stamps, so every frame gets a final verdict. A sink could not do that without holding rows back, because the runner dispatches a batch's `"final"` intervals before its `"live"` payload.
- The reduced-mode side-average frames (`cam_id = -1`) already exist and are skipped, so the verdict never folds into a side row.

`on_scan_stop` stamps the intervals of the terminal dark flush.

### 5.13 Tee("live")

Emits the FrameBatch on the `"live"` channel after filtering out warmup and stale frames. This is the per-frame live stream consumed by the bloodflow-app's `_LivePlotSink` (realtime BFI/BVI/mean/contrast traces — later overwritten in place by the `"final"`-channel refinement, see §8.3), `ContactQualityWorkflow` (DN-scale ambient-light + poor-contact thresholding — see §11.2), and `CalibrationWorkflow` (dark-frame collection).

---

## 6. Channels

Sinks subscribe to channels by declaring a `channels: set[str]` attribute. The runner inspects every event in `batch.events` and dispatches to all sinks whose set contains the event's channel.

| Channel | Payload | Cadence | Source | Typical consumers |
|---|---|---|---|---|
| `"raw"` | `FrameBatch` (full, including warmup and quarantined rows) | Per batch (~10–100 frames) | `Tee("raw")` | `CsvSink` (raw per-cam CSV — **the only raw record**; the scan DB does not store raw histograms) |
| `"live"` | `FrameBatch` (excluding warmup/stale) | Per batch | `Tee("live")` | bloodflow-app `_LivePlotSink` (realtime per-frame plot — later overwritten by `"final"` corrections, see §8.3), `ContactQualityWorkflow._ContactQualitySink` (DN thresholding), `CalibrationWorkflow._CalibrationCollectorSink` (dark frames) |
| `"live_side"` | `SideAverageSample` | Per capture per side (reduced mode only) | `SideAverageStage` (realtime path) | bloodflow-app `_LivePlotSink` (reduced-mode live trace) |
| `"contact_quality"` | `ContactQualityTransition` | Per raise/clear edge | `ContactQualityStage` (§5.12) | `ContactQualityTransitionSink` → bloodflow-app live contact-quality warning |
| `"final"` | `EnrichedCorrectedInterval` | Per closed dark interval (~1 per `dark_interval/40` seconds; default ~15 s) | `IntervalClosed` from `DarkCorrectionStage` (per-camera; enriched + stencilled by downstream stages) and `SideAverageStage` (reduced-mode `cam_id=-1` side averages) | `CsvSink` (corrected CSV), `ScanDBSink` (`session_data` — the DB's only science record), bloodflow-app `_FinalBatchSink` (overwrites the realtime points plotted from `"live"` with interval-corrected BFI/BVI/mean/contrast), `CalibrationWorkflow` (corrected light samples) |
| `"diagnostics"` | Integrity and lifecycle `BatchEvent`s, including packet corrections, anomalies, and quarantines | As they occur | Stages append to `batch.events`; the runner also routes out-of-band events here | `DiagnosticsLogSink` (always injected — WARNING logs + scan-end summary), `ScanDBSink` (integrity summary → `session_meta`), bloodflow-app `_TriggerStateSink` |

(There is no `"telemetry"` channel today — console telemetry is written by a
poller listener outside the pipeline; see §9.)

The runner is fail-soft: if a sink raises during `consume()`, the exception is logged and the next sink is invoked — one broken sink does not break the run.

---

## 7. Sources

`omotion/pipeline/sources.py` defines:

```python
@runtime_checkable
class Source(Protocol):
    metadata: ScanMetadata
    def __iter__(self) -> Iterator[FrameBatch]: ...
    def close(self) -> None: ...
```

The runner consumes `for batch in source`, so any object that yields `FrameBatch`es is a valid source. The package ships two concrete sources.

### 7.1 LiveUsbSource

**Used by:** every live scan, via `ScanWorkflow.start_scan()`.

Per-side packet queues feed per-side reader threads that run `omotion.MotionProcessing.parse_histogram_stream`. Its packet callback assigns one per-side packet ordinal to all samples in the parsed packet. Complete packets accumulate into `FrameBatch`es (default `batch_size_frames=10`, with a `flush_interval_s=0.25` time-based flush) and are pushed to a shared batch queue that the runner iterates; a batch boundary never splits a packet.

The runner runs every stage and sink inline, so while it is busy (a dark-interval close with its DB writes, a GC pause, a slow disk) nothing drains the queues behind it. Each per-side packet queue therefore holds `PACKET_BUFFER_SECONDS` (10 s) of raw USB reads, sized for uncompressed packets, so a stall backs up there instead of stopping the USB reads; the sensor itself buffers only ~5 frames. Each side logs the queue's high-water mark when streaming stops and warns once it passed half full (#116).

`close()` follows a strict shutdown sequence to avoid losing the firmware's terminal dark frame:

1. `stop_streaming()` + `drain_final()` on each side's `StreamInterface`. Drained chunks are pushed into the per-side packet queue while the parser thread is still running, so the parser consumes them on its next iteration.
2. Set `self._stop` so `parse_histogram_stream`'s drain-then-exit loop wakes and exits.
3. Join the per-side reader threads (they push any final FrameBatch to the shared queue before returning).
4. Push a `None` sentinel onto the batch queue so the runner's iteration exits cleanly after delivering the last real batch.

### 7.2 CsvReplaySource

**Used by:** offline analysis and regression testing. (To *look at* a scan rather than re-run the pipeline over it, use `scripts/visualize_scan.py`, which reads the finished CSVs directly.)

Replays a raw-histogram CSV produced by `CsvSink` (one CSV per side, optionally one or both). Schema: `cam_id, frame_id, timestamp_s, type, 0..1023, temperature, sum, tcm, tcl, pdc`. Yields `FrameBatch`es of `batch_size_frames` (default 100) per side, in order. Because the legacy schema has no packet-id column, replay reconstructs packet boundaries in row order: a timestamp change or repeated camera starts the next packet. The repeated-camera rule preserves boundaries during a timestamp freeze.

The metadata to attach is the caller's responsibility — replay sources don't know the original scan's `scan_id` / `subject_id` / camera masks.

### 7.3 ScanMetadata

`ScanMetadata` (in `omotion/pipeline/sinks.py`) is the immutable per-scan handle every sink receives at `on_scan_start`:

```python
@dataclass(frozen=True)
class ScanMetadata:
    scan_id:           str
    subject_id:        str
    operator:          str
    started_at_iso:    str
    duration_sec:      int
    left_camera_mask:  int
    right_camera_mask: int
    reduced_mode:      bool
```

---

## 8. Sinks

`omotion/pipeline/sinks.py` defines:

```python
@runtime_checkable
class Sink(Protocol):
    channels: set[str]
    def on_scan_start(self, meta: ScanMetadata) -> None: ...
    def consume(self, channel: str, payload: Any) -> None: ...
    def on_complete(self) -> None: ...
```

The runner calls `on_scan_start(metadata)` on every sink before the first batch, `consume(channel, payload)` for every dispatched event, and `on_complete()` once iteration finishes (in a `finally` block, so it runs even on cancellation). Any sink that raises is logged and skipped — the run continues.

### 8.1 CsvSink

**Channels:** `{"raw", "final"}`.

Writes the two legacy CSV families. File creation is lazy on first `consume()`.

- **Raw CSV** — one file per side, named `{scan_id}_{subject_id}_{side}_mask{XX}_raw.csv`. Schema: `cam_id, frame_id, timestamp_s, type, 0..1023, temperature, sum, tcm, tcl, pdc`. Each frame's `type` column is the `frame_type` written by FrameClassificationStage (`"warmup" | "dark" | "light" | "stale"`). Quarantined stale rows are retained here as wire evidence, while science/live consumers exclude them. Telemetry columns (`tcm`, `tcl`, `pdc`) carry TelemetryIngestStage's per-frame stamps (§5.2), written as floats (`4010.0`). Before the first telemetry sample `pdc` is blank and `tcm`/`tcl` are `0.0`; all three are blank when no aggregator was wired (replays of pre-telemetry scans stay column-compatible). `frame_id` is the wire 8-bit counter and `timestamp_s` the pre-repair wire timestamp (§5.4).
- **Corrected CSV** — one file per scan, named `{scan_id}_{subject_id}.csv` (`{scan_id}.csv` when `subject_id` is empty; there is no `_corrected` suffix — the `_raw` suffix already tells the two apart). `frame_id` is the absolute (unwrapped) frame id; metric values and `timestamp_s` are rounded to 9 decimals. A metric the pipeline could not compute (NaN) is written as `nan`; slots for masked-off cameras, and `temp` where no firmware stamp was available, stay blank.
  - **Normal mode** (82 columns): `frame_id, timestamp_s, {bfi,bvi,mean,contrast,temp}_{l,r}{1..8}`. Per-frame rows are accumulated in `_corrected_acc` until every expected `(side, cam)` slot has contributed a `mean`; only then is the row written.
  - **Reduced mode** (6 columns): `frame_id, timestamp_s, bfi_left, bfi_right, bvi_left, bvi_right`. Each `EnrichedCorrectedFrame` writes into the row's `bfi_{side}`/`bvi_{side}` slot based on `frame.side`; a row is flushed once both expected sides have contributed (or only one, if the other's camera mask is zero).

On `on_complete`, any partial accumulator rows are flushed verbatim (with blanks for the missing slots) so no completed frames are lost.

The bloodflow-app's History → Export CSV is not written by `CsvSink`: `materialize_corrected_csv` (`omotion/SessionPlayback.py`) rebuilds the same layout from `session_data`. Its output differs in that a NULL (NaN) value is a blank cell rather than `nan`, `timestamp_s` carries the DB's 6-decimal rounding, reduced-mode values are rounded to 6 decimals, and `include_quality=True` (normal mode only; the app always passes it) appends `quality_l1..quality_r8`. `include_imu=True` appends the per-frame IMU motion averages per side (`imu_n_samples_left` … `imu_gyro_dps_right`). In reduced mode a side value stored as NULL currently comes out as `0.0`, not blank. The app documents every CSV column for users in `docs/csv-formats.md` in the bloodflow-app repository.

### 8.2 ScanDBSink

**Channels:** `{"final", "diagnostics"}`.

SQLite endpoint — **the corrected (final-branch) record only**. On `on_scan_start`, opens a `ScanDatabase` and creates a session row labelled `{scan_id}_{subject_id}`, stamping `session_meta` with `scan_id`, `subject_id`, `operator`, `started_at_iso`, `duration_sec`, `data_semantics: "final"`, and `sdk_flags` (`reduced_mode`, camera masks). Sessions without `data_semantics` were written by older SDKs and hold realtime (live-branch) values in `session_data`.

- **Normal mode** — one `session_data` row per per-camera `EnrichedCorrectedFrame` (`cam_id` 0..7, `side` 0/1, `frame_id` = absolute frame id) carrying `bfi`, `bvi`, `mean`, `contrast`, `quality`. The stencilled leading dark frame of each interval is included, so the record is gapless at 40 Hz (except warmup frames 1..`discard_count` and the scan's terminal dark frame).
- **Reduced mode** — only the `cam_id=-1` side-average frames emitted by `SideAverageStage` are persisted; per-camera frames are skipped.

The DB stores **no raw histograms and no realtime values**: raw lives only in the raw CSVs (`Tee("raw")` → `CsvSink`), and live values exist only on the `"live"`/`"live_side"` channels for the GUI. Consequence: corrected rows trail the scan by up to one dark interval (~15 s) and an unclean shutdown loses that tail — an accepted trade-off.

See [`ScanDatabase.md`](ScanDatabase.md) for the full schema. The CSV-vs-DB
output model (DB-if-present-else-CSV; CSV forced on when no DB) is described in
[`API.md`](API.md) §"Where the data goes".

### 8.3 Live-plot UI sinks (bloodflow-app)

**Channels:** `{"live", "final"}`, split across two sinks in the bloodflow-app's `motion_connector.py`:

- `_LivePlotSink` (`channels = {"live"}`) — forwards per-frame BFI/BVI/mean/contrast to the plot widget via PyQt6 signals.
- `_FinalBatchSink` (`channels = {"final"}`) — forwards per-`EnrichedCorrectedInterval` refined values to the same widget.

The plot widget uses a **two-pass refinement pattern** for BFI, BVI, mean, and contrast: the `"live"` channel emits realtime values per frame (using `bfi_live` / `bvi_live` / `mean_dc_rt` / `contrast_sn_rt`, which use the realtime predictor's dark baseline), and the `"final"` channel emits the more-accurate values per closed dark interval (from `EnrichedCorrectedFrame.bfi` / `.bvi` / `.mean` / `.contrast`, which use the linearly-interpolated baseline between bounding darks). The QML side matches by `frame_id` and overwrites the previously-plotted realtime point in place, so each plotted sample silently "settles" to the more accurate value as the trailing interval closes (~every 15 s at the default `dark_interval`).

The SDK itself ships no UI sink — only the bloodflow-app wires PyQt6 signals to QML.

### 8.4 DiagnosticsLogSink

**Channels:** `{"diagnostics"}`. **Always injected** by `ScanWorkflow` (independent of storage flags).

Logs low-volume integrity events at WARNING and emits a per-type count summary
at scan end. High-volume per-row packet events are coalesced so sustained
corruption cannot flood the log; the classifier separately logs the first
quarantine example for each reason. Routine events (`TriggerStateEvent`,
successful `TerminalDarkResult`) are ignored. `ScanDBSink` independently
writes counts and first/last locations into
`session_meta["diagnostics"]`; packet-integrity types also retain first/last
event details and quarantine reason counts for post-scan diagnosis.

### 8.5 Writing your own sink

A minimal example: a sink that prints every interval's mean BFI to stdout.

```python
class StdoutBfiSink:
    channels = {"final"}

    def on_scan_start(self, meta):
        print(f"scan {meta.scan_id} started")

    def consume(self, channel, payload):
        if channel != "final":
            return
        means = [f.bfi for f in payload.frames]
        print(f"interval {payload.left_abs}-{payload.right_abs}: "
              f"mean BFI = {sum(means)/len(means):.3f}")

    def on_complete(self):
        print("scan complete")
```

Drop the instance into the `sinks=[...]` list passed to `ScanRunner` and it works. No pipeline change required.

Sink-authoring rules:

- `consume()` must not raise. Wrap your own work in `try/except`; the runner only catches as a last resort.
- `consume()` runs on the runner thread (or the telemetry thread, for `"telemetry"` events). UI work must be marshalled to the UI thread (e.g. emit a Qt signal).
- `on_complete()` must be idempotent — for `LiveUsbSource` close paths it can be called from cleanup paths after partial scans.

---

## 9. Telemetry

Two independent telemetry paths exist, both fed by the long-lived
`ConsoleTelemetryPoller` daemon thread (~10 Hz; see
[`ConsoleTelemetry.md`](ConsoleTelemetry.md)) via per-scan listeners that
`ScanWorkflow` registers at scan start and removes in the worker's
`finally`:

- **Per-frame stamping (in the pipeline)** — `omotion/pipeline/telemetry.py`.
  A `TelemetryFeeder` listener converts each snapshot to a
  `TelemetrySample(timestamp_s, pdc_ma, tcm, tcl)` and pushes it into a
  per-scan `TelemetryAggregator` (thread-safe ring buffer, default 256
  entries ≈ 25 s). `TelemetryIngestStage` (§5.2) queries
  `snapshot_at(t)` per frame and stamps `batch.pdc/tcm/tcl`, which flow
  into the raw CSV's `tcm,tcl,pdc` columns. `CsvReplaySource` reads those
  columns back, so replays carry the recorded telemetry without needing a
  live aggregator.
- **Telemetry CSV (outside the pipeline)** — the `_TelemetryCsvWriter`
  listener writes one row per snapshot to
  `{scan_id}_{subject_id}_telemetry.csv` (full snapshot: TEC, PDU,
  safety, counters — 50 columns, listed in `_TELEMETRY_HEADERS` in
  `omotion/ScanWorkflow.py`). Not a pipeline sink; no channel.

The aggregator and the CSV writer are independent listeners; closing one
does not affect the other.

---

## 10. Threading model

| Thread | Owner | Lifecycle | Purpose |
|---|---|---|---|
| `LiveUsbSource-{left,right}` | `LiveUsbSource` | per scan, daemon | Per-side packet parsing → FrameBatch → shared batch queue |
| `ConsoleTelemetryPoller` | `MotionConsole.telemetry` | long-lived, daemon | ~10 Hz console telemetry snapshots; per-scan listeners feed the `TelemetryAggregator` (per-frame stamping, §5.2) and the telemetry CSV writer (§9) |
| Runner thread (`ScanWorkflow._worker`) | `ScanWorkflow` | per scan, non-daemon | Iterate the source, call `pipeline.process(batch)`, dispatch events to sinks |

The pipeline stages and all pipeline sinks run **on the runner thread** — there is no cross-thread interaction inside the pipeline itself.

If any stage raises mid-scan, the runner **drops that batch and preserves all stage state** (emitting a `PipelineError` on the `"diagnostics"` channel), then continues with the next batch. Stage state is deliberately NOT reset: clearing the frame unwrappers would re-trip the stale-first guard (§5.1) and permanently misalign the positional dark schedule. The gap left by a dropped batch is the same shape as USB packet loss, which every stage already tolerates. `Pipeline.reset()` is for scan start / replay reuse only.

---

## 11. Example consumers

Three SDK-internal consumers illustrate the pattern.

### 11.1 CalibrationWorkflow — light + dark collection

`omotion/CalibrationWorkflow.py` defines `_CalibrationCollectorSink` with `channels = {"final", "live"}`:

- On `"final"` (each `EnrichedCorrectedInterval` from DarkCorrectionStage), the sink slices each `EnrichedCorrectedFrame` into a legacy `Sample`-shaped object (`mean`, `std_dev`, `contrast`, `bfi`, `bvi`, `is_corrected=True`). These feed `_compute_calibration_from_samples` to produce the per-camera `(2, 8)` calibration arrays.
- On `"live"` (each FrameBatch), the sink picks out rows where `frame_type == "dark"` and emits a `Sample` whose `mean` is `subtracted_mean` (i.e. `max(0, mean_raw − pedestal)`) — the legacy "u1 − PEDESTAL_HEIGHT" semantics used by the ambient-light gate.

After the scan, the workflow drains the sink's `corrected_samples` and `dark_samples` and applies the existing frame-id windowing on the lights (skip-leading + `frame_window_count` cap), then either uploads the resulting calibration to the console EEPROM or returns it for inspection.

### 11.2 ContactQualityWorkflow — DN-scale thresholding

`omotion/ContactQualityWorkflow.py` defines `_ContactQualitySink` with `channels = {"live"}`. For each FrameBatch, it reads **two different DN-scale signals depending on frame type**:

- For `frame_type == "dark"` rows, tracks the per-camera maximum `subtracted_mean` (= `max(0, mean_raw − pedestal)`). Baseline is the zero-light pedestal; this measures ambient light leaking onto the sensor — the right quantity for the **AMBIENT_LIGHT** gate.
- For all other non-warmup/non-stale rows (light frames), maintains a per-camera rolling deque (default 10 samples) of `mean_dc_rt` (= `mean_raw − predicted_dark_baseline`). Baseline is the just-measured dark, not the pedestal; this measures actual laser-driven signal strength — the right quantity for the **POOR_CONTACT** gate. Early light frames before the first dark observation have `mean_dc_rt = NaN` (predictor returned `None`) and are skipped; the window fills up once the first dark lands. A light frame that arrived unlit (`low_light_rt = True`, see §11.3) also has `mean_dc_rt = NaN`; it stays out of the window but is counted per camera.

After the scan, `result()` evaluates per camera: `no_signal` if no light samples were collected and the camera did not deliver unlit frames either, `ambient_light` if the dark-frame max exceeds the per-cam dark threshold, `poor_contact` if the rolling light average falls below the per-cam light threshold or if every light frame arrived unlit, else `ok`. "Every light frame arrived unlit" means an empty window plus at least `rolling_window` unlit frames: the firmware's terminal laser-off frame arrives unlit on every camera, so a single unlit frame is not evidence. This keeps the preflight in line with the live monitor, which reports an unlit frame as `poor_contact` (§11.3). Before sdk#343 such a camera came back `no_signal`, which the bloodflow-app words as a camera that sends no data. The verdict is rolled up into `ContactQualityResult.passed`. This verdict logic is not open-coded here — `result()` delegates to `evaluate_reason` in `omotion/contact_quality.py` (§11.3), the same module `ContactQualityMonitor` shares its two threshold predicates with.

### 11.3 ContactQualityMonitor — live per-camera edge detection

`omotion/contact_quality.py` defines `ContactQualityMonitor`, the live evaluator. It is not a sink: a full scan runs it inside the pipeline as `ContactQualityStage` (§5.12) when `ScanRequest.contact_quality` is set, and `ScanWorkflow` refuses a request that attaches a monitor as a sink, where it would never be fed. It shares `is_ambient_light` and `is_poor_contact` — the same two predicates `_ContactQualitySink` now applies through `evaluate_reason` (§11.2) — so the *ambient-light* and *poor-contact* verdicts cannot drift apart between the preflight check and the live monitor. That is a guarantee about threshold semantics, not about always agreeing at a given instant: accumulation (below) and debouncing mean a camera can legitimately read differently between the two consumers at any one moment.

**The light path is a three-way read, not a two-way one.** A finite `mean_dc_rt` is thresholded normally — rolling-window average against `is_poor_contact`, same as the one-shot check. A non-finite `mean_dc_rt` means one of two structurally different things, and `DarkCorrectionStage` tells them apart via `batch.low_light_rt`:

- **No dark observed yet for this camera** (`low_light_rt = False`) — the realtime predictor has no history to predict from (or the row is warmup/stale and never reaches this code at all), so there is no baseline to subtract and no measurement exists. This is frame/history loss, not a contact-quality condition; the row is skipped and left to the consumer's camera-dropout watchdog.
- **The frame arrived and was unlit** (`low_light_rt = True`) — `DarkCorrectionStage` classifies a light-typed frame as `dark_like` when `u1 <= pedestal + max_above_pedestal` (the same guard `DarkIntegrityGuard` applies to actual dark frames, §5.8.1), and when that holds it never calls the realtime predictor at all — `mean_dc_rt` stays at its NaN fill by construction, not by a per-frame decision. A covered sensor, a lifted sensor, or a decoupled fiber all present this way. The monitor reports it as `poor_contact` unconditionally.

Treating the two alike inverts the detection window this feature exists for: a signal that's merely weak (still finite, still run through the threshold) would warn, while a signal that's completely gone (`low_light_rt = True`, the strictly worse case) would fall through the same silent-skip branch as a frame that hasn't arrived yet. That gap was a real defect caught in review against bloodflow-app #364 — the disconnected-fiber report this distinction exists to catch. The two cases can't be confused with each other because `dark_like` (stored as `low_light_rt`) is computed from the frame's own raw `u1` *before* the predictor is ever consulted, and it's that same flag which gates whether the predictor runs (`if not dark_like: pred = self._realtime.predict(...)`). A frame with no dark history yet still carries a real, measured `u1` — unless that reading happens to be dark-like on its own terms, `low_light_rt` for it reads `False`.

**The unlit case is judged structurally, not by threshold.** `low_light_rt` is `DarkCorrectionStage`'s own determination, so the monitor reports it directly (`bad=True` unconditionally) instead of routing the value through `is_poor_contact`. Doing the latter would let a misconfigured `light_threshold_per_camera` — too short an array fails open to `0.0` for any camera past its length, via `CQThresholds.light_for` — silently swallow the strongest evidence the pipeline produces. The value reported is `subtracted_mean`, not `mean_dc_rt` (NaN here by definition): `subtracted_mean` is pedestal-referenced while the light threshold was calibrated against dark-baseline-referenced `mean_dc_rt`, so the two are never compared against the same bound, and the reading is excluded from the rolling window for the same reason.

**Accumulation is current-state for the dark signal only — light accumulation is identical between the two.** Both consumers average light readings over an identical `deque(maxlen=rolling_window)` and threshold the mean the same way (§11.2's light bullet above). Only the **dark** path differs: `_ContactQualitySink` keeps the *maximum* dark reading seen across its whole (short) window, while `ContactQualityMonitor` keeps only the *latest* dark reading — a running max over a scan that can run for hours would latch an ambient-light warning permanently after one transient spike.

**Each condition latches independently, and each edge of a latch debounces independently.** A camera can be ambient-lit and poorly coupled at the same time, and the consuming UI renders those as separate rows, so `_latches` keys on `(side, cam_id, reason)` — `ambient_light` and `poor_contact` each get their own `CameraLatch` per camera. Within a latch the two edges are debounced separately: RAISE (ok→poor) flips after `activate_debounce` consecutive bad observations, CLEAR (poor→ok) only after `clear_debounce` consecutive good ones; any disagreeing observation resets the running streak. The **light** path drives this asymmetrically on purpose — a late warning is a safety miss, so RAISE fast; a premature dismiss strands the operator on a still-bad camera, so CLEAR conservatively. The **dark** path stays symmetric (`dark_debounce` for both edges), because scheduled darks are ~15 s apart and treating each as an immediate latch matches the legacy gate. The two paths count on different clocks:

| Edge | Parameter | Default | Counts | ≈ Real time at default |
|---|---|---|---|---|
| light RAISE | `light_activate_debounce` | 10 | consecutive **light**-frame observations, ~40 Hz | ≈ 0.25 s |
| light CLEAR | `light_clear_debounce` | 80 | consecutive **light**-frame observations, ~40 Hz | ≈ 2 s |
| dark RAISE/CLEAR | `dark_debounce` | 1 | consecutive **dark**-frame observations, one every `dark_interval` frames | ≈ 15 s (immediate latch — legacy-equivalent) |

`REASON_NO_SIGNAL` is never reported live — it is preflight-only. Total loss of frames belongs to the consumer's camera-dropout watchdog; reporting it as a contact-quality fault would send the operator to fix the wrong thing. In the preflight it means the camera delivered no light frames; an unlit camera is `poor_contact` in both consumers.

Each edge is queued as a `ContactQualityTransition` (`take_transitions()`), which the stage publishes on `"contact_quality"`; a `ContactQualityTransitionSink` delivers it as `on_transition(side, cam_id, reason, value, active)`. The monitor can also take `on_transition` directly; that callback fires on edges only — once per genuine activate/clear, not once per frame — and runs on the pipeline runner thread, so a GUI consumer must marshal to its own thread. The monitor catches and logs callback exceptions itself: an uncaught one would unwind the rest of that `consume()` call — abandoning every remaining row in the batch after the one that raised, silently skipping the other cameras — and log a fresh traceback per batch, at ~40 Hz, for as long as the callback keeps raising. This is not patching a runner gap — `_safe_consume` (`omotion/pipeline/runner.py`) already logs and continues past a raising sink without disabling it — the monitor's own `try/except` just contains the damage to a single row.

**Verdict history (bloodflow-app#589).** The monitor also records every edge against the `abs_frame_id` of the frame that caused it, so `verdict_at(side, cam_id, frame_id)` returns what the operator was being shown for that camera at that frame: `ok`, `poor_contact`, `ambient_light`, or both as a `quality` flag list. `ContactQualityStage` uses it to stamp the per-camera corrected frames (§5.12). `ScanDBSink` stores those flags in `session_data.quality`, and the export carries them in `quality_l1` … `quality_r8`.

The first two consumers are pure sinks — they add no pipeline stages, do not modify FrameBatch fields, and can be turned off by simply not constructing them. The live monitor runs as a stage because it writes into the corrected frames; leaving `ScanRequest.contact_quality` unset turns it off.

---

## 12. Key defaults

| Parameter | Default | Defined in | Meaning |
|---|---|---|---|
| `discard_count` | 9 | `FrameClassificationStage` | Warmup frames dropped at start |
| `dark_interval` | 600 | `FrameClassificationStage` | Frames between scheduled darks (15 s at 40 Hz) |
| `noise_floor_threshold` | 10 | `NoiseFloorStage` | Bins below this count are zeroed before moment computation |
| `pedestal` | 64.0 (FW ≤ 1.5.2) / 128.0 | `SensorPedestals.from_sensors` | Per-side ADC zero-light bias |
| `realtime_history_size` | 4 | `DarkHistory` (inside DarkCorrectionStage) | Max dark observations kept in the realtime predictor's ring buffer |
| `integrity_max_above_pedestal` | 5.0 | `DarkIntegrityGuard` | A dark frame whose u1 exceeds pedestal + 5 raises `DarkIntegrityWarning` |
| `ADC_GAIN` | `(1024 − pedestal_height) / 11_000` (≈ 0.0873 at pedestal 64, ≈ 0.0815 at pedestal 128) | `omotion/pipeline/pedestal.py` (`adc_gain_for_pedestal`) | Sensor ADC gain used for shot-noise correction; derived per-scan from the pedestal |
| `CAMERA_GAIN_MAP` | `[16, 4, 2, 1, 1, 2, 4, 16]` | `omotion/config.py` | Per-camera analog gain by `cam_id % 8` |
| `HISTO_BINS` / `HISTO_BINS_SQ` | `[0..1023]` / element-wise square | `omotion/config.py` | Bin-index arrays for moment computations and CSV column names |
| `EXPECTED_HISTOGRAM_SUMS` | {2_457_606, 2_201_606} | `omotion/MotionProcessing.py` | Accepted total counts per valid frame — full (1920×1280) and debug-crop (1720×1280), each = W×H + 6 sentinel |
| `EXPECTED_HISTOGRAM_SUM` | 2_457_606 | `omotion/MotionProcessing.py` | Full-frame single value (backward-compat alias) |
| `FRAME_ID_MODULUS` | 256 | `FrameClassificationStage` | Firmware 8-bit counter rollover period |
| `_FRAME_ROLLOVER_THRESHOLD` | 128 | `FrameClassificationStage` | Max forward delta before rollover is detected |
| `batch_size_frames` | 10 (live) / 100 (replay) | `LiveUsbSource` / `CsvReplaySource` | N frames per FrameBatch |
| `flush_interval_s` | 0.25 | `LiveUsbSource` | Time-based flush so partial batches don't stall the live UI |
| `TelemetryAggregator` ring size | 256 (≈25 s at ~10 Hz) | `omotion/pipeline/telemetry.py` | Telemetry samples retained for per-frame stamping |

---

## 13. Output data types reference

`omotion/pipeline/stages/dark.py` defines the corrected-output types.

```python
@dataclass
class CorrectedFrame:
    abs_frame_id: int
    t:             float
    side:          str          # "left" | "right"
    cam_id:        int          # 0..7
    mean:          float        # dark-subtracted u1 (no shot-noise correction)
    std:           float        # dark-subtracted std (no shot-noise correction)
    raw_u1:        float
    raw_var:       float
    dark_var:      float

@dataclass
class CorrectedInterval:
    left_abs:  int              # D_prev absolute frame id
    right_abs: int              # D_next absolute frame id
    frames:    list[CorrectedFrame]

@dataclass
class EnrichedCorrectedFrame:
    abs_frame_id: int
    t:        float
    side:     str
    cam_id:   int
    mean:     float
    std:      float             # after shot-noise correction
    contrast: float
    bfi:      float
    bvi:      float

@dataclass
class EnrichedCorrectedInterval:
    left_abs:  int
    right_abs: int
    frames:    list[EnrichedCorrectedFrame]   # includes D_prev (stencilled), then lights
```

The `"final"` channel always carries `EnrichedCorrectedInterval` (the enrichment path runs whenever calibration is available, which is the case in every production build of `default_pipeline()`). `CorrectedInterval` would be emitted only by a pipeline configured without `adc_gain`/`camera_gain_map`/`calibration`, which the factory never produces in normal use.

