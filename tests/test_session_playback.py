"""materialize_corrected_csv — DB → corrected-format CSV export.

This is the backend of the bloodflow-app's History → Export CSV. Before
issue #221 it had no direct coverage, and the temp_* columns it emitted
were always empty (the DB stored no temperature).
"""

import csv

import pytest

from omotion.ScanDatabase import ScanDatabase
from omotion.SessionPlayback import materialize_corrected_csv
from omotion.pipeline.sinks import _NORMAL_HEADERS


def _make_db(tmp_path, rows):
    """A one-session DB holding ``rows`` (session_id filled in here)."""
    db_path = str(tmp_path / "scans.db")
    db = ScanDatabase(db_path=db_path)
    sid = db.create_session(
        session_label="s1", session_start=1.0, session_notes=None,
        session_meta={
            "data_semantics": "final",
            "sdk_flags": {"reduced_mode": False,
                          "left_camera_mask": 0x03, "right_camera_mask": 0},
        },
    )
    db.insert_session_data_rows([{**r, "session_id": sid} for r in rows])
    db.close()
    return db_path, sid


def _row(frame_id, cam_id, *, t=None, bfi=4.0, bvi=6.0, mean=100.0,
         contrast=0.02, temp=None, quality="ok"):
    return {
        "cam_id": cam_id, "side": 0, "frame_id": frame_id,
        "timestamp_s": (t if t is not None else frame_id * 0.025),
        "bfi": bfi, "bvi": bvi, "mean": mean, "contrast": contrast,
        "temp": temp, "quality": quality,
    }


def _read(path):
    with open(path, newline="", encoding="utf-8") as fh:
        return list(csv.DictReader(fh))


def test_export_populates_temp_columns(tmp_path):
    """Rows carry their stored camera temperature; rows without one (NULL —
    e.g. recorded pre-#221) leave the cell empty."""
    db_path, sid = _make_db(tmp_path, [
        _row(10, 0),                     # no stored stamp (NULL temp)
        _row(10, 1),
        _row(11, 0, temp=45.625),
        _row(11, 1, temp=44.5),
        _row(12, 0, temp=45.75),
        _row(12, 1, temp=44.625),
    ])
    out = str(tmp_path / "out.csv")
    materialize_corrected_csv(db_path, sid, out, include_quality=True)

    rows = _read(out)
    assert [r["frame_id"] for r in rows] == ["10", "11", "12"]
    assert rows[0]["temp_l1"] == "" and rows[0]["temp_l2"] == ""
    assert float(rows[1]["temp_l1"]) == pytest.approx(45.625)
    assert float(rows[1]["temp_l2"]) == pytest.approx(44.5)
    assert float(rows[2]["temp_l1"]) == pytest.approx(45.75)
    # Untouched columns still come through alongside.
    assert float(rows[1]["bfi_l1"]) == pytest.approx(4.0)
    assert rows[1]["quality_l1"] == "ok"


def test_export_header_matches_live_writer(tmp_path):
    """The export's column layout is CsvSink's own header list (plus the
    export-only quality columns) — the two writers cannot drift."""
    db_path, sid = _make_db(tmp_path, [_row(10, 0, temp=40.0)])
    out = str(tmp_path / "out.csv")
    materialize_corrected_csv(db_path, sid, out, include_quality=True)

    with open(out, newline="", encoding="utf-8") as fh:
        header = next(csv.reader(fh))
    expected = list(_NORMAL_HEADERS)
    expected += [f"quality_l{i}" for i in range(1, 9)]
    expected += [f"quality_r{i}" for i in range(1, 9)]
    assert header == expected


def _imu_row(frame_id, cam_id, side, n, accel, gyro, **kw):
    r = _row(frame_id, cam_id, **kw)
    r.update(side=side, imu_n_samples=n, imu_accel_dev_g=accel,
             imu_gyro_dps=gyro)
    return r


def test_export_appends_imu_columns(tmp_path):
    """include_imu appends the per-frame IMU averages per side; a frame
    with no IMU sample (n=0) or no IMU data at all leaves the cells
    empty, and the IMU columns come after everything else."""
    db_path, sid = _make_db(tmp_path, [
        _imu_row(10, 0, 0, 1, 0.012, 3.5),
        _imu_row(10, 1, 0, 1, 0.012, 3.5),
        _imu_row(10, 0, 1, 2, 0.020, 7.25),
        _imu_row(11, 0, 0, 0, None, None),
        _imu_row(11, 0, 1, 1, 0.031, 1.0),
        _row(12, 0),                          # recorded without imu_motion
    ])
    out = str(tmp_path / "out.csv")
    materialize_corrected_csv(db_path, sid, out, include_quality=True,
                              include_imu=True)

    with open(out, newline="", encoding="utf-8") as fh:
        header = next(csv.reader(fh))
    imu_cols = [f"{f}_{s}" for s in ("left", "right")
                for f in ("imu_n_samples", "imu_accel_dev_g", "imu_gyro_dps")]
    assert header[-len(imu_cols):] == imu_cols
    assert header[:-len(imu_cols)][-1] == "quality_r8"

    rows = _read(out)
    assert [r["frame_id"] for r in rows] == ["10", "11", "12"]
    assert rows[0]["imu_n_samples_left"] == "1"
    assert float(rows[0]["imu_accel_dev_g_left"]) == pytest.approx(0.012)
    assert float(rows[0]["imu_gyro_dps_left"]) == pytest.approx(3.5)
    assert rows[0]["imu_n_samples_right"] == "2"
    assert float(rows[0]["imu_gyro_dps_right"]) == pytest.approx(7.25)
    assert rows[1]["imu_n_samples_left"] == "0"
    assert rows[1]["imu_accel_dev_g_left"] == ""
    assert rows[1]["imu_gyro_dps_left"] == ""
    assert float(rows[1]["imu_accel_dev_g_right"]) == pytest.approx(0.031)
    assert all(rows[2][c] == "" for c in imu_cols)
    # The rest of the row is unaffected.
    assert float(rows[0]["bfi_l1"]) == pytest.approx(4.0)


def test_export_imu_columns_reduced_mode(tmp_path):
    """Reduced-mode exports carry the IMU columns too."""
    db_path = str(tmp_path / "scans.db")
    db = ScanDatabase(db_path=db_path)
    sid = db.create_session(
        session_label="s1", session_start=1.0, session_notes=None,
        session_meta={"data_semantics": "final",
                      "sdk_flags": {"reduced_mode": True}},
    )
    db.insert_session_data_rows([
        {**_imu_row(10, -1, 0, 1, 0.01, 2.0), "session_id": sid},
        {**_imu_row(10, -1, 1, 1, 0.02, 4.0), "session_id": sid},
    ])
    db.close()
    out = str(tmp_path / "out.csv")
    materialize_corrected_csv(db_path, sid, out, include_imu=True)

    rows = _read(out)
    assert len(rows) == 1
    assert float(rows[0]["bfi_left"]) == pytest.approx(4.0)
    assert float(rows[0]["imu_gyro_dps_left"]) == pytest.approx(2.0)
    assert float(rows[0]["imu_accel_dev_g_right"]) == pytest.approx(0.02)


def test_export_without_imu_flag_is_unchanged(tmp_path):
    """IMU data in the DB never changes the default export layout."""
    db_path, sid = _make_db(tmp_path, [_imu_row(10, 0, 0, 1, 0.01, 2.0)])
    out = str(tmp_path / "out.csv")
    materialize_corrected_csv(db_path, sid, out)
    with open(out, newline="", encoding="utf-8") as fh:
        header = next(csv.reader(fh))
    assert header == list(_NORMAL_HEADERS)
