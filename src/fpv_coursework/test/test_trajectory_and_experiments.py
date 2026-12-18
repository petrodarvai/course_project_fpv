import csv

import pytest

from fpv_coursework.core.trajectory import TrackRecorder
from fpv_coursework.run_logger import EXPERIMENT_FIELDS, append_experiment, experiment_row


def test_track_recorder_thins_and_limits_points():
    track = TrackRecorder(min_step=0.1, max_points=3)
    assert track.add(0.0, 0.0, 0.2)
    assert not track.add(0.05, 0.0, 0.2)  # hovering in place is not recorded
    assert track.add(0.0, 0.0, 2.0)       # climb counts in 3D
    track.add(1.0, 0.0, 2.0)
    track.add(2.0, 0.0, 2.0)
    assert track.points == [(0.0, 0.0, 2.0), (1.0, 0.0, 2.0), (2.0, 0.0, 2.0)]
    track.clear()
    assert track.points == []
    with pytest.raises(ValueError):
        TrackRecorder(min_step=0.0)


def summary(run_id, plans):
    return {"run_id": run_id, "scenario": "t4_dynamic", "safety_margin": 0.8, "result": "completed",
            "success": True, "replans": 1, "min_lidar_m": None, "plans": plans}


def test_experiment_row_averages_replanning_time():
    plans = [{"success": True, "replan": False, "planning_time_ms": 60.0},
             {"success": True, "replan": True, "planning_time_ms": 40.0},
             {"success": True, "replan": True, "planning_time_ms": 50.0},
             {"success": False, "replan": True, "planning_time_ms": 90.0}]
    row = experiment_row(summary("a", plans))
    assert row["replanning_time_ms_mean"] == 45.0
    assert set(row) == set(EXPERIMENT_FIELDS)
    assert experiment_row(summary("b", []))["replanning_time_ms_mean"] is None


def test_append_experiment_writes_header_once(tmp_path):
    path = tmp_path / "results" / "experiments.csv"
    append_experiment(str(path), summary("t4_run1", []))
    append_experiment(str(path), summary("t4_run2", []))
    rows = list(csv.DictReader(open(path, encoding="utf-8")))
    assert [r["run_id"] for r in rows] == ["t4_run1", "t4_run2"]
    assert rows[0]["min_lidar_m"] == "" and rows[0]["scenario"] == "t4_dynamic"
