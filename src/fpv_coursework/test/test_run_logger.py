import csv
import json

import numpy as np

from fpv_coursework.run_logger import RunLogger


def test_run_logger_writes_all_files(tmp_path):
    logger = RunLogger(str(tmp_path), "run1", "mission")
    logger.event(1.0, "state", "TAKING_OFF")
    logger.telemetry({"t": 1.5, "state": "FOLLOWING_PATH", "x": 0.25, "leg": 1})
    logger.plan({"plan_id": 1, "length_m": 3.2})
    logger.map_snapshot("plan_1", np.zeros((2, 3)), 0.05, -1.0, -2.0, (0.1, 0.2, 0.0))
    logger.write_json("summary.json", {"success": True})
    logger.close()

    run = tmp_path / "run1"
    events = list(csv.reader(open(run / "events_mission.csv", encoding="utf-8")))
    assert events[0] == ["t", "source", "kind", "message"]
    assert events[1][2:] == ["state", "TAKING_OFF"]
    telemetry = list(csv.DictReader(open(run / "telemetry.csv", encoding="utf-8")))
    assert telemetry[0]["x"] == "0.2500" and telemetry[0]["vx_cmd"] == ""
    assert json.loads((run / "plans.jsonl").read_text(encoding="utf-8"))["plan_id"] == 1
    snapshot = np.load(run / "maps" / "plan_1.npz")
    assert snapshot["values"].shape == (2, 3) and float(snapshot["resolution"]) == 0.05
    assert json.loads((run / "summary.json").read_text(encoding="utf-8"))["success"]

    # appending to an existing run keeps a single header
    again = RunLogger(str(tmp_path), "run1", "mission")
    again.event(2.0, "state", "LANDING")
    again.close()
    events = list(csv.reader(open(run / "events_mission.csv", encoding="utf-8")))
    assert len(events) == 3
