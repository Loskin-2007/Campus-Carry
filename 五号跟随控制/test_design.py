import csv
import contextlib
import io
import json
import tempfile
import unittest
import zipfile
from pathlib import Path
from unittest.mock import patch

import live_follow
from calibrate import read_heights, thresholds
from controller import Controller, DEFAULT_INPUT, SerialFollower
from demo import MemoryPort, d_line, scenarios
from serial_v7 import V7Link
from trial_log import TrialLog


class DesignTests(unittest.TestCase):
    def test_calibration_observations_even_when_planner_stops(self):
        def row(i, h, **target):
            return json.dumps(dict(version=1, frame_id=i, motion={"action": "STOP"},
                                   target=dict(target_valid=True, target_id=0, h_ratio=h) | target))
        lines = ["{", row(0, .23), row(0, .9), row(1, .2, target_id=3),
                 row(2, .21, target_valid=False), row(3, float("nan")), row(4, .22)]
        with tempfile.TemporaryDirectory() as directory:
            p = Path(directory) / "observations.jsonl"
            p.write_text("\n".join(lines), encoding="utf-8-sig")
            self.assertEqual(read_heights(p), ([.23, .22], 7))

    def test_separate_distance_groups(self):
        self.assertEqual(thresholds([.20, .21, .22], [.18, .19], [.14, .15, .16]), (.15, .21))

    def test_ambiguous_distance_groups(self):
        for groups in (([.2], [.19]*2, [.18]*2), ([.20, .24], [.21]*2, [.19, .23]),
                       ([.2]*2, [.17, .19], [.18]*2), ([.2]*2, [.19, .2], [.18]*2)):
            with self.subTest(groups=groups), self.assertRaises(ValueError):
                thresholds(*groups)

    def test_record_matches_sent_wire_and_data_age(self):
        stream = io.StringIO()
        port = MemoryPort()
        f = SerialFollower(Controller(), V7Link(port), TrialLog(stream).record)
        f.step(now=10)
        port.rx.extend(d_line())
        f.step(now=10.04)
        f.step(now=10.44)
        rows = list(csv.DictReader(io.StringIO(stream.getvalue())))
        self.assertEqual([r["command"] + "\n" for r in rows], [v.decode() for v in port.tx])
        self.assertEqual([r["d_age_s"] for r in rows], ["", "0.0", "0.4"])
        self.assertEqual([r["reason"] for r in rows], ["telemetry_missing", "input_timeout", "telemetry_missing"])
        self.assertEqual((rows[-1]["front_cm"], rows[-1]["frame_id"]), ("80.0", ""))

    def test_report_uses_actual_protocol_and_protection(self):
        traces = scenarios()
        self.assertEqual([r["command"] for r in traces["handoff"]],
                         ["S 33 33", "S -36 36", "S 36 -36", "X", "X", "X"])
        self.assertNotEqual(traces["approach"][-1]["command"], "X")
        self.assertEqual(traces["compare"][-1]["command"], "X")
        self.assertEqual([traces["protection"][i]["reason"] for i in (3, 5, 8, 10)],
                         ["firmware_stop", "front_unknown_or_blocked", "await_fresh_vision", "forward"])
        gaps = traces["interruption"]
        self.assertEqual((gaps[8]["reason"], gaps[19]["reason"], gaps[22]["reason"]),
                         ("input_timeout", "telemetry_missing", "forward"))

    def test_camera_entry_writes_trial_and_exits_stopped(self):
        port = MemoryPort()
        port.rx.extend(d_line())
        with zipfile.ZipFile(DEFAULT_INPUT) as samples:
            packets = iter([json.loads(samples.read("examples.jsonl").splitlines()[0])])
        with tempfile.TemporaryDirectory() as folder, patch.object(
                live_follow, "__file__", str(Path(folder) / "live_follow.py")), patch.object(
                live_follow, "open_port", return_value=contextlib.nullcontext(port)):
            log = live_follow.run_on_car("fake", lambda: next(packets), resume_h=.18, stop_h=.20)
            with log.open(encoding="utf-8-sig") as file:
                rows = list(csv.DictReader(file))
        self.assertEqual(port.tx, [b"X\n", b"S 33 33\n", b"X\n"])
        self.assertEqual((len(rows), rows[0]["command"], rows[0]["frame_id"]), (1, "S 33 33", "0"))
