"""从交付包取样，派生的测试帧只用于检查控制逻辑。"""
import json
import unittest
import zipfile

from controller import Controller, DEFAULT_INPUT, MAX_PWM


class FollowTests(unittest.TestCase):
    def setUp(self):
        with zipfile.ZipFile(DEFAULT_INPUT) as archive:
            self.original = archive.read("examples.jsonl").splitlines()
        self.ctrl = Controller()
        self.n = 0

    def frame(self, action="FORWARD", x=0, h=0.13):
        p = json.loads(self.original[0])
        p["frame_id"] = self.n
        self.n += 1
        p["motion"]["action"] = action
        p["target"].update(err_x=x, h_ratio=h)
        return p

    def step(self, **kwargs):
        return self.ctrl.update(self.frame(**kwargs), self.n / 25)

    def test_original(self):
        cmds = [self.ctrl.update(json.loads(line), i / 25) for i, line in enumerate(self.original)]
        self.assertEqual(cmds, ["S 33 33", "S -36 36", "S 36 -36", "X", "X", "X"])

    def test_stop_resume_band(self):
        self.assertEqual(self.step(h=.19), "X")
        self.assertNotEqual(self.step(h=.17), "X")
        self.assertNotEqual(self.step(h=.19), "X")
        self.assertEqual(self.step(h=.20), "X")
        self.assertEqual(self.step(h=.19), "X")
        self.assertEqual(self.step(h=.40), "X")

    def test_steering_and_limit(self):
        for x in [-1, -.04, .7, 1]:
            for _ in range(25):
                _, left, right = self.step(x=x, h=.01).split()
                self.assertTrue(all(0 <= int(pwm) <= MAX_PWM for pwm in (left, right)))
            self.assertEqual((int(left) > int(right)) - (int(left) < int(right)),
                             0 if abs(x) <= .08 else (1 if x > 0 else -1))

    def test_planner_beats_target(self):
        self.step(x=1)
        self.assertLess(int(self.step(action="LEFT", x=1).split()[1]), 0)
        self.assertLess(int(self.step(action="RIGHT", x=-1).split()[2]), 0)
        self.assertEqual(self.step(action="STOP"), "X")

    def test_bad_frames_stop_while_moving(self):
        for field, value in (("target_id", 1), ("err_x", float("nan")),
                             ("h_ratio", 0), ("target_valid", False)):
            self.step()
            p = self.frame()
            p["target"][field] = value
            self.assertEqual(self.ctrl.update(p, self.n / 25), "X")
        for field, value in (("grid_available", False), ("version", True), ("frame_id", 0)):
            self.step()
            p = self.frame()
            p[field] = value
            self.assertEqual(self.ctrl.update(p, self.n / 25), "X")
        self.assertEqual(self.step(action="UNKNOWN"), "X")

    def test_watchdog(self):
        moving = self.step()
        self.assertNotEqual(moving, "X")
        self.assertEqual(self.ctrl.tick(.30), moving)
        self.assertEqual(self.ctrl.tick(.35), "X")
        self.assertEqual(self.ctrl.tick(.36), "X")


if __name__ == "__main__":
    unittest.main()
