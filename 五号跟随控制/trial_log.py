"""把一次跟随联调的输入、实际写出的请求和停车原因保存在同一张表。"""
import csv


class TrialLog:
    def __init__(self, file):
        self.start = None
        self.rows = csv.writer(file)
        self.rows.writerow(("t_s", "frame_id", "action", "visual_reason", "err_x", "h_ratio",
                            "front_cm", "d_age_s", "pitch", "roll", "whisk", "state", "flags",
                            "resume_h", "stop_h", "command", "reason"))

    def record(self, now, packet, follower, command):
        if self.start is None:
            self.start = now
        p = packet if isinstance(packet, dict) else {}
        motion, target = p.get("motion"), p.get("target")
        motion = motion if isinstance(motion, dict) else {}
        target = target if isinstance(target, dict) else {}
        t = follower.telemetry
        telemetry = (None,) * 7 if t is None else (
            t.front_cm, round(now - follower.received_at, 4), t.pitch, t.roll,
            t.whisk, t.state, int(t.flags))
        ctrl = follower.controller
        self.rows.writerow((round(now - self.start, 4), p.get("frame_id"), motion.get("action"),
                            motion.get("reason"), target.get("err_x"), target.get("h_ratio"),
                            *telemetry, ctrl.resume_h, ctrl.stop_h, command, ctrl.reason))
