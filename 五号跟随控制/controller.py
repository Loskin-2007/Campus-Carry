"""Campus Carry 五号跟随控制。视觉输入 v1，单路超声波串口输出 v7。默认离线回放。"""
import argparse
import csv
import json
import math
import sys
import time
import zipfile
from pathlib import Path

if __package__:
    from .serial_v7 import Flags, HEARTBEAT_S, encode_command
else:
    from serial_v7 import Flags, HEARTBEAT_S, encode_command


PERIOD = HEARTBEAT_S
TIMEOUT = 0.30
TELEMETRY_TIMEOUT = 0.35  # 五号实机跟随策略，按本机收到完整 D 行的时间
MAX_PWM = 110       # 初调上限，低于方案硬上限 200
DIST_GAIN = 900
TURN_GAIN = 220
CENTER_DEADZONE = 0.08
SMOOTH = 0.55       # 在 25 Hz 下，新指令占比
PIVOT_PWM = 65
DEFAULT_INPUT = Path(__file__).resolve().parent.parent / "给5号_视觉与路径接口_v1.zip"


def number(value, low, high):
    return type(value) in (int, float) and low <= value <= high


class Controller:
    """每个生产者会话创建一个实例，update 和 tick 由同一控制循环调用。"""

    def __init__(self, resume_h=0.18, stop_h=0.20):
        if not 0 < resume_h < stop_h <= 1:
            raise ValueError("需要 0 < resume_h < stop_h <= 1")
        self.resume_h, self.stop_h = resume_h, stop_h
        self.last_id = -1
        self.last_time = None
        self.stop("startup")

    def stop(self, reason):
        self.left = self.right = 0.0
        self.following = False
        self.command = "X"
        self.reason = reason
        return self.command

    def tick(self, now=None):
        """没有新帧也要调用。返回当前应发的单行命令，未附换行。"""
        now = time.monotonic() if now is None else now
        if self.last_time is None or now - self.last_time >= TIMEOUT:
            return self.stop("input_timeout")
        return self.command

    def update(self, packet, now=None):
        now = time.monotonic() if now is None else now
        dt = PERIOD if self.last_time is None else now - self.last_time
        if dt >= TIMEOUT:
            self.stop("input_timeout")
            dt = PERIOD
        if not isinstance(packet, dict) or type(packet.get("version")) is not int or packet["version"] != 1:
            return self.stop("invalid_version")
        frame = packet.get("frame_id")
        if type(frame) is not int or frame <= self.last_id:
            return self.stop("invalid_frame_id")
        self.last_id = frame
        self.last_time = now
        motion, target = packet.get("motion"), packet.get("target")
        if not isinstance(motion, dict) or not isinstance(motion.get("reason"), str):
            return self.stop("invalid_motion")
        action = motion.get("action")
        if action == "STOP":
            return self.stop(motion["reason"])
        if action not in ("FORWARD", "LEFT", "RIGHT"):
            return self.stop("unknown_action")
        if packet.get("grid_available") is not True:
            return self.stop("grid_missing")
        if not isinstance(target, dict) or target.get("target_valid") is not True:
            return self.stop("target_missing")
        if type(target.get("target_id")) is not int or target["target_id"] != 0:
            return self.stop("wrong_target")
        x, h = target.get("err_x"), target.get("h_ratio")
        box = target.get("bbox")
        if not (number(x, -1, 1) and number(h, 0, 1) and h > 0
                and number(target.get("area_ratio"), 0, 1) and target["area_ratio"] > 0
                and all(number(target.get(k), 0, sys.maxsize) for k in ("target_x", "target_y"))
                and isinstance(box, (list, tuple)) and len(box) == 4
                and all(type(v) is int and v >= 0 for v in box) and min(box[2:]) > 0):
            return self.stop("invalid_observation")

        if action == "FORWARD":
            # 越过远端才起步，进入近端时停车，防止边界抖动。
            if h >= self.stop_h or (not self.following and h >= self.resume_h):
                return self.stop("in_range")
            self.following = True
            base = min(MAX_PWM, DIST_GAIN * (self.stop_h - h))
            steer = TURN_GAIN * math.copysign(max(0, abs(x) - CENTER_DEADZONE), x)
            steer = max(-base, min(base, steer))
            left, right = base + steer, base - steer
            scale = min(1, MAX_PWM / max(left, right))
            left, right = scale * left, scale * right
        else:
            # 原地转向，避免在规划器只授权转向时继续向前追人。
            self.following = False
            left = PIVOT_PWM if action == "RIGHT" else -PIVOT_PWM
            right = -left

        alpha = 1 - (1 - SMOOTH) ** (min(max(0, dt), PERIOD * 2) / PERIOD)
        def ramp(old, goal):
            # 换向先撤掉原方向的力矩，加速平滑，减速立即生效。
            if old * goal < 0:
                old = 0.0
            if abs(goal) <= abs(old):
                return goal
            return old + alpha * (goal - old)

        self.left, self.right = ramp(self.left, left), ramp(self.right, right)
        if action in ("LEFT", "RIGHT"):
            pivot = min(abs(self.left), abs(self.right))
            self.left = math.copysign(pivot, left)
            self.right = -self.left
        l_pwm, r_pwm = round(self.left), round(self.right)
        self.command = f"S {l_pwm} {r_pwm}" if l_pwm or r_pwm else "X"
        self.reason = action.lower()
        return self.command


def telemetry_block_reason(t, age):
    if t is None or age >= TELEMETRY_TIMEOUT:
        return "telemetry_missing"
    if t.whisk or t.state >= 2 or t.flags & (Flags.WHISK_LATCH | Flags.ULTRASONIC_FAULT):
        return "firmware_stop"
    if t.front_cm is None or t.front_cm < 25:
        return "front_unknown_or_blocked"
    if not (t.flags & Flags.MPU_OK) or 9999 in (t.pitch, t.roll):
        return "imu_unavailable"
    return None


class SerialFollower:
    """串口实机入口。每 40 ms 调一次 step，packet 取四号最新帧或 None。"""

    def __init__(self, controller, link, on_step=None):
        self.controller = controller
        self.link = link
        self.on_step = on_step
        self.telemetry = None
        self.received_at = None

    def step(self, packet=None, now=None):
        now = time.monotonic() if now is None else now
        frames = self.link.receive()
        if frames:
            self.telemetry, self.received_at = frames[-1], now
        ctrl = self.controller
        command = ctrl.tick(now) if packet is None else ctrl.update(packet, now)
        age = now - self.received_at if self.received_at is not None else None
        blocked = telemetry_block_reason(self.telemetry, age)
        if blocked:
            command = ctrl.stop(blocked)
        elif packet is None and ctrl.reason in (
                "telemetry_missing", "firmware_stop", "front_unknown_or_blocked", "imu_unavailable"):
            command = ctrl.stop("await_fresh_vision")
        self.link.send(command)
        if self.on_step is not None:
            self.on_step(now, packet, self, command)
        return command

    def run(self, latest_packet):
        """latest_packet 非阻塞地交付新帧，没有新帧返回 None，结束时抛 StopIteration。"""
        self.controller.stop("startup")
        self.telemetry = self.received_at = None
        self.link.send("X")
        deadline = time.monotonic()
        try:
            while True:
                try:
                    packet = latest_packet()
                except StopIteration:
                    break
                self.step(packet)
                deadline = max(deadline + PERIOD, time.monotonic())
                time.sleep(max(0, deadline - time.monotonic()))
        finally:
            self.link.send(self.controller.stop("shutdown"))


def replay_rows(lines, controller, fps):
    now = 0.0
    for line in lines:
        if not line.strip():
            continue
        try:
            packet = json.loads(line)
            command = controller.update(packet, now)
        except (ValueError, RecursionError):
            packet = {}
            command = controller.stop("invalid_json")
        packet = packet if isinstance(packet, dict) else {}
        motion, target = packet.get("motion"), packet.get("target")
        motion = motion if isinstance(motion, dict) else {}
        target = target if isinstance(target, dict) else {}
        yield (round(now, 4), packet.get("frame_id"), motion.get("action"),
               target.get("err_x"), target.get("h_ratio"), command, controller.reason)
        now += 1 / fps
    now += TIMEOUT
    yield (round(now, 4), "", "", "", "", controller.tick(now), controller.reason)


def replay(lines, controller, fps, output):
    writer = csv.writer(output, lineterminator="\n")
    writer.writerow(("t_s", "frame_id", "action", "err_x", "h_ratio", "command", "reason"))
    writer.writerows(replay_rows(lines, controller, fps))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", nargs="?", type=Path, default=DEFAULT_INPUT)
    parser.add_argument("--fps", type=float, default=25, help="无时间戳回放的假定帧率")
    parser.add_argument("--resume-h", type=float, default=0.18)
    parser.add_argument("--stop-h", type=float, default=0.20)
    output = parser.add_mutually_exclusive_group()
    output.add_argument("--log", type=Path, help="另存为新的 UTF-8 CSV")
    output.add_argument("--wire", action="store_true", help="仅向标准输出写出回放产生的 ASCII/LF 指令")
    args = parser.parse_args()
    if not math.isfinite(args.fps) or args.fps <= 0:
        parser.error("fps 必须为有限正数")
    ctrl = Controller(args.resume_h, args.stop_h)
    if args.input.suffix.lower() == ".zip":
        with zipfile.ZipFile(args.input) as archive:
            lines = archive.read("examples.jsonl").decode("utf-8-sig").splitlines()
    else:
        lines = args.input.read_text(encoding="utf-8-sig").splitlines()
    if args.wire:
        for row in replay_rows(lines, ctrl, args.fps):
            sys.stdout.buffer.write(encode_command(row[-2]))
    elif args.log:
        with args.log.open("x", newline="", encoding="utf-8-sig") as log:
            replay(lines, ctrl, args.fps, log)
    else:
        replay(lines, ctrl, args.fps, sys.stdout)
