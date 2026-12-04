"""四号实时程序可调用的五号入口，独占一个 v7 串口并记录整次跟随。"""
from datetime import datetime
from pathlib import Path

from controller import Controller, SerialFollower
from serial_v7 import V7Link, open_port
from trial_log import TrialLog


def run_on_car(port_name, latest_packet, *, resume_h, stop_h):
    """latest_packet 非阻塞返回最新一帧字典、None 或抛 StopIteration。"""
    ctrl = Controller(resume_h=resume_h, stop_h=stop_h)
    logs = Path(__file__).with_name("联调记录")
    logs.mkdir(exist_ok=True)
    log = logs / f"{datetime.now():%Y%m%d_%H%M%S_%f}_跟随.csv"
    with log.open("x", encoding="utf-8-sig", newline="") as file, open_port(port_name) as port:
        print("本轮跟随记录", log)
        follower = SerialFollower(ctrl, V7Link(port), on_step=TrialLog(file).record)
        follower.run(latest_packet)
    return log
