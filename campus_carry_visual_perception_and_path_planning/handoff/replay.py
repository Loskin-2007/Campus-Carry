"""读取本目录的离线样例，在终端显示控制端收到的数据。"""

import json
from pathlib import Path


def describe(packet):
    target = packet["target"]
    action = packet["motion"]["action"]
    if (packet["version"] != 1 or not target["target_valid"]
            or not packet["grid_available"] or action not in ("FORWARD", "LEFT", "RIGHT")):
        return "停车"
    label = {"FORWARD": "前进", "LEFT": "左转", "RIGHT": "右转"}[action]
    return f"{label}  水平偏差 {target['err_x']:+.3f}  框高比 {target['h_ratio']:.3f}"


if __name__ == "__main__":
    for line in Path(__file__).with_name("examples.jsonl").read_text(encoding="utf-8").splitlines():
        packet = json.loads(line)
        print(f"帧 {packet['frame_id']}  {describe(packet)}")
