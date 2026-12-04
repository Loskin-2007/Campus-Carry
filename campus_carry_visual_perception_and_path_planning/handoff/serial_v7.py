"""ESP32 v7 单路超声波接口。直接运行可从标准输入解码逐行遥测。"""

from dataclasses import asdict, dataclass
import json
import math
import re
import sys


@dataclass(frozen=True)
class Telemetry:
    front_cm: float | None
    pitch_deg: float | None
    roll_deg: float | None
    rssi_dbm: int | None
    whisk: int
    state: int
    flags: int


def parse_telemetry(line: bytes) -> Telemetry | None:
    """接受一行串口数据，诊断行、坏帧和非单路配置均返回 None。"""
    fields = line.split()
    if len(fields) != 12 or fields[0] != b"D":
        return None
    if not all(re.fullmatch(rb"[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)", v)
               for v in fields[1:8]):
        return None
    if not all(re.fullmatch(rb"[+-]?[0-9]+", v) for v in fields[8:]):
        return None
    try:
        d1, d2, front, d4, d5, pitch, roll = map(float, fields[1:8])
        rssi, whisk, state, flags = map(int, fields[8:])
    except ValueError:
        return None
    if (d1, d2, d4, d5) != (-1, -1, -1, -1):
        return None
    if not all(map(math.isfinite, (front, pitch, roll))) or (front < 0 and front != -1):
        return None
    if whisk not in range(4) or state not in range(8) or flags < 0:
        return None
    return Telemetry(None if front == -1 else front, None if pitch == 9999 else pitch,
                     None if roll == 9999 else roll, rssi or None, whisk, state, flags)


def encode_command(command: str, *values: int) -> bytes:
    """生成一行可传给串口 write() 的 ASCII 字节，拒绝超范围参数。"""
    if any(type(value) is not int for value in values):
        raise ValueError("串口参数必须是整数")
    if command == "S":
        valid = len(values) == 2 and all(-255 <= v <= 255 for v in values)
    elif command == "B":
        valid = not values or (len(values) == 1 and 10 <= values[0] <= 2000)
    elif command == "G":
        valid = values in ((0,), (1,))
    else:
        valid = command in ("X", "R") and not values
    if not valid:
        raise ValueError("无效的 v7 命令或参数")
    return (" ".join([command, *map(str, values)]) + "\n").encode("ascii")


if __name__ == "__main__":
    for raw_line in sys.stdin.buffer:
        sample = parse_telemetry(raw_line)
        if sample is not None:
            print(json.dumps(asdict(sample), allow_nan=False), flush=True)
