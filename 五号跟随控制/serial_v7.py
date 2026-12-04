"""三号 USB 串口 v7，车头正中单路超声波配置。"""
import math
import re
from dataclasses import dataclass
from enum import IntFlag


BAUD_RATE = 115200
HEARTBEAT_S = 0.040
FIRMWARE_WATCHDOG_S = 0.600
_INT = re.compile(r"[+-]?[0-9]+")
_DECIMAL = re.compile(r"[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)")
_MAX_LINE = 256  # 本机接收缓冲上限，超长行一直丢到下一个行尾


def encode_command(command: str) -> bytes:
    """调用方给无行尾命令。检查取值，生成恰好一个 ASCII/LF 帧。"""
    if not command or len(command) > _MAX_LINE or not command.isascii():
        raise ValueError("串口命令必须是单行 ASCII")
    op, *args = re.split(" +", command.strip(" "))
    if not all(_INT.fullmatch(s) for s in args):
        raise ValueError("命令参数必须是十进制整数")
    values = list(map(int, args))
    if op == "S":
        valid = len(values) == 2 and all(-255 <= n <= 255 for n in values)
    elif op == "B":
        valid = not values or (len(values) == 1 and 10 <= values[0] <= 2000)
    elif op == "G":
        valid = values in ([0], [1])
    else:
        valid = op in ("X", "R") and not values
    if not valid:
        raise ValueError(f"不符合串口 v7 的命令：{command!r}")
    return (" ".join([op, *map(str, values)]) + "\n").encode("ascii")


class Flags(IntFlag):
    GAP_MODE = 1
    MPU_OK = 2
    BLE_READY = 4
    WHISK_LATCH = 8
    ULTRASONIC_FAULT = 16


@dataclass(frozen=True)
class Telemetry:
    distances_cm: tuple[float, ...]  # d1, d2, d3, d4, d5
    pitch: float
    roll: float
    rssi: int
    whisk: int
    state: int
    flags: Flags

    @property
    def front_cm(self):
        d3 = self.distances_cm[2]
        return None if d3 == -1 else d3


def parse_telemetry(line: bytes) -> Telemetry | None:
    """解析已分帧的一行。诊断、坏帧和不符合单路配置的帧返回 None。"""
    try:
        s = line.removesuffix(b"\n").removesuffix(b"\r").decode("ascii")
    except UnicodeDecodeError:
        return None
    if len(s) > _MAX_LINE or not s.startswith("D "):
        return None
    tokens = re.split(" +", s.rstrip(" "))
    if (len(tokens) != 12 or not all(_DECIMAL.fullmatch(t) for t in tokens[1:8])
            or not all(_INT.fullmatch(t) for t in tokens[8:])):
        return None
    d1, d2, d3, d4, d5, pitch, roll = map(float, tokens[1:8])
    rssi, whisk, state, flags = map(int, tokens[8:])
    if (any(v != -1 for v in (d1, d2, d4, d5)) or (d3 < 0 and d3 != -1)
            or not all(map(math.isfinite, (d3, pitch, roll)))
            or whisk not in range(4) or state not in range(8) or flags < 0):
        return None
    return Telemetry((d1, d2, d3, d4, d5), pitch, roll, rssi, whisk, state, Flags(flags))


class V7Link:
    """port 使用非阻塞 read、in_waiting 和 write；由一个控制循环独占。"""
    def __init__(self, port):
        self.port = port
        self._line = bytearray()
        self._overflow = False

    def send(self, command):
        data = encode_command(command)
        if self.port.write(data) != len(data):
            raise OSError("串口写入不完整")

    def receive(self):
        """处理当前到达的字节，保留半行，只返回完整有效的 D 帧。"""
        frames = []
        size = self.port.in_waiting
        if size:
            for b in self.port.read(size):
                if b in (10, 13):
                    if self._line and not self._overflow:
                        frame = parse_telemetry(bytes(self._line))
                        if frame is not None:
                            frames.append(frame)
                    self._line.clear()
                    self._overflow = False
                elif len(self._line) < _MAX_LINE:
                    self._line.append(b)
                else:
                    self._overflow = True
        return frames


def open_port(name):
    """仅实机需要 pyserial。调用者负责关闭返回的串口。"""
    import serial
    return serial.Serial(name, baudrate=BAUD_RATE, bytesize=serial.EIGHTBITS,
                         parity=serial.PARITY_NONE, stopbits=serial.STOPBITS_ONE,
                         timeout=0, write_timeout=0.1)
