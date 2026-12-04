import json
import subprocess
import sys
import unittest
import zipfile
from pathlib import Path

from controller import Controller, DEFAULT_INPUT, SerialFollower
from demo import MemoryPort
from serial_v7 import Flags, V7Link, parse_telemetry


GOOD = b"D -1.0 -1.0 80.0 -1.0 -1.0 -0.5 1.2 0 0 0 2\n"


class SerialV7Tests(unittest.TestCase):
    def setUp(self):
        self.port = MemoryPort()
        self.link = V7Link(self.port)
        self.follower = SerialFollower(Controller(), self.link)
        with zipfile.ZipFile(DEFAULT_INPUT) as archive:
            self.first = json.loads(archive.read("examples.jsonl").splitlines()[0])

    def test_command_bytes(self):
        for cmd in ("S -255 255", "S 0 0", "X", "B", "B 10", "B 2000", "G 0", "G 1", "R"):
            self.link.send(cmd)
            self.assertEqual(self.port.tx[-1], cmd.encode("ascii") + b"\n")
        for cmd in ("", "S 0", "S 256 0", "S 1.0 0", "S 1 2 3", "B 9", "B 2001",
                    "G 2", "R 0", "X\nS 1 1", "S ０ 0", "X\r"):
            with self.subTest(cmd=cmd), self.assertRaises(ValueError):
                self.link.send(cmd)

    def test_receive_fragments_diagnostics_and_multiple_lines(self):
        self.port.rx.extend(b"# USFAULT mask=0x11 bad=2\r\n" + GOOD[:20])
        self.assertEqual(self.link.receive(), [])
        event = b"D -1 -1 -1 -1 -1 9999.0 9999.0 -62 3 7 24\r"
        self.port.rx.extend(GOOD[20:] + b"\r" + event + b"\n")
        a, b = self.link.receive()
        self.assertEqual((a.front_cm, a.pitch, a.roll, a.rssi), (80, -.5, 1.2, 0))
        self.assertEqual((b.front_cm, b.whisk, b.state), (None, 3, 7))
        self.assertEqual(b.flags, Flags.WHISK_LATCH | Flags.ULTRASONIC_FAULT)

    def test_drop_whole_bad_line_then_recover(self):
        for bad in (GOOD.split(b" 2\n")[0], GOOD.rstrip()+b" 12",
                    GOOD.replace(b"80.0", b"nan"), GOOD.replace(b"80.0", b"-2"),
                    GOOD.replace(b" 2\n", b" 0x10"), GOOD.replace(b" 2\n", b" 2.0"),
                    GOOD.replace(b"D -1.0", b"D 44"), GOOD.replace(b"D ", b"D \xff")):
            with self.subTest(bad=bad):
                self.assertIsNone(parse_telemetry(bad))
        self.port.rx.extend(GOOD.rstrip() + b" "*300 + GOOD)
        self.assertEqual(self.link.receive(), [])
        self.port.rx.extend(GOOD)
        self.assertEqual(len(self.link.receive()), 1)

    def test_live_heartbeat_and_visual_timeout(self):
        self.port.rx.extend(GOOD)
        self.follower.step(self.first, now=0)
        self.follower.step(now=.04)
        self.port.rx.extend(GOOD)
        self.follower.step(now=.30)
        self.assertEqual(self.port.tx, [b"S 33 33\n", b"S 33 33\n", b"X\n"])

    def test_live_stop_and_recovery_need_new_vision(self):
        self.assertEqual(self.follower.step(self.first, now=0), "X")
        for index, bad in enumerate((
                GOOD.replace(b"80.0", b"-1.0"), GOOD.replace(b"80.0", b"24.9"),
                GOOD.replace(b"-0.5", b"9999"), GOOD.replace(b" 2\n", b" 0\n"),
                GOOD.replace(b" 2\n", b" 18\n"), GOOD.replace(b"0 0 2\n", b"0 3 2\n"),
                GOOD.replace(b"0 0 2\n", b"2 0 2\n"), GOOD.replace(b" 2\n", b" 10\n"))):
            t = index + 1
            self.port.rx.extend(bad)
            self.assertEqual(self.follower.step(dict(self.first, frame_id=2*t), t), "X")
            self.port.rx.extend(GOOD)
            self.assertEqual(self.follower.step(now=t+.04), "X")
            self.assertNotEqual(self.follower.step(dict(self.first, frame_id=2*t+1), t+.08), "X")
        self.port.rx.extend(b"# a diagnostic cannot refresh telemetry\n")
        self.assertEqual(self.follower.step(dict(self.first, frame_id=40), 8.5), "X")

    def test_loop_exit_stops(self):
        self.follower.run(lambda: next(iter(())))
        self.assertEqual(self.port.tx, [b"X\n", b"X\n"])

    def test_original_zip_wire_output(self):
        path = Path(__file__).with_name("controller.py")
        wire = subprocess.check_output([sys.executable, str(path), "--wire"])
        self.assertEqual(wire, b"S 33 33\nS -36 36\nS 36 -36\nX\nX\nX\nX\n")


if __name__ == "__main__":
    unittest.main()
