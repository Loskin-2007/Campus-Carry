import unittest

from bringup import pulse, watch
from demo import MemoryPort, d_line
from serial_v7 import V7Link


class BenchTests(unittest.TestCase):
    def setUp(self):
        self.now = 0
        self.port = MemoryPort()
        self.log = []

    def run_trial(self, function, feed):
        def clock():
            return self.now
        def sleep(dt):
            self.now = round(self.now + dt, 5)
            self.port.rx.extend(feed(round(self.now / .04)))
        return function(V7Link(self.port), lambda *row: self.log.append(row), clock, sleep)

    def left(self, *args):
        return pulse(args[0], "S 60 0", *args[1:])

    def test_watch_never_writes(self):
        self.run_trial(watch, lambda i: d_line() if i == 4 else b"")
        self.assertEqual(self.port.tx, [])
        self.assertEqual(len(self.log), 1)

    def test_short_pulse_stops(self):
        self.run_trial(self.left, lambda i: d_line() if i % 2 == 0 else b"")
        self.assertEqual(self.port.tx[0], b"X\n")
        self.assertEqual(self.port.tx.count(b"S 60 0\n"), 10)
        self.assertEqual(self.port.tx[-1], b"X\n")

    def test_conflicting_batch_immediately_stops(self):
        result = self.run_trial(self.left, lambda i: d_line(20, 2)+d_line() if i == 6 else d_line())
        self.assertIn("中止", result)
        self.assertEqual(self.port.tx.count(b"S 60 0\n"), 4)
        self.assertEqual(self.port.tx[-1], b"X\n")

    def test_missing_d_never_moves(self):
        self.run_trial(self.left, lambda i: b"")
        self.assertEqual(set(self.port.tx), {b"X\n"})

    def test_stale_d_interrupts_pulse(self):
        result = self.run_trial(self.left, lambda i: d_line() if i in (1,2) else b"")
        self.assertIn("中止", result)
        self.assertEqual(self.port.tx[-1], b"X\n")
