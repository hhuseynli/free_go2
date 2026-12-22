import gzip
import json
import math
import os
import sys
import tempfile
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import blackbox
import measure
import wander


class MeasureTest(unittest.TestCase):
    def drive(self, gain=(.8, .6, .9), side_lag=.5, sent=lambda c: c, tag=True, secs=600):
        """A perfect robot with known gains, tag 1.6 m ahead."""
        log, m = [], measure.Measure(0., lambda s: log.append(s))
        x, y, a, side, last = 0., 0., 0., 0., (0., 0., 0.)
        for k in range(int(secs * 10)):
            t = k * .1
            c = m.step(t, (1.6 - x, -y, -math.degrees(a) + (k % 3) * .01) if tag else None, (x, y, a), last)
            if not m.active():
                break
            last = sent(c) if c != "stop" else (0., 0., 0.)
            side = side + .1 if abs(last[1]) > 0 else 0.
            vx, vy = last[0] * gain[0], last[1] * gain[1] if side > side_lag else 0.
            x, y, a = x + (vx * math.cos(a) - vy * math.sin(a)) * .1, y + (vx * math.sin(a) + vy * math.cos(a)) * .1, a + last[2] * gain[2] * .1
        return m, log

    def test_finds_the_gains(self):
        m, log = self.drive()
        self.assertEqual(m.phase, "done")
        text = " ".join(log)
        self.assertIn("walking: 80%", text)
        self.assertRegex(text, r"sidestep: (59|60|61)% of the asked speed, after 0\.[56]")
        self.assertRegex(text, r"turning: 9[0-5]%")

    def test_no_room_or_no_tag_ends_it(self):
        m, _ = self.drive(sent=lambda c: (c[0] * .25, c[1], c[2]))
        self.assertEqual(m.phase, "failed")
        self.assertIn("no room", m.result)
        m, _ = self.drive(tag=False)
        self.assertEqual((m.phase, m.k), ("failed", 0))

    def test_stop_and_remote_end_it(self):
        for how in ("remote", "stop"):
            a = SimpleNamespace(sim=True, auto=False, speed=.3, manual_speed=.5, fresh_map=True, no_camera=True, dry_run=False,
                                resume_after=3, need_panel=False, no_pauses=False, rate=10.)
            import sim_robot
            c = wander.Controller(a, sim_robot.SimRobot("room"))
            c._update_status, c.log = lambda *a, **k: None, lambda m: None
            c.dock_sens = Mock(latest=lambda *a, **k: ([], ""))
            for _ in range(8):
                c.step(time.monotonic())
                time.sleep(.02)
            c.robot.charging = lambda: False
            c.robot.state = SimpleNamespace(body_height=.3, mode=1, imu_state=SimpleNamespace(rpy=(0., 0., 0.)))
            self.assertIsNone(c._start_measure())
            c.step(time.monotonic())
            self.assertTrue(c.measure.active())
            if how == "stop":
                c.api("/api/stop", {})
            else:
                c.robot.remote_active = lambda: True
            c.step(time.monotonic())
            self.assertFalse(c.measure.active())


class BlackBoxTest(unittest.TestCase):
    def test_writes_and_keeps_only_the_newest(self):
        with tempfile.TemporaryDirectory() as d:
            for k in range(50):
                open(os.path.join(d, "run_2020%04d_000000.jsonl.gz" % k), "w").close()
            b = blackbox.BlackBox(d)
            for k in range(100):
                b.put({"cmd": [k, 0, 0]})
            for _ in range(50):
                time.sleep(.02)
                if b.q.empty():
                    break
            time.sleep(.1)
            self.assertEqual(len(os.listdir(d)), b.KEEP)
            rows = []
            try:
                with gzip.open(b.path, "rt") as f:
                    rows += (json.loads(x) for x in f)
            except EOFError:                                            # still open, as after a power cut
                pass
            self.assertGreaterEqual(len(rows), 99)

    def test_a_full_queue_does_not_block(self):
        with tempfile.TemporaryDirectory() as d:
            b = blackbox.BlackBox.__new__(blackbox.BlackBox)
            import queue
            b.clock, b.q, b.lost = time.time, queue.Queue(2), 0
            for _ in range(5):
                b.put({})
            self.assertEqual(b.lost, 3)


if __name__ == "__main__":
    unittest.main()
