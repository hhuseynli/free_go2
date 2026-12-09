"""Unit tests for quiet.QuietHours. Run: cd go2_brain && python3 -m unittest discover -s tests"""
import datetime as dt
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from quiet import QuietHours, parse_window  # noqa: E402


def at(h, m=0):
    return dt.datetime(2026, 12, 10, h, m)


class WindowTests(unittest.TestCase):
    def test_parse(self):
        self.assertEqual(parse_window("19:00-09:00"), (1140, 540))
        self.assertIsNone(parse_window(""))
        for bad in ("25:00-09:00", "19:00-19:00", "19-09", "19:00"):
            with self.assertRaises(ValueError):
                parse_window(bad)

    def test_overnight_window(self):
        q = QuietHours("19:00-09:00")
        for h, m, want in [(18, 59, False), (19, 0, True), (23, 30, True), (0, 0, True),
                           (8, 59, True), (9, 0, False), (13, 0, False)]:
            self.assertEqual(q.in_window(at(h, m)), want, f"{h}:{m}")

    def test_same_day_window(self):
        q = QuietHours("12:00-14:00")
        self.assertFalse(q.in_window(at(11, 59)))
        self.assertTrue(q.in_window(at(12, 0)))
        self.assertFalse(q.in_window(at(14, 0)))

    def test_disabled_never_quiet(self):
        q = QuietHours(None)
        self.assertFalse(q.enabled)
        self.assertFalse(q.is_quiet(0, at(23)))
        self.assertEqual(q.mode_allowed("FREE", 0, at(23)), (True, ""))
        self.assertEqual(q.as_dict(0), {"enabled": False})


class GateTests(unittest.TestCase):
    def test_blocks_autonomy_in_window(self):
        q = QuietHours("19:00-09:00")
        for mode in ("FREE", "TRACK"):
            ok, why = q.mode_allowed(mode, 0, at(22))
            self.assertFalse(ok)
            self.assertIn("Quiet hours", why)
        self.assertEqual(q.mode_allowed("MANUAL", 0, at(22)), (True, ""))
        self.assertFalse(q.action_allowed(0, at(22))[0])

    def test_allows_outside_window(self):
        q = QuietHours("19:00-09:00")
        self.assertTrue(q.mode_allowed("FREE", 0, at(11))[0])
        self.assertTrue(q.action_allowed(0, at(11))[0])

    def test_override_expires(self):
        q = QuietHours("19:00-09:00", override_min=30)
        q.start_override(1000.0)
        self.assertTrue(q.mode_allowed("TRACK", 1000.0 + 29 * 60, at(22))[0])
        self.assertFalse(q.mode_allowed("TRACK", 1000.0 + 30 * 60, at(22))[0])

    def test_cancel_override(self):
        q = QuietHours("19:00-09:00")
        q.start_override(0.0)
        q.cancel_override()
        self.assertTrue(q.is_quiet(1.0, at(22)))

    def test_status_dict(self):
        q = QuietHours("19:00-09:00", override_min=30)
        q.start_override(0.0)
        d = q.as_dict(60.0, at(22))
        self.assertEqual(d, {"enabled": True, "window": "19:00-09:00", "in_window": True,
                             "quiet": False, "override_left_s": 1740})

    def test_clock_injection(self):
        q = QuietHours("19:00-09:00", clock=lambda: at(20))
        self.assertTrue(q.is_quiet(0))


if __name__ == "__main__":
    unittest.main()
