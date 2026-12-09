"""Unit tests for charging.ChargeMonitor. Run: cd go2_brain && python3 -m unittest discover -s tests"""
import os
import sys
import unittest
from types import SimpleNamespace

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from charging import CHARGING, NOT_CHARGING, UNKNOWN, ChargeMonitor, from_args  # noqa: E402
from fake_robot import FakeRobot  # noqa: E402


def feed(mon, t0, t1, step=0.5, **sample):
    t = t0
    while t <= t1 + 1e-9:
        mon.update(t, **sample)
        t += step
    return mon.state


class CurrentSignTests(unittest.TestCase):
    def test_unknown_before_data(self):
        self.assertEqual(ChargeMonitor().state, UNKNOWN)

    def test_positive_current_confirms_after_hold(self):
        mon = ChargeMonitor(current_sign=1, hold_s=5)
        self.assertEqual(feed(mon, 0, 4.5, soc=50, current_ma=1500), NOT_CHARGING)
        self.assertEqual(feed(mon, 5.0, 5.0, soc=50, current_ma=1500), CHARGING)

    def test_short_spike_does_not_confirm(self):
        mon = ChargeMonitor(current_sign=1, hold_s=5)
        feed(mon, 0, 3, soc=50, current_ma=1500)
        feed(mon, 3.5, 3.5, soc=50, current_ma=-800)   # robot stood up / drew power
        self.assertEqual(feed(mon, 4, 8, soc=50, current_ma=1500), NOT_CHARGING)

    def test_negative_sign_setting(self):
        mon = ChargeMonitor(current_sign=-1, hold_s=5)
        self.assertEqual(feed(mon, 0, 6, soc=50, current_ma=1500), NOT_CHARGING)
        mon = ChargeMonitor(current_sign=-1, hold_s=5)
        self.assertEqual(feed(mon, 0, 6, soc=50, current_ma=-1500), CHARGING)

    def test_small_current_ignored(self):
        mon = ChargeMonitor(current_sign=1, min_current_ma=200, hold_s=5)
        self.assertEqual(feed(mon, 0, 10, soc=50, current_ma=150), NOT_CHARGING)

    def test_unknown_sign_ignores_current(self):
        mon = ChargeMonitor(current_sign=None)
        self.assertEqual(feed(mon, 0, 30, soc=50, current_ma=3000), NOT_CHARGING)

    def test_drops_when_current_stops(self):
        mon = ChargeMonitor(current_sign=1, hold_s=5)
        feed(mon, 0, 6, soc=50, current_ma=1500)
        self.assertEqual(mon.state, CHARGING)
        self.assertEqual(feed(mon, 6.5, 7, soc=50, current_ma=-900), NOT_CHARGING)

    def test_bad_sign_rejected(self):
        with self.assertRaises(ValueError):
            ChargeMonitor(current_sign=2)


class SocRiseTests(unittest.TestCase):
    def test_soc_rise_confirms_without_sign(self):
        mon = ChargeMonitor(current_sign=None, soc_window_s=600, soc_rise=1)
        feed(mon, 0, 300, step=10, soc=40, current_ma=0)
        self.assertEqual(mon.state, NOT_CHARGING)
        self.assertEqual(feed(mon, 310, 310, soc=41, current_ma=0), CHARGING)
        self.assertIn("SOC rose 40% -> 41%", mon.reason)

    def test_slow_rise_outside_window_does_not_confirm(self):
        mon = ChargeMonitor(current_sign=None, soc_window_s=600, soc_rise=1)
        mon.update(0, soc=40)
        self.assertEqual(mon.update(700, soc=41), NOT_CHARGING)   # old sample fell out of the window

    def test_soc_falling_is_not_charging(self):
        mon = ChargeMonitor(current_sign=None)
        self.assertEqual(mon.update(0, soc=60), NOT_CHARGING)
        self.assertEqual(mon.update(60, soc=59), NOT_CHARGING)


class StaleTests(unittest.TestCase):
    def test_tick_marks_stale_unknown(self):
        mon = ChargeMonitor(current_sign=1, hold_s=5, stale_s=2)
        feed(mon, 0, 6, soc=50, current_ma=1500)
        self.assertEqual(mon.tick(7), CHARGING)
        self.assertEqual(mon.tick(9), UNKNOWN)

    def test_as_dict_for_panel(self):
        mon = ChargeMonitor(current_sign=1, hold_s=5)
        feed(mon, 0, 6, soc=50, current_ma=1500, status=3, power_v=29.1, power_a=1.2)
        d = mon.as_dict(10)
        self.assertEqual(d["state"], CHARGING)
        self.assertEqual(d["current_ma"], 1500)
        self.assertEqual(d["status"], 3)
        self.assertEqual(d["for_s"], 5.0)


class FromArgsTests(unittest.TestCase):
    def test_from_args(self):
        mon = from_args(SimpleNamespace(charge_current_sign="negative", charge_min_ma=300))
        self.assertEqual(mon.current_sign, -1)
        self.assertEqual(mon.min_current_ma, 300)
        self.assertIsNone(from_args(SimpleNamespace(charge_current_sign="unknown", charge_min_ma=200)).current_sign)


class FakeRobotTests(unittest.TestCase):
    def test_fake_robot_dock_simulation(self):
        robot = FakeRobot()
        mon = ChargeMonitor(current_sign=1, hold_s=5)
        for i in range(12):
            robot.set_bms(t=float(i), soc=55, current_ma=1800)
            sample, t = robot.bms_sample()
            mon.update(t, **sample)
        self.assertEqual(mon.state, CHARGING)
        self.assertEqual(robot.battery, 55)
        self.assertIsNone(robot.last_cmd)   # the monitor never commands the robot


if __name__ == "__main__":
    unittest.main()
