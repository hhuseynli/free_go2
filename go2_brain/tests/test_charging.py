"""When does he count as charging? The real robot_io.py, without a robot."""
import importlib
import sys
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock, patch

NAMES = ["", ".core", ".core.channel", ".go2", ".go2.sport", ".go2.sport.sport_client", ".idl", ".idl.sensor_msgs", ".idl.sensor_msgs.msg", ".idl.sensor_msgs.msg.dds_",
         ".idl.unitree_go", ".idl.unitree_go.msg", ".idl.unitree_go.msg.dds_", ".idl.geometry_msgs", ".idl.geometry_msgs.msg", ".idl.geometry_msgs.msg.dds_",
         ".idl.std_msgs", ".idl.std_msgs.msg", ".idl.std_msgs.msg.dds_", ".idl.nav_msgs", ".idl.nav_msgs.msg", ".idl.nav_msgs.msg.dds_",
         ".comm", ".comm.motion_switcher", ".comm.motion_switcher.motion_switcher_client"]


class ChargingTest(unittest.TestCase):
    def setUp(self):
        with patch.dict(sys.modules, {"unitree_sdk2py" + n: MagicMock() for n in NAMES}):
            sys.modules.pop("robot_io", None)
            self.m = importlib.import_module("robot_io")
        self.addCleanup(sys.modules.pop, "robot_io", None)
        self.t = 100.0
        p = patch.object(self.m.time, "monotonic", lambda: self.t)
        p.start()
        self.addCleanup(p.stop)
        self.io = object.__new__(self.m.RobotIO)
        self.io.lock, self.io.low_t, self.io._chg_since = threading.Lock(), -1e9, None

    def flow(self, ma, secs):
        for _ in range(int(secs * 10)):
            self.t += .1
            self.io._on_low(SimpleNamespace(bms_state=SimpleNamespace(current=ma, soc=94), motor_state=[]))
        return self.io.charging()

    def test_empty_and_nearly_full(self):
        self.assertFalse(self.flow(8000, 2.0))                    # contact bounces: not yet
        self.assertTrue(self.flow(8000, 2.0))
        self.flow(-2000, .2)
        self.assertTrue(self.flow(497, 4.0))                      # 94 %, measured on 2026-12-24

    def test_full_on_the_contacts_and_then_away(self):
        self.flow(800, 4.0)
        self.assertTrue(self.flow(0, 60.0))
        self.assertTrue(self.flow(-245, 5.0))
        self.assertFalse(self.flow(-1300, .1))                    # off the contacts: at once
        self.assertFalse(self.flow(-1300, 10.0))

    def test_full_when_the_program_starts(self):
        self.assertFalse(self.flow(-150, 2.0))
        self.assertTrue(self.flow(-245, 2.0))                     # 94 %, 2026-12-24: the old limit said "not charging"

    def test_never_without_a_charger(self):
        for ma in (-5990, -3897, -2276, -1300):                   # measured, standing and lying
            self.assertFalse(self.flow(ma, 10.0))
        self.flow(3000, 1.0)                                      # a moment is none
        self.assertFalse(self.flow(-2000, 1.0))

    def test_no_data(self):
        self.flow(800, 5.0)
        self.t += 2.0
        self.assertIsNone(self.io.charging())
        self.assertFalse(self.flow(800, 1.0))                     # counts from the start again


if __name__ == "__main__":
    unittest.main()
