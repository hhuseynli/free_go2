"""Unit tests for gestures.py and the /api/action path. Run: cd go2_brain && python3 -m unittest discover -s tests"""
import os
import sys
import threading
import types
import unittest
from unittest import mock

HERE = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, HERE)

import gestures  # noqa: E402
from fake_robot import FakeRobot  # noqa: E402


class FakeSport:
    """Records calls. Has every allowed method except Heart (simulates an older SDK)."""

    def __init__(self):
        self.calls = []
        for meth in list(gestures.POSTURE.values()) + list(gestures.OFFICE.values()) + list(gestures.DEMO.values()):
            if meth != "Heart":
                setattr(self, meth, self._rec(meth))
        # dangerous methods exist on the real SportClient; they must never be reached
        for meth in ("FrontFlip", "BackFlip", "LeftFlip", "FrontJump", "FrontPounce", "HandStand", "Scrape"):
            setattr(self, meth, self._rec(meth))

    def _rec(self, meth):
        def f():
            self.calls.append(meth)
            return 0
        return f


class TestPolicy(unittest.TestCase):
    def test_office_and_posture_allowed_in_manual(self):
        for name in list(gestures.POSTURE) + list(gestures.OFFICE):
            self.assertEqual(gestures.check(name, "MANUAL"), (True, ""), name)

    def test_case_insensitive(self):
        self.assertTrue(gestures.check("Hello", "MANUAL")[0])

    def test_not_in_manual_refused(self):
        for mode in ("FREE", "TRACK"):
            ok, err = gestures.check("hello", mode)
            self.assertFalse(ok)
            self.assertIn("MANUAL", err)

    def test_blocked_refused_even_with_demo_and_confirm(self):
        for name in gestures.BLOCKED:
            ok, err = gestures.check(name, "MANUAL", demo_enabled=True, confirmed=True)
            self.assertFalse(ok, name)
            self.assertIn("blocked", err)

    def test_unknown_refused(self):
        ok, err = gestures.check("selfdestruct", "MANUAL")
        self.assertFalse(ok)
        self.assertIn("unknown", err)
        self.assertFalse(gestures.check("", "MANUAL")[0])
        self.assertFalse(gestures.check(None, "MANUAL")[0])

    def test_demo_needs_flag_and_confirm(self):
        self.assertFalse(gestures.check("dance1", "MANUAL")[0])
        self.assertFalse(gestures.check("dance1", "MANUAL", demo_enabled=True)[0])
        self.assertFalse(gestures.check("dance1", "MANUAL", confirmed=True)[0])
        self.assertTrue(gestures.check("dance1", "MANUAL", demo_enabled=True, confirmed=True)[0])

    def test_lists_do_not_overlap(self):
        allowed = set(gestures.POSTURE) | set(gestures.OFFICE) | set(gestures.DEMO)
        self.assertEqual(allowed & gestures.BLOCKED, set())

    def test_panel_list(self):
        self.assertNotIn("dance1", gestures.panel_list())
        self.assertIn("dance1", gestures.panel_list(demo_enabled=True))
        self.assertIn("hello", gestures.panel_list())


class TestCallAction(unittest.TestCase):
    def test_calls_mapped_method(self):
        s = FakeSport()
        self.assertEqual(gestures.call_action(s, "stretch"), 0)
        self.assertEqual(s.calls, ["Stretch"])

    def test_blocked_never_reaches_sdk(self):
        s = FakeSport()
        for name in ("frontflip", "backflip", "handstand", "scrape", "FrontFlip"):
            self.assertEqual(gestures.call_action(s, name), gestures.UNKNOWN)
        self.assertEqual(s.calls, [])

    def test_missing_sdk_method(self):
        s = FakeSport()
        self.assertEqual(gestures.call_action(s, "heart"), gestures.NO_METHOD)
        self.assertEqual(s.calls, [])

    def test_fake_robot_refuses_unknown(self):
        r = FakeRobot()
        self.assertEqual(r.action("backflip"), gestures.UNKNOWN)
        self.assertIsNone(r.last_cmd)
        self.assertEqual(r.action("sit"), 0)
        self.assertEqual(r.last_cmd[0], "sit")


def _import_app():
    """Import app.py with cv2 and the camera/pose modules stubbed (not installed on CI)."""
    stubs = {"cv2": types.ModuleType("cv2")}
    nav = types.ModuleType("nav")
    for n in ("Follower", "Obstacles", "Wanderer", "safety_filter"):
        setattr(nav, n, object)
    per = types.ModuleType("perception")
    for n in ("Camera", "HandRaiseTracker", "PoseDetector"):
        setattr(per, n, object)
    stubs.update(nav=nav, perception=per)
    import numpy  # noqa: F401  import real deps first so patch.dict does not unload them
    with mock.patch.dict(sys.modules, stubs):
        sys.modules.pop("app", None)
        import app
    return app


class TestApiAction(unittest.TestCase):
    def setUp(self):
        app_mod = _import_app()
        self.App = app_mod.App
        self.logs = []
        self.robot = FakeRobot()
        self.stub = types.SimpleNamespace(
            mode="MANUAL", robot=self.robot, lock=threading.Lock(), status={},
            args=types.SimpleNamespace(dry_run=False, demo_gestures=False, max_speed=0.8),
            log=self.logs.append)

    def call(self, body):
        return self.App.api(self.stub, "/api/action", body)

    def test_allowed_gesture_is_sent(self):
        r = self.call({"name": "hello"})
        self.assertTrue(r["ok"])
        self.assertEqual(self.robot.last_cmd[0], "hello")

    def test_blocked_gesture_not_sent(self):
        r = self.call({"name": "frontflip"})
        self.assertFalse(r["ok"])
        self.assertIsNone(self.robot.last_cmd)

    def test_refused_outside_manual(self):
        self.stub.mode = "FREE"
        r = self.call({"name": "hello"})
        self.assertFalse(r["ok"])
        self.assertIsNone(self.robot.last_cmd)

    def test_dry_run_sends_nothing(self):
        self.stub.args.dry_run = True
        r = self.call({"name": "hello"})
        self.assertFalse(r["ok"])
        self.assertIn("DRY-RUN", r["error"])
        self.assertIsNone(self.robot.last_cmd)

    def test_demo_gesture(self):
        self.assertFalse(self.call({"name": "dance1", "confirm": True})["ok"])
        self.stub.args.demo_gestures = True
        self.assertFalse(self.call({"name": "dance1"})["ok"])
        self.assertTrue(self.call({"name": "dance1", "confirm": True})["ok"])
        self.assertEqual(self.robot.last_cmd[0], "dance1")


if __name__ == "__main__":
    unittest.main()
