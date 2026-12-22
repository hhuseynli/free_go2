"""Neo: voice commands, walking to a person. No network, no robot."""
import math
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

import neo
import wander
from camera_worker import CameraWorker
from test_homing import Clock, make


class ParseTest(unittest.TestCase):
    def test_commands(self):
        for text, cmd in (("Neo, stretch!", "stretch"), ("Hey Neo come here please", "come"), ("neo sit down", "sit"), ("Neo, stand up", "stand"),
                          ("sit, Neo", "sit"), ("Нео, иди сюда", "come"), ("Нео, дай лапу!", "hello"), ("Neo, bura gəl", "come"),
                          ("NEO, AYAĞA DUR", "stand"), ("Neo, dur", "stop"), ("Neo, rəqs et", "dance"), ("Neo, give me a card", "card"),
                          ("Neo go home", "charge"), ("Нео, стой", "stop"), ("Neo, follow me", "follow"), ("Neo, go for a walk", "walk")):
            self.assertEqual(neo.parse(text), (cmd, True), text)

    def test_only_when_spoken_to(self):
        for text in ("come here", "please sit down", "Welcome to Neo Motors, sit down", "NeoRobots can dance", "", "we should stop by the shop"):
            self.assertEqual(neo.parse(text), (None, False), text)
        self.assertEqual(neo.parse("Neo"), (None, True))
        self.assertEqual(neo.parse("stretch", called=True), ("stretch", True))
        self.assertEqual(neo.parse("stop!"), ("stop", True))
        self.assertEqual(neo.parse("Neo, don't sit"), (None, True))

    def test_every_phrase_is_understood(self):
        for cmd, phrases in neo.PHRASES.items():
            for p in phrases:
                self.assertEqual(neo.parse("Neo " + p), (cmd, True), p)


class Base(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        p = patch("time.monotonic", self.clock)
        p.start()
        self.addCleanup(p.stop)

    def world(self, start=(0., 0., 0.), battery=60):
        ctl, r = make("room", [(0., 0.), (-2., -1.), (2., -2.), (0., 1.5), (-2., .2)], start, (-3.3, .2, math.pi), battery)
        r.state = SimpleNamespace(body_height=.32, mode=0, imu_state=SimpleNamespace(rpy=[0, 0, 0]))
        r.age = lambda t: 0.
        r._cloud_t = r.lidar_pose_t = r.state_t = 0.
        ctl._dock_action = Mock()
        ctl.dock_sens = Mock()
        ctl.dock_sens.latest.return_value = ([], "")
        ctl.audio = Mock()
        ctl.audio.status.return_value = {"names": ["bark_1", "yes_1", "no_1", "happy_1"]}
        return ctl, r

    def go(self, ctl, secs, until=lambda: False):
        t0 = self.clock.t
        while self.clock.t - t0 < secs and not until():
            self.clock.t += .1
            ctl.step(self.clock.t)


class VoiceTest(Base):
    def test_tricks_and_answers(self):
        ctl, r = self.world()
        ctl.robot.action = Mock(return_value=0)
        self.assertTrue(ctl.api("/api/voice", {"text": "Neo, stretch"})["ok"])
        ctl.robot.action.assert_called_with("stretch")
        ctl.audio.play.assert_called_with("yes_1")
        self.clock.t += 10
        self.assertFalse(ctl.api("/api/voice", {"text": "Neo, dance"})["ok"])         # demo gestures are off
        ctl.args.demo_gestures = True
        self.assertTrue(ctl.api("/api/voice", {"text": "Neo, dance"})["ok"])
        ctl.robot.action.assert_called_with("dance")
        self.clock.t += 30
        ctl.view = None
        self.assertFalse(ctl.api("/api/voice", {"text": "Neo, dance"})["ok"])
        ctl.audio.play.assert_called_with("no_1")

    def test_name_alone_stands_still_and_listens(self):
        ctl, r = self.world()
        ctl.auto = True
        self.go(ctl, 1)
        self.assertEqual(ctl.state, "WANDER")
        ctl.api("/api/voice", {"text": "Neo"})
        self.go(ctl, 1)
        self.assertEqual(ctl.state, "WAITING")
        self.assertEqual(ctl.api("/api/voice", {"text": "stop"})["command"], "stop")
        self.assertFalse(ctl.auto or ctl.roam)
        self.go(ctl, 9)
        self.assertEqual(ctl.api("/api/voice", {"text": "sit down"})["to_me"], False)

    def come(self, person, bearing=None):
        """person: (x, y) in the room; the fake camera sees 80 deg."""
        ctl, r = self.world()
        cam = ctl.cam = Mock()
        cam.can_track.return_value = True
        cam.status.return_value = None

        def latest():
            dx, dy = person[0] - r.x, person[1] - r.y
            a = math.atan2(dy, dx) - r.yaw_
            a = math.atan2(math.sin(a), math.cos(a))
            near = (a, math.hypot(dx, dy)) if abs(a) < math.radians(27) else None
            return dict(near=near, pts=None, obs_xy=np.zeros((0, 2)), people=1, search=None, ang=None, dist=None, msg=""), 0.
        cam.latest = latest
        res = ctl.api("/api/voice", {"text": "Neo, come here", "bearing": bearing})
        self.assertTrue(res["ok"], res)
        self.go(ctl, 60, lambda: not ctl.come.active())
        return ctl, r

    def test_comes_from_the_front_and_from_behind(self):
        for person in ((2.2, .3), (-2., -1.)):
            ctl, r = self.come(person)
            self.assertEqual(ctl.come.phase, "done", ctl.come.result)
            self.assertTrue(1.0 < math.hypot(person[0] - r.x, person[1] - r.y) < 1.6)
            self.assertEqual(r.collisions, 0)
            ctl.cam.set_seek.assert_called_with(False)

    def test_the_microphone_shows_the_side(self):
        ctl, r = self.come((-2., -1.), bearing=math.atan2(-1., -2.))
        self.assertEqual(ctl.come.phase, "done")
        self.assertLess(ctl.come.turned, math.radians(190))

    def test_nobody_there(self):
        ctl, r = self.world()
        cam = ctl.cam = Mock()
        cam.can_track.return_value, cam.status.return_value = True, None
        cam.latest = lambda: (dict(near=None, pts=None, obs_xy=np.zeros((0, 2)), people=0, search=None, ang=None, dist=None, msg=""), 0.)
        ctl.api("/api/voice", {"text": "Neo come here"})
        self.go(ctl, 60, lambda: not ctl.come.active())
        self.assertEqual(ctl.come.phase, "failed")
        ctl.api("/api/voice", {"text": "Neo come here"})
        self.go(ctl, 3)
        ctl.api("/api/voice", {"text": "stop"})
        self.go(ctl, .3)
        self.assertFalse(ctl.come.active())
        self.assertEqual(ctl.state, "STOPPED")

    def test_camera_stays_with_one_person(self):
        w = CameraWorker.__new__(CameraWorker)
        w._near_box = None
        a, b = dict(box=(0, 0, 100, 200)), dict(box=(300, 0, 420, 230))
        self.assertIs(w._nearest([a, b]), b)
        self.assertIs(w._nearest([dict(box=(0, 0, 200, 400)), b]), b)
        self.assertIsNone(w._nearest([]))


if __name__ == "__main__":
    unittest.main()
