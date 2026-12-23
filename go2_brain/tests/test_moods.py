"""Moods, idle habits, party mode. No network, no robot."""
import random
import unittest
from unittest.mock import Mock

import numpy as np

import moods
from tests.test_neo import Base


class MoodTest(unittest.TestCase):
    def test_moods(self):
        m = moods.Mood()
        self.assertEqual(m.update(0., 80, False), "calm")
        self.assertEqual(m.update(0., 35, False), "sleepy")
        self.assertEqual(m.update(1., 36, False), "sleepy")                  # no flicker at the limit
        self.assertAlmostEqual(m.speed(.3, .8), .21)
        self.assertAlmostEqual(m.speed(.15, .8), .15)
        self.assertEqual(m.update(2., 30, True), "calm")
        m.met(3.)
        self.assertEqual(m.update(4., 80, False), "curious")
        m.card_taken(5.)
        self.assertEqual(m.update(6., 80, False), "excited")
        self.assertEqual(m.speed(.8, .8), .8)
        self.assertEqual(m.update(70., None, None), "calm")

    def test_idle_waits_until_it_is_alone(self):
        i = moods.Idle(0., random.Random(1))
        self.assertIsNone(i.pick(200., True, "calm"))
        self.assertIsNone(i.pick(205., False, "calm"))
        self.assertIn(i.pick(209., False, "sleepy"), ("sit", "stretch"))
        self.assertIsNone(i.pick(210., False, "calm"))


class ShowTest(Base):
    def start(self, **kw):
        ctl, r = self.world((0., 0., 0.))
        ctl.args.__dict__.update(kw)
        r.body = Mock(return_value=0)
        ctl.auto = True
        self.go(ctl, .5)
        ctl._room = lambda: 1.5
        return ctl, r

    def test_party(self):
        for demo in (False, True):
            ctl, r = self.start(demo_gestures=demo)
            self.assertTrue(ctl.api("/api/voice", {"text": "Neo, party time"})["ok"])
            x = r.x
            self.go(ctl, 90, lambda: ctl.state == "WANDER" and ctl.show and not ctl.show.active())
            self.assertEqual(r.actions, ["hello", "stretch", "heart"] + ["dance"] * demo)
            self.assertEqual(ctl.state, "WANDER")
            self.assertLess(abs(r.x - x), .3)
            self.assertEqual(r.body.call_args[0], (0., 0., 0.))

    def test_unknown_move_is_skipped(self):
        ctl, r = self.start()
        r.action = Mock(side_effect=lambda n: -1 if n == "heart" else 0)
        t0 = self.clock.t
        ctl.api("/api/party", {"on": True})
        self.go(ctl, 60, lambda: not ctl.show.active())
        self.assertLess(self.clock.t - t0, 20)

    def test_no_room_no_party(self):
        ctl, r = self.start()
        ctl._room = lambda: .5
        self.assertFalse(ctl.api("/api/party", {"on": True})["ok"])

    def test_stop_joystick_and_remote_end_it(self):
        for how, after in (("stop", "STOPPED"), ("joy", "MANUAL"), ("remote", "REMOTE")):
            ctl, r = self.start()
            ctl.api("/api/party", {"on": True})
            self.go(ctl, 1)
            self.assertEqual(ctl.state, "SHOW")
            if how == "stop":
                ctl.api("/api/stop", {})
            elif how == "joy":
                ctl.api("/api/joy", {"vx": .5})
            else:
                r.remote = True
            self.go(ctl, .2)
            self.assertEqual(ctl.state, after)
            self.go(ctl, 10)
            self.assertEqual(r.actions, ["hello"])

    def test_sits_and_gets_up_when_called(self):
        ctl, r = self.start()
        ctl._start_show("sit", moods.HABITS["sit"], self.clock.t)
        self.go(ctl, 2)
        self.assertEqual(r.actions, ["sitdown"])
        ctl.api("/api/voice", {"text": "Neo"})
        self.go(ctl, 1)
        self.assertEqual((r.actions, ctl.state), (["sitdown", "situp"], "ACTION"))
        ctl, r = self.start()                                                    # STOP: it does not get up by itself
        ctl._start_show("sit", moods.HABITS["sit"], self.clock.t)
        self.go(ctl, 2)
        ctl.api("/api/stop", {})
        self.go(ctl, 10)
        self.assertEqual(r.actions, ["sitdown"])

    def test_idle_habits_while_wandering(self):
        ctl, r = self.start(idle_habits=True, no_pauses=True)
        self.go(ctl, 240)
        self.assertTrue(r.actions or r.body.called)
        self.assertEqual(r.collisions, 0)
        ctl, r = self.start()
        self.go(ctl, 150)
        self.assertFalse(r.actions or r.body.called)                             # off by default


if __name__ == "__main__":
    unittest.main()
