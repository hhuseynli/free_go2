"""Bugs found by reading version 4 against the one before: each of these failed first."""
import json
import os
import tempfile
import unittest
from unittest.mock import patch

import greet
import life
import mapfind
import walls
from tests import test_greet, test_login, test_mapfind, test_play


class StopWinsTest(test_play.PlayBase):
    def stop_in_the_middle(self, ctl, r):
        """STOP comes while a step is under way: after it looked whether he wanders, before it decides what to do."""
        there, todo = r.charging, [1]

        def charging():
            if todo:
                todo.pop()
                ctl.api("/api/stop", {})
            return there()
        r.charging = charging

    def test_no_game_begins_when_stop_comes_in_the_same_moment(self):
        ctl, r = self.visitor()
        self.go(ctl, 1.)
        ctl.greet = None
        ctl.spot.met(self.clock.t)
        self.arms = lambda t: ("left", .5 if int(t * 5) % 4 < 2 else -.1)          # waves
        real, begun = ctl._play_start, []

        def start(*a, **kw):
            if not begun:
                begun.append(1)
                ctl.api("/api/stop", {})
            return real(*a, **kw)
        ctl._play_start = start
        self.go(ctl, 5., lambda: begun)
        self.assertTrue(begun)
        r.body.reset_mock()
        self.go(ctl, 3.)
        self.assertEqual((ctl.state, "hello" in r.actions), ("STOPPED", False))

    def test_no_habit_either(self):
        ctl, r = self.visitor()
        self.there = False
        self.go(ctl, 1.)
        ctl.args.idle_habits, ctl.args.life = True, False
        self.stop_in_the_middle(ctl, r)
        ctl.idle.pick = lambda *a: "stretch"
        ctl.gw.stuck_acc = 0.
        self.go(ctl, .1)
        self.assertFalse(ctl.auto)
        self.go(ctl, 3.)
        self.assertEqual((ctl.state, r.actions), ("STOPPED", []))

    def test_nor_does_he_sit_or_lie_down(self):
        for kind in (life.SIT, life.NAP):
            ctl, r = self.visitor()
            self.there = False
            self.go(ctl, 1.)
            ctl.args.life = True
            self.stop_in_the_middle(ctl, r)
            ctl.life.begin(kind, self.clock.t, "")
            ctl.life.stroll = lambda *a, **k: None                  # he is at the place for a nap already
            with patch.object(life, "KNOWN", 0):
                self.go(ctl, .1)
            self.assertFalse(ctl.auto)
            self.go(ctl, 3.)
            self.assertEqual((ctl.state, r.actions), ("STOPPED", []), kind)

    def test_wandering_off_joystick_and_remote_end_the_wish_to_play(self):
        for how in ("off", "joystick", "remote"):
            ctl, r = self.visitor()
            self.there, ctl.auto = False, True
            self.go(ctl, .5)
            self.assertTrue(ctl.api("/api/voice", {"text": "Neo, oyun"})["ok"])
            self.go(ctl, .3)
            if how == "off":
                ctl.api("/api/auto", {"on": False})
            elif how == "joystick":
                ctl.api("/api/joy", {"wz": .5})
                self.go(ctl, .3)
                ctl.api("/api/joy", {})
            else:
                r.remote = True
                self.go(ctl, .3)
                r.remote = False
            self.there = True                                       # somebody walks by
            self.go(ctl, 1.)
            self.assertIsNone(ctl.play, how)


class MapTest(test_mapfind.RestartTest):
    def test_carried_after_stop_he_does_not_begin_to_walk(self):
        """On an old map he took for the right one. STOP, somebody carries him: he notices, but nobody wanted him to walk."""
        for auto in (False, True):
            c = self.controller()
            self.misfit(c)
            c.grid.__dict__.update(test_mapfind.world(test_mapfind.T, lambda x, y: x > 1.5).__dict__)
            c.finder.result = mapfind.inverse(test_mapfind.T)
            c._find_map(mapfind.apply(test_mapfind.T, (4., 1., 1.)) + ("lidar",), 100.)
            self.assertIsNotNone(c.joined)
            c.auto = c.roam = auto
            c._lost(200.)
            self.assertIsNone(c.joined)
            self.assertEqual(c.auto, auto)
            self.tearDown(); self.setUp()


class KnownTest(test_greet.GreetTest):
    def test_met_again_too_soon_does_not_make_him_wait_longer(self):
        def knows(ctl):
            ctl.faces = test_greet.Mock()
            ctl.faces.book.people = {"Leyla": {"call": ""}}
            ctl.faces.answer.return_value = ("known", "Leyla")
        ctl, begun = self.visitor(["red"], prepare=knows)
        self.go(ctl, 30, lambda: ctl.state != "GREET")
        t = ctl.greeted["Leyla"]
        self.go(ctl, 100)
        ctl.met.people = []                                         # other light: only her face tells who she is
        ctl.met.wears = None
        self.go(ctl, 30, lambda: len(begun) > 1)
        self.assertEqual(len(begun), 2)
        self.go(ctl, 10, lambda: ctl.state != "GREET")
        self.assertEqual(ctl.greeted["Leyla"], t)                   # no new greeting
        self.assertAlmostEqual(ctl.met.people[0]["until"], t + greet.Greet.RECENT_S)


class DiskTest(unittest.TestCase):
    def test_a_full_disk_does_not_cost_the_lines(self):
        w = walls.Walls(os.path.join(tempfile.mkdtemp(), "walls.json"))
        w.add((0., 0., 0.))
        mine = list(w.lines)
        with patch.object(walls, "open", side_effect=OSError(28, "No space left on device"), create=True):
            w.lost()                                                # carried away: must not end the step in the middle
            self.assertEqual((w.lines, w.old), ([], mine))


class LoginTest(test_login.WebTest):
    def test_stop_works_whatever_the_login_does(self):
        with open(self.file, "w") as f:
            json.dump({"salt": "", "hash": "", "phones": {test_login.login._key("k"): "x"}}, f)
        self.ctl.login = self.new()
        code, data = self.ask("/api/stop", {}, "k")
        self.assertEqual((code, json.loads(data)["ok"]), (200, True))
        self.assertEqual(self.ctl.api.call_args[0], ("/api/stop", {}))
        self.ctl.login.inside = lambda cookie: 1 / 0
        self.ctl.api.reset_mock()
        self.assertEqual(self.ask("/api/stop", {})[0], 200)
        self.assertEqual(self.ctl.api.call_args[0], ("/api/stop", {}))

    def test_a_password_that_is_no_text_gets_an_answer(self):
        for _ in range(2):
            self.assertIn("Type the password", self.enter(password="\ud800" * 9)[1])
            self.enter(password=test_login.PW)


for c in (MapTest, KnownTest, LoginTest):                                    # only the new ones, not those of the class it builds on
    for base in c.__mro__[1:]:
        for n in list(vars(base)):
            if n.startswith("test_") and n not in vars(c):
                setattr(c, n, None)
