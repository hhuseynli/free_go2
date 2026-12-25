"""Tricks by himself: what he does on a stroll, every condition for the big ones, every way they end. The real controller, no robot."""
import importlib
import math
import os
import random
import sys
import tempfile
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import MagicMock, Mock, patch

import numpy as np

import gestures
import tricks
import wander
from tests.test_neo import Base

ON = {"upright": -1.35, "handstand": 1.3}            # how far he leans on two legs, rad
real_sleep = time.sleep


class TrickBase(Base):
    def dog(self, **kw):
        ctl, r = self.world((0., 0., 0.), 80)
        ctl.args.__dict__.update(dict(life=True, moods=True, greet=True), **kw)
        r.body = Mock(return_value=0)
        r.heats = [36] * 12
        r.temps = lambda: r.heats
        r.age = lambda t: self.clock.t - t
        r.old = 0.                                                      # s, how old what he feels is
        self.persons, self.cam_age, self.never, self.stuck, self.rise = [], 0., False, False, 1.
        cam = ctl.cam = Mock()
        cam.status.return_value = None
        cam.can_track.return_value = True
        cam.latest = lambda: (dict(near=self.persons[0][:2] if self.persons else None, persons=self.persons, colours=None, pts=None, hands=None,
                                   obs_xy=np.zeros((0, 2)), people=len(self.persons), search=None, ang=None, dist=None, msg=""), self.cam_age)
        act, self.did, self.up, self.side, self.codes = r.action, [], None, 0., {}

        def action(name):
            self.did.append((round(self.clock.t, 1), name))
            code = self.codes.get(name, 0)
            if code == 0:
                if name in ON and not self.never:
                    self.up = (self.clock.t, ON[name])
                elif name.endswith("_off") and not self.stuck:
                    self.up = None
                act(name)
            return code
        r.action = action
        stop = r.stop

        def stopping():                                                 # as robot_io.stop: it ends the mode too
            if self.up is not None and self.did[-1][1] in ON:
                r.action(self.did[-1][1] + "_off")
            stop()
        r.stop = stopping
        move = r.move

        def moving(*c):
            self.assertIsNone(self.up, "walks on two legs")
            return move(*c)
        r.move = moving
        for k in range(12):                                             # he has walked here before
            for q in range(6):
                ctl.grid.trail.append((-2. + 4. * k / 11, -1.2 + .5 * q))
        ctl._room = lambda: 2.
        for name, v in (("too_near", False), ("crowded", False), ("seen_part", 1.)):        # the room of the simulator is small: tested by themselves below
            p = patch.object(tricks, name, Mock(return_value=v))
            setattr(self, name, p.start())
            self.addCleanup(p.stop)
        self.ctl, self.r = ctl, r
        return ctl, r

    def go(self, ctl, secs, until=lambda: False):
        t0 = self.clock.t
        while self.clock.t - t0 < secs and not until():
            self.clock.t += .1
            r = self.r
            lean = self.up[1] if self.up is not None and self.clock.t - self.up[0] > self.rise else 0.
            r.state.imu_state.rpy = [self.side, lean, 0.]
            r.state_t = self.clock.t - r.old
            ctl.step(self.clock.t)

    def names(self):
        return [q[1] for q in self.did]

    def begin(self, name="rear", **kw):
        """The button in the app, until he is up."""
        ctl, r = self.dog(**kw)
        self.go(ctl, 1.)
        res = ctl.api("/api/tricks", {"try": name})
        self.assertTrue(res["ok"], res)
        self.go(ctl, 5., lambda: ctl.trick.phase == "on")
        self.assertEqual(ctl.trick.phase, "on", (ctl.trick.why, ctl.trick_note))
        self.go(ctl, 1.5)
        self.assertEqual((ctl.trick.phase, ctl.state), ("on", "TRICK"))
        return ctl, r


class TryTest(TrickBase):
    def test_each_stand_once(self):
        for name, on in (("rear", "upright"), ("front", "handstand")):
            ctl, r = self.dog()
            self.go(ctl, 1.)
            self.assertTrue(ctl.api("/api/tricks", {"try": name})["ok"])
            t0 = self.clock.t
            self.go(ctl, 20., lambda: not ctl._tricking())
            self.assertEqual(self.names(), [on, on + "_off", "balancestand"])
            (a, _), (b, _), (c, _) = self.did
            self.assertGreaterEqual(a - t0, 1.9)                         # he looks first
            self.assertLessEqual(b - a, 4.2)
            self.assertGreaterEqual(c - b, .9)
            self.assertEqual((ctl.trick.result, ctl.trick_note, ctl.trick_set.tried), ("ok", "Went well", [tricks.LEGS[name]]))
            self.go(ctl, 5.)
            self.assertEqual((ctl.state, len(self.did)), ("STOPPED", 3))      # once
            self.assertFalse(ctl.trick_set.legs)                          # the switch stays off

    def test_not_before_he_stands_still_and_flat(self):
        for what in ("moves", "slope"):
            ctl, r = self.dog()
            self.go(ctl, 1.)
            if what == "moves":
                r.velocity = lambda: (.2, 0., 0.)
            else:
                self.side = .15
            ctl.api("/api/tricks", {"try": "rear"})
            self.go(ctl, 10.)
            self.assertEqual((self.did, ctl.trick_note), ([], "Not done: he does not stand still on a flat floor"), what)

    def against(self):
        """Everything that speaks against a stand: (name, how, still true while he is up)."""
        def hot(n, i):
            return lambda c, r: r.heats.__setitem__(i, n)
        yield "lidar", lambda c, r: setattr(r, "lidar_points_base", lambda **k: None), True
        yield "imu", lambda c, r: setattr(r, "old", 1.), True
        yield "camera", lambda c, r: setattr(self, "cam_age", 2.), True
        yield "person", lambda c, r: setattr(self, "persons", [(.2, 2.5, 0)]), True
        yield "somewhere", lambda c, r: setattr(self, "persons", [(.2, None, 0)]), True
        yield "no temps", lambda c, r: setattr(r, "temps", lambda: None), True
        yield "thigh", hot(49, 7), True                                  # rear right: carries him
        yield "any motor", hot(51, 1), True
        yield "battery", lambda c, r: setattr(r, "battery", 40), True
        yield "charging", lambda c, r: setattr(r, "charging", lambda: True), True
        yield "mode", lambda c, r: (setattr(c.args, "sim", False), setattr(c, "motion_mode", "ai")), True
        yield "fault", lambda c, r: setattr(c, "_check_codes", lambda d: c.faults_on.update(motor=1)), True
        yield "warm", hot(43, 7), False                                  # good enough to end it in peace
        yield "low", lambda c, r: setattr(r, "battery", 48), False
        yield "room", lambda c, r: setattr(c, "_room", lambda: 1.3), False
        yield "high thing", lambda c, r: setattr(self.too_near, "return_value", True), False
        yield "crowded", lambda c, r: setattr(self.crowded, "return_value", True), False
        yield "not seen", lambda c, r: setattr(self.seen_part, "return_value", .5), False
        yield "charger", lambda c, r: setattr(c.pad, "pose", (1., 0., 0.)), False

    def test_every_condition(self):
        for name, how, during in self.against():
            ctl, r = self.dog()
            self.go(ctl, 1.)
            how(ctl, r)
            self.go(ctl, 1.2)
            ctl.api("/api/tricks", {"try": "rear"})
            self.go(ctl, 8.)
            self.assertNotIn("upright", self.names(), name)
            self.assertTrue(ctl.trick_note.startswith("Not done: "), (name, ctl.trick_note))
            ctl, r = self.begin()
            t0 = self.clock.t
            how(ctl, r)
            self.go(ctl, 1.3, lambda: "upright_off" in self.names())
            self.assertEqual("upright_off" in self.names(), during, name)
            if during:
                self.assertLessEqual(self.did[-1][0] - t0, 1.2, name)
                r.old = 0.
                self.go(ctl, 10.)
                self.assertEqual((ctl.trick.result, ctl.trick_set.tried), ("ok", []), name)

    def test_front_thighs_for_the_handstand(self):
        for name, begins in (("front", False), ("rear", True)):
            ctl, r = self.dog()
            r.heats[1] = 44
            self.go(ctl, 1.)
            ctl.api("/api/tricks", {"try": name})
            self.go(ctl, 8.)
            self.assertEqual(len(self.did) > 0, begins)

    def test_the_one_who_asks_may_have_taken_the_camera_off(self):
        ctl, r = self.dog()
        self.go(ctl, 1.)
        ctl.cam = None
        self.assertTrue(ctl.api("/api/tricks", {"try": "rear"})["ok"])
        self.go(ctl, 12.)
        self.assertEqual((ctl.trick.result, ctl.trick_set.tried), ("ok", []))       # but this says nothing about him with it
        self.assertIn("without the camera", ctl.trick_note)

    def test_refused_while_he_does_something_else(self):
        ctl, r = self.dog()
        self.go(ctl, 1.)
        for obj, name, bad in ((ctl, "auto", True), (r, "remote", True), (r.state, "body_height", .1), (ctl, "home", Mock()), (ctl.args, "dry_run", True)):
            was = getattr(obj, name)
            setattr(obj, name, bad)
            self.assertFalse(ctl.api("/api/tricks", {"try": "rear"})["ok"], name)
            setattr(obj, name, was)
        self.assertFalse(ctl.api("/api/tricks", {"try": "nonsense"})["ok"])
        self.assertIsNone(ctl.trick)

    def test_pressed_in_the_middle_of_a_step(self):
        """The step before began with an older gen: that is no STOP."""
        ctl, r = self.dog()
        self.go(ctl, 1.)
        there, todo = r.charging, [1]

        def charging():
            if todo:
                todo.pop()
                ctl.api("/api/tricks", {"try": "rear"})
            return there()
        r.charging = charging
        self.go(ctl, 12.)
        self.assertEqual(ctl.trick_note, "Went well")


class EndTest(TrickBase):
    def test_stop_joystick_remote(self):
        for how in ("stop", "joy", "remote"):
            ctl, r = self.begin()
            r.move = Mock(side_effect=r.move)
            n = len(self.did)
            if how == "stop":
                ctl.api("/api/stop", {})
                self.assertEqual(self.did[n][1], "upright_off")          # at once, not at the next step
            else:
                if how == "joy":
                    ctl.api("/api/joy", {"vx": .5})
                else:
                    r.remote = True
                self.go(ctl, .3)
                self.assertEqual(self.did[n][1], "upright_off")
            if how == "remote":
                n = len(self.did)
                self.go(ctl, 12.)
                self.assertEqual((ctl.state, len(self.did)), ("REMOTE", n))       # whoever has the remote has him
                r.remote = False
            self.go(ctl, 10., lambda: not ctl._tricking())
            self.assertEqual((ctl.trick.result, self.names()[-1]), ("ok", "balancestand"), how)
            r.move.assert_not_called()
            self.assertTrue(ctl.trick_note.startswith("Ended early"))
            self.assertEqual(ctl.trick_set.tried, [])

    def test_stop_in_the_very_step_that_starts_it(self):
        ctl, r = self.dog()
        self.go(ctl, 1.)
        ctl.api("/api/tricks", {"try": "rear"})
        real = ctl._trick_send

        def send(t, what, now):
            if what == "on":
                ctl.api("/api/stop", {})
            return real(t, what, now)
        ctl._trick_send = send
        self.go(ctl, 10.)
        self.assertEqual((self.did, ctl.trick_note), ([], "Not done: STOP"))

    def test_nothing_else_moves_him_until_he_is_down(self):
        ctl, r = self.begin()
        for path, body in (("/api/action", {"name": "sit"}), ("/api/action", {"name": "hello"}), ("/api/party", {"on": True}), ("/api/gesture", {"name": "nod"}), ("/api/home", {"on": True}), ("/api/dock", {"on": True, "target_cm": 40}),
                           ("/api/undock", {"sure": True}), ("/api/measure", {"on": True}), ("/api/track", {"on": True}), ("/api/tricks", {"try": "front"}), ("/api/play", {"now": True})):
            self.assertFalse(ctl.api(path, body)["ok"], path)
        self.assertIsNotNone(ctl._start_come(0., self.clock.t))
        self.assertIsNotNone(ctl._start_party())
        self.assertEqual(self.names(), ["upright"])
        self.stuck = True                                                # the "off" does not help at once
        for _ in range(30):
            ctl.api("/api/joy", {"vx": .5})
            self.go(ctl, .1)                                             # moving() fails when he walks now
        self.assertGreaterEqual(self.names().count("upright_off"), 3)    # asked again
        self.stuck = False
        self.go(ctl, 10.)
        self.assertEqual(ctl.trick.result, "ok")

    def test_hot_legs_first_down_then_he_lies(self):
        ctl, r = self.begin()
        r.heats[7] = 60
        self.go(ctl, 1.)
        self.assertEqual(self.names()[:2], ["upright", "upright_off"])
        self.assertNotIn("standdown", self.names())
        self.go(ctl, 12., lambda: "standdown" in self.names())
        self.assertEqual(self.names(), ["upright", "upright_off", "balancestand", "standdown"])

    def test_he_tips_to_the_side(self):
        ctl, r = self.begin()
        self.up, self.side = None, .8
        self.go(ctl, .3)
        self.assertEqual(self.names()[-1], "upright_off")

    def test_he_does_not_come_back(self):
        for auto in (False, True):
            ctl, r = self.begin()
            ctl.trick_set.save(on=True, legs=True, tried=list(tricks.LEGS.values()))
            self.stuck = True
            ctl.auto = ctl.roam = auto
            self.go(ctl, 14.)
            s = ctl.trick_set
            self.assertEqual((ctl.trick.result, ctl.auto, ctl.roam, s.on, s.legs, s.tried), ("failed", False, False, False, False, [tricks.FRONT]))
            self.assertTrue([a for a in ctl.alerts.list() if a["kind"] == "trick" and a["urgent"]])
            n = len(self.did)
            self.go(ctl, 30.)
            self.assertNotIn("balancestand", self.names())
            self.assertEqual((ctl.state, len(self.did)), ("STOPPED", n))

    def test_he_does_not_get_up(self):
        ctl, r = self.dog()
        self.never = True
        self.go(ctl, 1.)
        ctl.api("/api/tricks", {"try": "rear"})
        self.go(ctl, 15.)
        self.assertEqual((self.names(), ctl.trick_note, ctl.trick_set.tried), (["upright", "upright_off", "balancestand"], "Ended early: he did not get up", []))

    def test_refused(self):
        ctl, r = self.dog()
        self.codes["upright"] = 3203
        self.go(ctl, 1.)
        ctl.api("/api/tricks", {"try": "rear"})
        self.go(ctl, 15.)
        self.assertEqual(self.names(), ["upright", "upright_off", "balancestand"])
        self.assertIn("did not accept", ctl.trick_note)

    def test_the_map_does_not_learn_from_it(self):
        ctl, r = self.begin()
        with patch.object(ctl.grid, "update") as learned:
            self.go(ctl, 1.)
            learned.assert_not_called()
        ctl.box = Mock()
        self.go(ctl, .1)
        self.assertEqual(ctl.box.put.call_args[0][0]["trick"][:2], [tricks.REAR, "on"])


class StrollTest(TrickBase):
    def stroll(self, legs=True, minutes=20, **kw):
        ctl, r = self.dog(**kw)
        ctl.trick_set.save(on=True, legs=legs, tried=list(tricks.LEGS.values()))
        ctl.trick_set.save(legs=legs)
        ctl.tricks = tricks.Chooser(self.clock.t, random.Random(2))
        self.shows, start = [], ctl._start_show

        def show(name, *a, **k):
            self.shows.append((self.clock.t, name))
            return start(name, *a, **k)
        ctl._start_show = show
        ctl.auto = ctl.roam = True
        self.go(ctl, minutes * 60.)
        return ctl, r

    def test_a_while(self):
        random.seed(4)
        ctl, r = self.stroll()
        all_ = sorted(self.shows + [q for q in self.did if q[1] in ("crossstep", "upright", "handstand")])
        names = [n for _, n in all_]
        print(len(self.shows), "small,", {k: names.count(k) for k in ("crossstep", "upright", "handstand")}, "odo", round(r.odo))
        self.assertTrue(all(a != b for a, b in zip(names, names[1:])), names)
        self.assertTrue(20 <= len(self.shows) <= 50, len(self.shows))
        self.assertTrue(4 <= names.count("crossstep") <= 9)
        up = [t for t, n in all_ if n in ON]
        self.assertTrue(1 <= len(up) <= 4 and all(b - a >= 300. for a, b in zip(up, up[1:])), up)
        self.assertEqual(self.names().count("crossstep"), self.names().count("crossstep_off"))
        self.assertGreater(r.odo, 60.)
        self.assertEqual(r.collisions, 0)
        self.assertFalse({"sitdown", "standdown"} & set(self.names()))

    def test_only_what_is_switched_on(self):
        ctl, r = self.stroll(legs=False, minutes=10)
        self.assertIn("crossstep", self.names())
        self.assertFalse(set(ON) & set(self.names()))
        ctl, r = self.dog()
        ctl.auto = True
        ctl._start_show = Mock()
        self.go(ctl, 300.)
        self.assertEqual((self.did, ctl._start_show.called), ([], False))         # both off: as before

    def test_not_with_people(self):
        ctl, r = self.dog()
        ctl.trick_set.save(on=True, legs=True, tried=list(tricks.LEGS.values()))
        self.go(ctl, 1.)
        ctl.auto = True
        ctl._meets = lambda *a: False
        ctl.tricks.small_t = ctl.tricks.cross_t = ctl.tricks.legs_t = 0.
        self.persons = [(.3, 5., 0)]
        ctl._start_show = Mock()
        self.go(ctl, 20.)
        self.assertEqual((self.did, ctl._start_show.called), ([], False))
        self.persons = []
        self.go(ctl, 7.)
        self.assertEqual(self.did, [])                                   # gone a moment ago
        self.go(ctl, 5., lambda: ctl._tricking(began=True))
        self.assertTrue(ctl._tricking(began=True))
        self.persons = [(.3, 2.8, 0)]
        self.go(ctl, .2)
        self.assertTrue(self.names()[-1].endswith("_off"))

    def test_cross_step_ends_when_he_drifts_or_it_gets_tight(self):
        for how in ("drift", "tight", "lidar", "switch", "auto"):
            ctl, r = self.dog()
            ctl.trick_set.save(on=True)
            self.go(ctl, 1.)
            ctl.auto = True
            ctl.tricks.seen_t = ctl.tricks.cross_t = 0.
            self.go(ctl, 20., lambda: "crossstep" in self.names())
            self.assertIn("crossstep", self.names())
            self.go(ctl, 1.)
            self.assertEqual(ctl.trick.phase, "on")
            if how == "drift":
                ctl.trick_at = (ctl.pose[0] + .5,) + tuple(ctl.pose[1:])
            elif how == "tight":
                ctl._room = lambda: .5
            elif how == "lidar":
                r.lidar_points_base = lambda **k: None
            else:
                ctl.api("/api/tricks" if how == "switch" else "/api/auto", {"on": False})
            self.go(ctl, .2)
            self.assertIn("crossstep_off", self.names(), how)

    def test_stop_in_the_step_he_chooses_one(self):
        ctl, r = self.dog()
        ctl.trick_set.save(on=True)
        self.go(ctl, 1.)
        ctl.auto = True
        ctl.tricks.seen_t = ctl.tricks.cross_t = 0.
        real = ctl.tricks.pick
        ctl.tricks.pick = lambda *a: (ctl.api("/api/stop", {}), real(*a))[1]
        self.go(ctl, 10.)
        self.assertEqual((self.did, ctl.state), ([], "STOPPED"))


class PounceTest(TrickBase):
    def someone(self, dist=3.2, **on):
        ctl, r = self.dog()
        ctl.trick_set.save(tried=list(tricks.TRY.values()), **(on or dict(pounce=True)))
        p = patch.object(tricks, "way_ahead", Mock(return_value=True))
        self.ahead = p.start()
        self.addCleanup(p.stop)
        self.persons, self.open, look = [(0., dist, 0)], True, ctl.cam.latest

        def latest():
            snap, age = look()
            t = math.floor(self.clock.t * 5) / 5
            return dict(snap, hands=dict(t=t, left=False, right=False, swing={}, open=self.open)), age
        ctl.cam.latest = latest
        self.go(ctl, 1.)
        ctl.auto = True
        return ctl, r

    def test_leaps_to_two_open_hands(self):
        ctl, r = self.someone()
        self.go(ctl, 1.)
        self.assertEqual(self.did, [])
        self.go(ctl, 5., lambda: self.did)
        self.assertEqual(self.names(), ["pounce"])
        self.persons = [(0., 1.9, 0)]                                    # closer than before: that is the leap
        self.go(ctl, 8., lambda: not ctl._tricking())
        self.assertEqual((self.names(), ctl.trick_note), (["pounce", "balancestand"], "Went well"))
        self.open = False
        n = self.names().count("pounce")
        self.open = True
        self.go(ctl, 6.)
        self.assertEqual(self.names().count("pounce"), n)                # not again and again

    def test_a_bow_when_a_leap_is_not_possible(self):
        cases = {"person": lambda c, r: setattr(self, "persons", [(0., 2.8, 0)]), "second person": lambda c, r: setattr(self, "persons", [(0., 3.2, 0), (.9, 2.5, 0)]),
                 "lane": lambda c, r: setattr(self.ahead, "return_value", False), "battery": lambda c, r: setattr(r, "battery", 45),
                 "legs": lambda c, r: r.heats.__setitem__(1, 44), "not tried": lambda c, r: c.trick_set.save(on=True, tried=[]), "off": lambda c, r: c.trick_set.save(on=True, pounce=False)}
        for name, how in cases.items():
            ctl, r = self.someone(pounce=True)
            how(ctl, r)
            self.go(ctl, 4.)
            self.assertNotIn("pounce", self.names(), name)
            pitch = [c[0][1] for c in r.body.call_args_list]
            self.assertTrue(pitch and max(pitch) == .30, (name, pitch))
            self.go(ctl, 3.)
            self.assertEqual(r.body.call_args[0][0], 0., name)

    def test_nothing_with_both_off_or_hands_down(self):
        for how in ("off", "down"):
            ctl, r = self.someone(**({"on": False} if how == "off" else {}))
            self.open = how == "off"
            ctl._meets = lambda *a: False
            self.go(ctl, 5.)
            self.assertEqual((self.did, [c for c in r.body.call_args_list if c[0][1] == .30]), ([], []), how)

    def test_stop_before_the_leap(self):
        ctl, r = self.someone()
        self.go(ctl, 5., lambda: ctl._tricking())
        ctl.api("/api/stop", {})
        self.go(ctl, 6.)
        self.assertEqual((self.did, ctl.state), ([], "STOPPED"))

    def test_try_from_the_app(self):
        ctl, r = self.dog()
        self.go(ctl, 1.)
        with patch.object(tricks, "way_ahead", Mock(return_value=False)):
            ctl.api("/api/tricks", {"try": "pounce"})
            self.go(ctl, 5.)
        self.assertEqual((self.did, ctl.trick_note), ([], "Not done: less than 2.5 m free in front of him"))
        self.assertFalse(ctl.api("/api/tricks", {"pounce": True})["ok"])
        with patch.object(tricks, "way_ahead", Mock(return_value=True)):
            ctl.api("/api/tricks", {"try": "pounce"})
            self.go(ctl, 10.)
        self.assertEqual((self.names(), ctl.trick_set.tried), (["pounce", "balancestand"], [tricks.POUNCE]))
        self.assertTrue(ctl.api("/api/tricks", {"pounce": True})["ok"])
        self.assertEqual((ctl.trick_set.pounce, ctl.trick_set.legs, ctl.trick_set.gaits), (True, False, False))
        self.assertFalse(ctl.api("/api/tricks", {"gaits": True})["ok"])         # each needs its own try


class GaitTest(TrickBase):
    def lively(self, level=.75, tried=(tricks.BOUND,)):
        ctl, r = self.dog()
        ctl._room = lambda: 2.5
        ctl.mood = Mock(wraps=ctl.mood)
        ctl.mood.name = "calm"
        ctl.mood.level = level
        ctl.trick_set.save(gaits=True, tried=list(tried))
        self.go(ctl, 1.)
        ctl.auto = True
        return ctl, r

    def test_by_excitement(self):
        everything = list(tricks.GROUPS["gaits"])
        for level, tried, on in ((.2, everything, None), (.5, everything, "classic"), (.75, everything, "bound"), (.95, everything, "jump"), (.95, [tricks.BOUND], "bound"), (.5, [tricks.BOUND], None)):
            ctl, r = self.lively(level, tried)
            self.go(ctl, 12.)
            self.assertEqual(self.names()[:1], [on] if on else [], (level, tried))

    def test_back_to_normal(self):
        def state(c, r):
            c.api("/api/joy", {"vx": .5})
        cases = {"calm": lambda c, r: setattr(c.mood, "level", .5), "battery": lambda c, r: setattr(r, "battery", 49), "warm": lambda c, r: r.heats.__setitem__(1, 49),
                 "person": lambda c, r: setattr(self, "persons", [(0., 1.9, 0)]), "room": lambda c, r: setattr(c, "_room", lambda: 1.9), "charger": lambda c, r: setattr(c.pad, "pose", (r.x + 1., r.y, 0.)),
                 "card": lambda c, r: setattr(c, "disp", Mock(status=lambda: {"phase": "wait"})), "joystick": state, "remote": lambda c, r: setattr(r, "remote", True),
                 "camera": lambda c, r: setattr(self, "cam_age", 2.), "lidar": lambda c, r: setattr(r, "lidar_points_base", lambda **k: None), "home": lambda c, r: c._go_home(),
                 "too fast": lambda c, r: setattr(r, "velocity", lambda: (1.2, 0., 0.)), "switch": lambda c, r: c.api("/api/tricks", {"gaits": False}), "auto": lambda c, r: c.api("/api/auto", {"on": False})}
        for name, how in cases.items():
            ctl, r = self.lively()
            self.go(ctl, 15., lambda: ctl.gait.now)
            self.assertEqual((ctl.gait.now, self.names()), (tricks.BOUND, ["bound"]), name)
            self.go(ctl, .5)
            r.move = Mock(side_effect=r.move)
            how(ctl, r)
            self.go(ctl, .2)
            self.assertIsNone(ctl.gait.now, name)
            if name not in ("home", "auto"):                             # those two stop him: robot_io.stop() ends every mode, see PartsTest
                self.assertIn("bound_off", self.names(), name)
            if name == "calm":
                r.move.reset_mock()
                self.go(ctl, .6)
                r.move.assert_not_called()                               # a moment to change
                self.go(ctl, 9.)
                r.move.assert_called()

    def test_stop(self):
        ctl, r = self.lively()
        self.go(ctl, 15., lambda: ctl.gait.now)
        n = []
        r.stop = lambda: n.append(1)
        ctl.api("/api/stop", {})
        self.assertEqual((n, ctl.gait.now), ([1], None))
        self.go(ctl, 5.)
        self.assertEqual(self.names().count("bound"), 1)

    def test_every_speed_is_checked(self):
        ctl, r = self.lively()
        seen, real = [], wander.check_cmd

        def check(*a, **k):
            seen.append(real(*a, **k)[0])
            return real(*a, **k)
        move = r.move

        def moving(*c):
            self.assertIn(tuple(c), [tuple(q) for q in seen[-1:]])
            return move(*c)
        r.move = moving
        with patch.object(wander, "check_cmd", check):
            self.go(ctl, 25.)
        self.assertEqual(self.names()[:1], ["bound"])

    def test_try_walks_a_few_steps(self):
        ctl, r = self.dog()
        ctl._room = lambda: 2.5
        self.go(ctl, 1.)
        x = r.x, r.y
        with patch.object(tricks, "way_ahead", Mock(return_value=True)):
            self.assertTrue(ctl.api("/api/tricks", {"try": "jump"})["ok"])
            self.go(ctl, 15.)
        self.assertEqual((self.names(), ctl.trick_note, ctl.trick_set.tried), (["jump", "jump_off", "balancestand"], "Went well", [tricks.JUMP]))
        d = math.hypot(r.x - x[0], r.y - x[1])
        self.assertTrue(.4 < d < 1.6, d)              # check_cmd slows him down in the small room


class SitTest(TrickBase):
    def meeting(self, answer="unclear", dist=1.3, on=True):
        ctl, r = self.dog()
        ctl.trick_set.save(sit=on)
        ctl._paw_free = lambda *a: False
        ctl.faces = Mock()
        ctl.faces.book.people = {}
        ctl.faces.answer.side_effect = lambda: self.answer
        ctl.faces.like = None
        self.answer, self.persons = answer, [(0., dist, 0)]
        self.go(ctl, .5)
        ctl.auto = True
        return ctl, r

    def test_sits_looks_and_gets_up(self):
        ctl, r = self.meeting()
        self.go(ctl, 10., lambda: self.did)
        t0 = self.clock.t
        self.go(ctl, 3.)
        self.assertEqual((self.names(), ctl.state), (["sitdown"], "GREET"))
        self.go(ctl, 3.)
        self.assertGreaterEqual(ctl.faces.ask.call_count, 3)
        r.move = Mock()
        self.go(ctl, 10., lambda: ctl.sit is None)
        self.assertEqual(self.names(), ["sitdown", "situp", "balancestand"])
        self.assertLessEqual(self.did[1][0] - t0, 8.1)
        r.move.assert_not_called()
        self.go(ctl, 20., lambda: ctl.greet.phase == "done")             # the greeting goes on, and he sits only once
        self.assertEqual((ctl.greet.phase, len(self.did)), ("done", 3))

    def test_up_as_soon_as_he_knows(self):
        ctl, r = self.meeting()
        self.go(ctl, 10., lambda: self.did)
        self.answer = ("known", "Leyla")
        self.go(ctl, 2.3)
        self.assertEqual(self.names(), ["sitdown", "situp"])
        self.go(ctl, 8.)
        self.assertEqual(ctl.greet.name, "Leyla")

    def test_not_for_everybody(self):
        for name, kw in (("off", dict(on=False)), ("far", dict(dist=2.2)), ("near", dict(dist=.7)), ("known", dict(answer=("known", "Leyla"))), ("new", dict(answer="new"))):
            ctl, r = self.meeting(**kw)
            self.go(ctl, 12.)
            self.assertNotIn("sitdown", self.names(), name)
        ctl, r = self.meeting()
        self.persons = [(0., 1.3, 0), (.4, 1.6, 0)]
        self.go(ctl, 12.)
        self.assertNotIn("sitdown", self.names())

    def test_too_close(self):
        ctl, r = self.meeting()
        self.go(ctl, 10., lambda: self.did)
        self.persons = [(0., .45, 0)]
        self.go(ctl, .2)
        self.assertEqual(self.names(), ["sitdown", "situp"])

    def test_stop_and_remote(self):
        for how in ("stop", "remote"):
            ctl, r = self.meeting()
            self.go(ctl, 10., lambda: self.did)
            self.go(ctl, 1.)
            if how == "stop":
                ctl.api("/api/stop", {})
            else:
                r.remote = True
            self.go(ctl, 12.)
            self.assertEqual((self.names(), ctl.sit, ctl.sat), (["sitdown"], None, True), how)         # no motion after that
            self.persons = []
            if how == "stop":
                self.assertFalse(ctl.api("/api/action", {"name": "hello"})["ok"])
                self.assertFalse(ctl.api("/api/party", {"on": True})["ok"])
                self.assertFalse(ctl.api("/api/gesture", {"name": "nod"})["ok"])
                ctl.api("/api/auto", {"on": True})
            else:
                r.remote = False
            r.move = Mock(side_effect=r.move)
            self.go(ctl, 2.5)
            self.assertEqual(self.names(), ["sitdown", "situp"], how)
            r.move.assert_not_called()
            self.go(ctl, 1.)
            self.assertEqual(self.names(), ["sitdown", "situp", "balancestand"], how)
            self.assertFalse(ctl.sat)

    def test_lying_low_while_he_sits_is_no_nap(self):
        ctl, r = self.meeting()
        self.go(ctl, 10., lambda: self.did)
        r.state.body_height = .15                                        # nobody knows what he reports while sitting
        self.go(ctl, 3.)
        self.assertEqual((self.names(), ctl.state, ctl.rest), (["sitdown"], "GREET", None))


def robot():
    """robot_io.RobotIO without the SDK: io.sport is a Mock."""
    names = ["unitree_sdk2py" + n for n in ("", ".core", ".core.channel", ".go2", ".go2.sport", ".go2.sport.sport_client", ".idl", ".idl.sensor_msgs",
             ".idl.sensor_msgs.msg", ".idl.sensor_msgs.msg.dds_", ".idl.unitree_go", ".idl.unitree_go.msg", ".idl.unitree_go.msg.dds_",
             ".idl.geometry_msgs", ".idl.geometry_msgs.msg", ".idl.geometry_msgs.msg.dds_", ".comm", ".comm.motion_switcher", ".comm.motion_switcher.motion_switcher_client")]
    with patch.dict(sys.modules, {**{n: MagicMock() for n in names}, "robot_io": None}):
        del sys.modules["robot_io"]
        robot_io = importlib.import_module("robot_io")
    io = object.__new__(robot_io.RobotIO)
    io.sport, io.lock, io._refused = Mock(), threading.Lock(), []
    for f in ("WalkUpright", "HandStand", "StopMove", "CrossStep", "FreeBound", "FreeJump", "ClassicWalk", "FrontPounce", "Dance2"):
        getattr(io.sport, f).return_value = 0
    return io


class PartsTest(unittest.TestCase):
    def test_tilt(self):
        self.assertAlmostEqual(tricks.tilt((0, 0, 3))[0], 0)
        whole, side = tricks.tilt((0, -1.5, 0))
        self.assertTrue(abs(whole - 1.5) < 1e-6 and side < 1e-6)
        self.assertLess(tricks.tilt((1.2, -1.55, -1.2))[1], .1)          # straight up roll says nothing
        self.assertAlmostEqual(tricks.tilt((.6, 0, 0))[1], .6)
        self.assertAlmostEqual(tricks.tilt((math.pi, 0, 0))[0], math.pi)

    def test_too_near(self):
        def near(x, z, n=5):
            return tricks.too_near(np.array([[x, .02 * k, z] for k in range(n)], np.float32), -.32, 1.5, .4, .2)
        self.assertTrue(near(1.4, .9 - .32))                             # a table top at 90 cm: under it he can walk, stand up he can not
        self.assertFalse(near(1.6, .5))
        self.assertFalse(near(1.2, -.32))                                # the floor
        self.assertFalse(near(1.2, 1.3))                                 # a lamp
        self.assertFalse(near(1.2, .3, 2))                               # noise
        self.assertFalse(near(.2, .1))                                   # himself
        self.assertFalse(tricks.too_near(None, -.32, 1.5, .4, .2))

    def test_crowded(self):
        self.assertTrue(tricks.crowded(np.array([[1., 0], [1., .1], [1., .2]]), 1.5))
        self.assertFalse(tricks.crowded(np.array([[1., 0], [1., .1], [2., .2]]), 1.5))
        self.assertFalse(tricks.crowded(np.zeros((0, 2)), 1.5))

    def test_seen_part(self):
        v = SimpleNamespace(known_at=lambda x, y: x > 0)
        self.assertAlmostEqual(tricks.seen_part(v, 0., 0., 1.5), .5, delta=.05)

    def test_switches_are_kept(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "tricks.json")
            s = tricks.Switches(p)
            self.assertEqual((s.on, s.legs, s.tried), (False, False, []))
            s.save(on=True, legs=True)
            self.assertFalse(s.legs)                                     # not without a try
            s.save(tried=[tricks.REAR], legs=True)
            t = tricks.Switches(p)
            self.assertEqual((t.on, t.legs, t.tried), (True, True, [tricks.REAR]))
            for bad in ("", "[]", '{"on": 1, "legs": true, "tried": 5}', '{"legs": true, "on": true, "tried": ["x"]}'):
                with open(p, "w") as f:
                    f.write(bad)
                t = tricks.Switches(p)
                self.assertEqual((t.legs, t.tried), (False, []), bad)

    def test_every_stop_ends_the_stand(self):
        for name, call in (("upright", "WalkUpright"), ("handstand", "HandStand")):
            io = robot()
            fn = getattr(io.sport, call)
            io.stop()
            fn.assert_not_called()
            self.assertEqual(io.action(name), 0)
            fn.side_effect = [3203, 0]                                   # the first "off" is refused
            for _ in range(3):
                io.stop()
            self.assertEqual([c[0][0] for c in fn.call_args_list], [True, False, False])

    def test_every_stop_ends_a_gait(self):
        for name, call in (("classic", "ClassicWalk"), ("bound", "FreeBound"), ("jump", "FreeJump")):
            io = robot()
            fn = getattr(io.sport, call)
            io.action(name)
            fn.side_effect = [3203, 0]
            for _ in range(3):
                io.stop()
            self.assertEqual([c[0][0] for c in fn.call_args_list], [True, False, False], name)
        io.action("bound")
        io.action("upright")                                             # never two at once
        self.assertEqual(([c[0][0] for c in io.sport.FreeBound.call_args_list], io.mode_on), ([True, False], "upright"))
        self.assertEqual((io.action("dance2"), io.action("pounce")), (0, 0))
        io.sport.Dance2.assert_called_once_with()
        io.sport.FrontPounce.assert_called_once_with()

    def arms(self, *elbows_wrists):
        """(elbow, wrist) of the left and the right side of the picture, from the shoulder on, in shoulder widths, outwards and down."""
        k = np.zeros((17, 3))
        k[:, 2] = .9
        k[0, :2] = 320, 200
        for side, i, (e, w) in ((-1, 1, elbows_wrists[0]), (1, 0, elbows_wrists[1])):
            k[5 + i, :2] = 320 + side * 30, 250
            k[7 + i, :2] = 320 + side * (30 + 60 * e[0]), 250 + 60 * e[1]
            k[9 + i, :2] = 320 + side * (30 + 60 * w[0]), 250 + 60 * w[1]
        return gestures.read({"kp": k}, 1.)

    def test_two_open_hands(self):
        forward, aside = ((.15, .8), (.25, .75)), ((.6, .3), (1.2, .4))
        hanging, hips, crossed, phone, up = ((.1, .9), (.05, 1.6)), ((.5, .8), (.0, 1.2)), ((.1, .8), (-.8, .7)), ((.1, .8), (-.4, .6)), ((.4, -.5), (.4, -1.2))
        for name, a, b, want in (("forward", forward, forward, True), ("aside", aside, aside, True), ("both ways", forward, aside, True), ("hanging", hanging, hanging, False),
                                 ("one", forward, hanging, False), ("hips", hips, hips, False), ("crossed", crossed, crossed, False), ("phone", phone, phone, False), ("up", up, up, False), ("one up", forward, up, False)):
            self.assertEqual(self.arms(a, b)["open"], want, name)

    def test_held_for_a_second(self):
        o = gestures.Open()
        def look(t, **kw):
            return o.look(t, dict(dict(t=t, left=False, right=False, open=True), **kw))
        self.assertFalse(look(0.) or look(.4) or look(.8))
        self.assertTrue(look(1.))
        self.assertTrue(look(1.2, open=False))                           # one odd picture
        self.assertFalse(look(1.4, left=True))                           # up: a greeting
        self.assertFalse(look(1.6) or look(2.) or o.look(2.7, None) or look(2.9))

    def test_way_ahead(self):
        view = SimpleNamespace(dist_at=lambda x, y: np.full(np.shape(x), 1.), known_at=lambda x, y: np.ones(np.shape(x), bool))
        def free(x=9., y=0., z=.2, n=5):
            return tricks.way_ahead(view, (0., 0., 0.), np.array([[x, y, z]] * n, np.float32), -.32, .4)
        self.assertTrue(free())
        self.assertFalse(free(2.8) or free(1., .4))
        self.assertTrue(free(3.) and free(1., .6) and free(2., z=-.32))
        view.known_at = lambda x, y: x < 1.
        self.assertFalse(free())
        view.known_at, view.dist_at = lambda x, y: np.ones(np.shape(x), bool), lambda x, y: np.where(x > 2., 0., 1.)
        self.assertFalse(free())

    def test_it_ends_also_when_the_program_hangs(self):
        io = robot()
        io.LEGS_MAX_S = .1
        io.action("handstand")
        real_sleep(.4)
        self.assertEqual([c[0][0] for c in io.sport.HandStand.call_args_list], [True, False])

    def test_an_sdk_without_it(self):
        io = robot()
        del io.sport.WalkUpright
        self.assertEqual(io.action("upright"), -1)
        self.assertIsNone(io.mode_on)


if __name__ == "__main__":
    unittest.main()
