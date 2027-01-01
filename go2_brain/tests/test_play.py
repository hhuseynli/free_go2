"""Games with a visitor: the arms out of body points, copy me, and everything that ends a game. No network, no robot."""
import json
import math
import os
import random
import tempfile
import unittest
from unittest.mock import Mock

import numpy as np

import gestures
import greet
import play
from tests.test_neo import Base

DOWN, UP = "down", "up"


def body(left="down", right="down", x=320., size=60., noise=0., rnd=random, mirror=False, swing=0.):
    """Body points of somebody who faces Neo. left, right: the arms on Neo's left and right side of the picture."""
    k = np.zeros((17, 3))
    k[:, 2] = .9
    k[0, :2] = x, 200.
    for side, arm in ((-1, left), (1, right)):
        i = (0 if side > 0 else 1) ^ mirror                         # the person's own left arm is on the right in the picture
        sx, sy = x + side * size / 2, 250.
        k[5 + i, :2] = sx, sy
        if arm == "up":
            k[7 + i, :2], k[9 + i, :2] = (sx + side * .4 * size, sy - .5 * size), (sx + side * .4 * size + swing * size, sy - 1.2 * size)
        else:
            k[7 + i, :2], k[9 + i, :2] = (sx + side * .1 * size, sy + .9 * size), (sx, sy + 1.6 * size)
    k[:, :2] += [[rnd.gauss(0, noise * size) for _ in range(2)] for _ in range(17)]
    return {"kp": k, "box": np.array([x - size, 170., x + size, 480.])}


ARMS = {None: (DOWN, DOWN), "left": (UP, DOWN), "right": (DOWN, UP), "up": (UP, UP)}


class ArmsTest(unittest.TestCase):
    def test_sides_are_those_of_a_mirror(self):
        rnd = random.Random(1)
        for want, (a, b) in ARMS.items():
            for mirror in (False, True):                            # seen from behind the detector swaps left and right
                for size in (12., 60., 200.):
                    self.assertEqual(gestures.sign(gestures.read(body(a, b, size=size, noise=.03, rnd=rnd, mirror=mirror), 0.)), want)

    def test_nothing_to_see(self):
        p = body(UP, UP)
        p["kp"][5:7, 2] = .1
        self.assertIsNone(gestures.read(p, 0.))                     # only a head: ask the other camera
        p = body(UP, UP)
        p["kp"][9:11, 2] = .1
        self.assertIsNone(gestures.sign(gestures.read(p, 0.)))
        self.assertIsNone(gestures.read(body(UP, UP, size=4.), 0.))

    def test_a_camera_that_sees_no_hand_does_not_cancel_the_other(self):
        up, down, none = gestures.read(body("up"), 1.), gestures.read(body(), 1.), None
        self.assertIs(gestures.join(down, up), up)                  # the upper camera sees shoulders, the hand is out of its picture
        self.assertIs(gestures.join(up, down), up)
        self.assertIs(gestures.join(none, down), down)
        self.assertIs(gestures.join(down, none), down)

    def test_a_sign_is_held(self):
        s, t = gestures.Signs(), 0.
        see = lambda a, t: gestures.read(body(*ARMS[a]), t)  # noqa: E731
        self.assertIsNone(s.look(0., see("left", 0.)))
        self.assertIsNone(s.look(.1, see(None, .1)))                # one odd picture
        for k in range(2, 6):
            now = s.look(k / 10., see("left", k / 10.))
        self.assertEqual(now, "left")
        self.assertEqual(s.look(.6, None), "left")
        self.assertIsNone(s.look(2., None))


class WaveTest(unittest.TestCase):
    def seen(self, x, fps, secs=2.5, noise=.03, phase=0., seed=1):
        """x(t): where the raised hand is, in shoulder widths. -> when it was called a wave, or None"""
        w, rnd, t = gestures.Wave(), random.Random(seed), phase
        while t < secs:
            v = x(t)
            if w.look(t, gestures.read(body("down" if v is None else "up", swing=v or 0., noise=noise, rnd=rnd), t)):
                return t
            t += 1 / fps
        return None

    def test_waving_is_seen_soon(self):
        for hz in (.8, 1.2, 1.7):
            for fps in (4, 5, 10):                                  # the front camera makes 4 pictures a second
                hit = [self.seen(lambda t: .4 * math.sin(2 * math.pi * hz * t), fps, 4., phase=k / 37., seed=k) for k in range(20)]
                self.assertGreaterEqual(sum(h is not None for h in hit), 18, (hz, fps))

    def test_a_hand_that_goes_up_and_stays_is_no_wave(self):
        for fps in (4, 10):
            for k in range(40):
                self.assertIsNone(self.seen(lambda t: None if t < .5 else min(.5, t - .5) - .3, fps, 6., noise=.05, seed=k))

    def test_maybe_ends(self):
        w = gestures.Wave()
        for t in range(3):
            w.look(t / 5, gestures.read(body("up", swing=t * .3), t / 5))
        self.assertTrue(w.maybe(.4) and w.maybe(1.1) and not w.maybe(1.4))


class PlayBase(Base):
    def visitor(self, dist=1.4, sounds=(), **kw):
        """Somebody in front of him. self.arms: what this person does; self.there; self.dist. He sees them five times a second."""
        ctl, r = self.world((0., 0., 0.))
        ctl.args.__dict__.update(dict(greet=True), **kw)
        r.body = Mock(return_value=0)
        r.temps = lambda: [40] * 12
        ctl.audio.status.return_value = {"names": ["bark_1", "yes_1", "no_1", "happy_1", "happy_2"] + list(sounds)}
        ctl.play_set.on = True
        cam = ctl.cam = Mock()
        cam.status.return_value = None
        cam.cam.pitch_deg.return_value = -45.
        self.arms, self.there, self.dist, self.angle = None, True, dist, 0.
        self.rnd = random.Random(3)

        def latest():
            t = math.floor(self.clock.t * 5) / 5
            arms, swing = self.arms(t) if callable(self.arms) else (self.arms, 0.)
            a, b = ARMS[arms]
            up = (a == UP) + (b == UP)
            me = (self.angle, self.dist)
            blind = bool(r.body.call_args) and r.body.call_args[0][1] <= greet.LOOK_UP      # nose up the camera sees only the ceiling
            return dict(near=me if self.there else None, persons=[me + (up,)] if self.there else [], pts=None, obs_xy=np.zeros((0, 2)), people=int(self.there), search=None,
                        ang=None, dist=None, msg="", hands=gestures.read(body(a, b, noise=.03, rnd=self.rnd, swing=swing), t) if self.there and not blind else None), 0.
        cam.latest = latest
        ctl._room, ctl._beside = lambda: 1.5, lambda: 1.2
        ctl.auto = True
        return ctl, r

    def playing(self, **kw):
        ctl, r = self.visitor(**kw)
        self.go(ctl, 1.)
        ctl.greet = None
        ctl.spot.met(self.clock.t)
        ctl._level()
        self.assertTrue(ctl._play_start((0., self.dist), self.clock.t))
        self.go(ctl, 2.8)
        r.body.reset_mock()
        return ctl, r

    def poses(self, r):
        return [c[0] for c in r.body.call_args_list]


class CopyTest(PlayBase):
    def test_after_the_greeting_he_plays(self):
        ctl, r = self.visitor()
        self.go(ctl, 30, lambda: ctl.state == "PLAY")
        self.assertEqual(ctl.state, "PLAY")
        x, y = r.x, r.y
        r.body.reset_mock()
        self.go(ctl, 30, lambda: ctl.state != "PLAY")
        self.assertEqual(self.poses(r)[-1], (0., 0., 0.))
        self.assertLess(math.hypot(r.x - x, r.y - y), .05)          # he stayed on the spot
        self.assertLess(self.clock.t - ctl.play.began, 14)          # nobody played: not for long
        self.go(ctl, 8)
        self.assertIn(ctl.state, ("WANDER", "LIFE"))
        self.assertGreater(math.hypot(r.x - x, r.y - y), .2)        # and he walks again

    def test_he_does_what_the_person_does(self):
        ctl, r = self.playing()
        for sign, ok in (("left", lambda q: q[0] < -.15), ("right", lambda q: q[0] > .1), ("up", lambda q: q[1] == greet.LOOK_UP and q[0] == 0)):
            r.body.reset_mock()
            self.arms = sign
            self.go(ctl, .8)
            self.assertTrue(self.poses(r) and ok(self.poses(r)[-1]), (sign, self.poses(r)))
            self.arms = None
            self.go(ctl, 1.8)
            self.assertLess(max(map(abs, self.poses(r)[-1])), .06)

    def test_no_pose_is_long_and_a_hand_that_stays_up_counts_once(self):
        ctl, r = self.playing()
        self.arms = "right"
        self.go(ctl, 7)
        leans = [q for q in self.poses(r) if abs(q[0]) > .1]
        self.assertEqual(len(leans), 1)
        self.assertLess(max(map(abs, self.poses(r)[-1])), .06)

    def test_both_hands_that_stay_up_count_once_too(self):
        ctl, r = self.playing()
        self.arms = "up"
        self.go(ctl, 8)
        self.assertEqual(len([q for q in self.poses(r) if q[1] < -.2]), 1)

    def test_not_twice_the_same(self):
        ctl, r = self.playing()
        seen = []
        for _ in range(2):
            self.arms = "left"
            self.go(ctl, 1.)
            seen.append(self.poses(r)[-1])
            self.arms = None
            self.go(ctl, 1.8)
        self.assertNotEqual(*seen)

    def test_he_looks_after_the_person(self):
        ctl, r = self.playing()
        self.angle = .15
        self.go(ctl, .6)
        self.assertAlmostEqual(self.poses(r)[-1][2], .15)
        self.angle = 0.                                              # the camera turned with him
        self.go(ctl, 3)
        self.assertAlmostEqual(self.poses(r)[-1][2], .15)

    def test_never_leans_far_and_ends_in_time(self):
        ctl, r = self.playing()
        rnd = random.Random(5)
        t0 = self.clock.t
        while ctl.state == "PLAY":
            self.arms = rnd.choice(list(ARMS))
            self.angle = rnd.uniform(-.3, .3)
            self.go(ctl, rnd.uniform(.3, 3.))
        self.assertLess(self.clock.t - t0, play.Play.MAX_S + 6)
        for roll, pitch, yaw in self.poses(r):
            self.assertTrue(abs(roll) <= .25 and roll <= .19 and -.3 <= pitch <= .05 and abs(yaw) <= .36, (roll, pitch, yaw))
        self.assertEqual(self.poses(r)[-1], (0., 0., 0.))


class PawTest(PlayBase):
    def wave(self, t):
        return "left", .45 * math.sin(2 * math.pi * 1.1 * t)

    def test_waves_back_then_greets_who_is_new(self):
        n = 0
        for k in range(10):                                         # wherever in the wave he looks first
            ctl, r = self.visitor(dist=2.)
            self.arms = lambda t: self.wave(t + k / 11.)
            self.go(ctl, 6, lambda: ctl.state in ("PLAY", "GREET"))
            n += ctl.state == "PLAY"                                # not taken for somebody who asks for a card
        self.assertGreaterEqual(n, 9)
        self.arms = None
        self.go(ctl, 10, lambda: ctl.state == "GREET")
        self.assertEqual((r.actions, ctl.state), (["hello"], "GREET"))

    def test_a_raised_hand_still_gets_a_card_soon(self):
        ctl, r = self.visitor(dist=3.2)
        t0 = self.clock.t
        self.arms = lambda t: ("left", min(.5, t - t0) - .3)
        self.go(ctl, 6, lambda: ctl.state == "GREET")
        self.assertEqual((ctl.state, ctl.greet.why), ("GREET", "hand"))
        self.assertLess(self.clock.t - t0, 2.)

    def test_from_far_and_not_all_the_time(self):
        ctl, r = self.visitor(dist=3.5)
        self.arms = self.wave
        self.go(ctl, 20)
        self.assertEqual(r.actions, ["hello"])
        self.assertGreater(r.odo, .3)

    def test_no_second_wave_for_who_was_just_greeted(self):
        ctl, r = self.visitor(dist=2.)
        ctl.spot.met(self.clock.t)
        ctl.paw_rest = self.clock.t + play.PAW_REST_S               # the greeting lifts the paw too and sets this
        ctl.play_rest = self.clock.t + play.REST_S
        self.go(ctl, 11)
        self.arms = self.wave
        for _ in range(140):
            self.go(ctl, .1)
            self.assertNotEqual(ctl.state, "GREET")
        self.assertEqual(r.actions, [])
        self.assertTrue(r.body.called)                               # he wiggles

    def test_in_the_game(self):
        ctl, r = self.playing()
        self.arms = self.wave
        self.go(ctl, 4)
        self.assertEqual(r.actions, ["hello"])
        self.go(ctl, 14)
        self.assertEqual(r.actions, ["hello"])                      # the second time he wiggles
        self.assertEqual(ctl.state, "PLAY")

    def test_nobody_in_front_of_the_paw(self):
        for dist, room in ((.8, 1.5), (1.4, .7)):
            ctl, r = self.playing(dist=dist)
            ctl._room = lambda: room
            self.arms = self.wave
            self.go(ctl, 5)
            self.assertEqual(r.actions, [])
            self.assertGreater(r.body.call_count, 3)                 # he wiggles

    def test_interrupted_with_the_paw_up(self):
        for how, state in (("stop", "STOPPED"), ("joy", "MANUAL"), ("remote", "REMOTE"), ("name", "ACTION")):
            ctl, r = self.playing()
            self.arms = self.wave
            self.go(ctl, 6, lambda: r.actions)
            self.arms = None
            self.go(ctl, .5)
            if how == "stop":
                ctl.api("/api/stop", {})
            elif how == "joy":
                ctl.api("/api/joy", {"vx": .5})
            elif how == "remote":
                r.remote = True
            else:
                ctl.api("/api/voice", {"text": "Neo"})
            self.go(ctl, .2)
            self.assertEqual((ctl.state, ctl.play.active()), (state, False))

    def test_refused(self):
        ctl, r = self.playing()
        r.action = Mock(return_value=3203)
        self.arms = self.wave
        self.go(ctl, 4)
        self.assertEqual(ctl.state, "PLAY")
        self.assertGreaterEqual(self.clock.t, ctl.play.until - 1.)


class SaysTest(PlayBase):
    def says(self, **kw):
        """Three poses copied: now it is the other way round."""
        ctl, r = self.playing(**kw)
        for a in ("left", "right", "up"):
            self.arms = a
            self.go(ctl, .9)
            self.arms = None
            self.go(ctl, 1.8, lambda: ctl.play.phase == "says")
        self.go(ctl, 2, lambda: ctl.play.phase == "says")
        self.assertEqual(ctl.play.phase, "says")
        return ctl, r

    def player(self, ctl, wrong=()):
        """Somebody who watches and then repeats it. wrong: rounds with a mistake."""
        pl, tries = ctl.play, 0
        while ctl.state == "PLAY" and pl.phase == "says":
            self.go(ctl, 40, lambda: pl.act_t is not None or pl.phase != "says")
            seq, tries = list(pl.seq), tries + 1
            for s in seq:
                if pl.phase != "says" or pl.seq != seq:
                    break
                self.go(ctl, .7)
                self.arms = next(q for q in ("left", "right") if q != s) if tries in wrong else s
                self.go(ctl, 1.3)
                self.arms = None
                self.go(ctl, .5)

    def test_the_visitor_wins(self):
        ctl, r = self.says(sounds=["play_turn_1", "play_win_1"])
        t0 = self.clock.t
        self.player(ctl)
        self.assertEqual((ctl.play.why, ctl.play.rounds), ("the visitor won", 3))
        self.go(ctl, 6, lambda: ctl.state != "PLAY")
        said = [c[0][0] for c in ctl.audio.play.call_args_list]
        self.assertIn("play_turn_1", said)
        self.assertEqual(said[-1], "play_win_1")
        self.assertLess(self.clock.t - t0, 50)
        self.assertEqual(self.poses(r)[-1], (0., 0., 0.))

    def test_what_he_shows_is_what_he_waits_for(self):
        ctl, r = self.says()
        pl = ctl.play
        for _ in range(20):
            pl.length = 3
            pl._show(self.clock.t)
            self.assertTrue(all(a != b for a, b in zip(pl.seq, pl.seq[1:])))
            shown = [w for k, w, _ in pl.q if k == "body"][1::2]
            back = ["left" if q[0] < -.1 else "right" if q[0] > .1 else "up" for q in shown]
            self.assertEqual(back, pl.seq)

    def test_one_mistake_is_nothing_two_end_it(self):
        ctl, r = self.says()
        self.player(ctl, wrong=(2,))
        self.assertEqual((ctl.play.why, ctl.play.misses), ("the visitor won", 1))
        ctl, r = self.says()
        self.player(ctl, wrong=(1, 2))
        self.assertEqual(ctl.play.why, "two mistakes")
        self.go(ctl, 6, lambda: ctl.state != "PLAY")
        self.assertNotIn("no_1", [c[0][0] for c in ctl.audio.play.call_args_list])       # never as if he could not do it

    def test_both_hands_one_after_the_other(self):
        ctl, r = self.says()
        pl = ctl.play
        self.go(ctl, 10, lambda: pl.act_t is not None)
        pl.seq = ["up"]
        self.go(ctl, .7)
        self.arms = "left"
        self.go(ctl, .5)
        self.arms = "up"
        self.go(ctl, .8)
        self.assertEqual((pl.misses, pl.rounds), (0, 1))

    def test_no_answer(self):
        ctl, r = self.says()
        self.go(ctl, 30, lambda: ctl.state != "PLAY")
        self.assertEqual(ctl.play.why, "no answer")
        self.assertEqual(self.poses(r)[-1], (0., 0., 0.))


class EndTest(PlayBase):
    def test_everything_ends_it(self):
        for how, state in (("stop", "STOPPED"), ("remote", "REMOTE"), ("joy", "MANUAL"), ("switch", None), ("warm", None), ("battery", None), ("room", None), ("name", "WAITING"),
                           ("blind", None)):
            ctl, r = self.playing()
            self.arms = "left"
            self.go(ctl, 1.)
            self.assertLess(self.poses(r)[-1][0], -.15)
            n = r.body.call_count
            if how == "stop":
                ctl.api("/api/stop", {})
            elif how == "remote":
                r.remote = True
            elif how == "joy":
                ctl.api("/api/joy", {"vx": .5})
            elif how == "switch":
                ctl.api("/api/play", {"on": False})
            elif how == "warm":
                ctl.heat.state = "warm"
                ctl.heat.update = lambda *a: None
            elif how == "battery":
                r.battery = play.MIN_SOC - 1
            elif how == "room":
                ctl._beside = lambda: .1
            elif how == "name":
                ctl.api("/api/voice", {"text": "Neo"})
            elif how == "blind":
                r.temps = lambda: None
            self.go(ctl, .2)
            self.assertFalse(ctl.play.active(), how)
            if state:
                self.assertEqual(ctl.state, state)
            if how == "remote":
                self.assertEqual(r.body.call_count, n)              # nothing is sent while the remote is in use
            else:
                self.assertIn((0., 0., 0.), self.poses(r)[n - 1:], how)          # called by his name he tilts his head after that
            self.assertFalse(ctl._play_start((0., 1.4), self.clock.t))

    def test_somebody_goes_away_or_comes_close(self):
        for far in (True, False):
            ctl, r = self.playing()
            if far:
                self.there = False
            else:
                self.dist = .4
            self.go(ctl, 7, lambda: ctl.state != "PLAY")
            self.assertNotEqual(ctl.state, "PLAY")
            self.assertEqual(self.poses(r)[-1], (0., 0., 0.))

    def test_room_is_measured_from_his_body(self):
        """A visitor's legs 0.6 m in front of his middle, or a chair 0.45 m beside it, refused every game; his feet do not move in one."""
        import gridnav
        ctl, r = self.visitor()
        del ctl._beside
        for dx, dy, ok in ((.62, 0., True), (0., .45, True), (-.70, 0., True), (.45, 0., False), (0., .30, False), (.2, -.30, False), (-.48, 0., False)):
            for turned in (0., 1.):
                occ = np.zeros((120, 120), bool)
                x, y = dx * math.cos(turned) - dy * math.sin(turned), dx * math.sin(turned) + dy * math.cos(turned)
                occ[int((x + 3.) / gridnav.RES), int((y + 3.) / gridnav.RES)] = True
                ctl.view, ctl.pose = gridnav.LocalView(-3., -3., occ, ~occ), (0., 0., turned) + tuple(ctl.pose[3:])
                self.assertEqual(ctl._beside() >= play.START_ROOM, ok, (dx, dy, turned, ctl._beside()))
        ctl.view = None
        self.assertEqual(ctl._beside(), 0.)

    def test_when_he_does_not_begin(self):
        ctl, r = self.visitor()
        self.go(ctl, .5)
        ok = lambda who=(0., 1.4): ctl._play_start(who, self.clock.t)  # noqa: E731
        for who in (None, (0., None), (0., .5), (0., 3.), (.8, 1.4)):
            self.assertFalse(ok(who))
        pad = ctl.pad.pose
        ctl.pad.pose = (ctl.pose[0] + 1., ctl.pose[1], 0.)
        self.assertFalse(ok())
        ctl.pad.pose = pad
        ctl._beside = lambda: .18
        self.assertFalse(ok())
        ctl._beside = lambda: 1.2
        r.temps = lambda: [40, 50] + [40] * 10                       # the front right thigh is nearly warm
        self.go(ctl, .1)
        self.assertFalse(ok())
        r.temps = lambda: [40] * 12
        self.go(ctl, .1)
        ctl.play_set.on = False
        self.assertFalse(ok())
        ctl.play_set.on = True
        self.assertTrue(ok())

    def test_a_rest_after_each_game(self):
        ctl, r = self.playing()
        ctl._play_end(self.clock.t, "test")
        self.assertFalse(ctl._play_start((0., 1.4), self.clock.t + play.REST_S - 1))
        self.assertTrue(ctl._play_start((0., 1.4), self.clock.t + play.REST_S + 1))


class CalledTest(PlayBase):
    def test_tilts_his_head_when_he_hears_his_name(self):
        tilts = []
        for auto in (True, False):
            ctl, r = self.visitor()
            self.there = False
            ctl.auto = auto
            self.go(ctl, 2.)
            for _ in range(2):
                r.body.reset_mock()
                ctl.api("/api/voice", {"text": "Neo"})
                self.go(ctl, 1.)
                self.assertEqual(r.body.call_count, 1)
                tilts.append(self.poses(r)[0][0])
                self.assertGreater(abs(tilts[-1]), .15)
                self.go(ctl, 3.)
                self.assertEqual([q for q in self.poses(r)][1:], [(0., 0., 0.)])          # level again, and only once per call
                self.go(ctl, 6.)
        self.assertLess(tilts[0] * tilts[1], 0)                      # to the other side the next time

    def test_a_command_finds_him_level(self):
        ctl, r = self.visitor()
        self.there, ctl.auto = False, False
        self.go(ctl, .5)
        done = []
        r.body = Mock(side_effect=lambda *q: done.append(q) or 0)
        act = r.action
        r.action = lambda n: done.append(n) or act(n)
        ctl.api("/api/voice", {"text": "Neo"})
        self.go(ctl, 1.)
        ctl.api("/api/voice", {"text": "stretch"})
        self.go(ctl, 1.)
        self.assertEqual(done[1:], [(0., 0., 0.), "stretch"])

    def test_remote_and_stop(self):
        for how in ("remote", "stop"):
            ctl, r = self.visitor()
            self.there = False
            self.go(ctl, 1.)
            ctl.api("/api/voice", {"text": "Neo"})
            self.go(ctl, 1.)
            n = r.body.call_count
            if how == "remote":
                r.remote = True
            else:
                ctl.api("/api/stop", {})
            self.go(ctl, 1.)
            self.assertEqual(r.body.call_count, n + (how == "stop"))
            self.assertIsNone(ctl.tilt_t)

    def test_lets_play(self):
        for auto in (True, False):                                   # also when he only stands there
            ctl, r = self.visitor()
            ctl.auto = auto
            ctl.spot.met(self.clock.t)
            self.go(ctl, .5)
            self.assertTrue(ctl.api("/api/voice", {"text": "Neo, gəl oynayaq"})["ok"])
            self.go(ctl, 1.)
            self.assertEqual(ctl.state, "PLAY")
            res = ctl.api("/api/voice", {"text": "Neo, stop"})
            self.go(ctl, .2)
            self.assertEqual(ctl.state, "STOPPED")
            self.assertFalse(ctl.api("/api/voice", {"text": "Neo, oyun"})["ok"])          # his legs rest first
            self.go(ctl, play.ASKED_REST_S)
            self.assertTrue(ctl.api("/api/voice", {"text": "Neo, oyun"})["ok"])

    def test_nobody_there_or_off(self):
        ctl, r = self.visitor()
        self.there = False
        self.go(ctl, .5)
        self.assertTrue(ctl.api("/api/voice", {"text": "Neo, let's play"})["ok"])
        self.go(ctl, 12)
        self.assertIsNone(ctl.play)
        self.assertIn(ctl.state, ("WANDER", "LIFE"))
        ctl.play_set.on = False
        self.assertFalse(ctl.api("/api/voice", {"text": "Neo, let's play"})["ok"])
        r.body.reset_mock()
        ctl.api("/api/voice", {"text": "Neo"})
        self.go(ctl, 2)
        r.body.assert_not_called()

    def test_not_twice_the_same_sound(self):
        ctl, r = self.visitor(sounds=["happy_3"])
        for _ in range(20):
            ctl._bark("happy")
        said = [c[0][0] for c in ctl.audio.play.call_args_list]
        self.assertTrue(all(a != b for a, b in zip(said, said[1:])))


class SwitchTest(PlayBase):
    def test_off_until_somebody_switches_it_on_and_kept(self):
        path = os.path.join(tempfile.mkdtemp(), "play.json")
        self.assertFalse(play.Switch(path).on)
        play.Switch(path).set(True)
        self.assertTrue(play.Switch(path).on)
        with open(path, "w") as f:
            json.dump([1], f)
        self.assertFalse(play.Switch(path).on)

    def test_app(self):
        ctl, r = self.visitor()
        for on in (False, True):
            ctl.api("/api/play", {"on": on})
            self.go(ctl, .1)
            self.assertIs(ctl.api("/api/status", {})["status"]["play"], on)

    def test_off_he_greets_as_before(self):
        ctl, r = self.visitor()
        ctl.play_set.on = False
        self.go(ctl, 30, lambda: ctl.state == "GREET")
        self.go(ctl, 30, lambda: ctl.state != "GREET")
        self.go(ctl, 10)
        self.assertIsNone(ctl.play)


class SentenceTest(unittest.TestCase):
    def test_he_finishes_the_sentence_before_he_shows_a_pose(self):
        import os
        import wave
        with wave.open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "sounds", "play_turn_1.wav")) as w:
            self.assertGreaterEqual(play.Play.TALK_S, w.getnframes() / w.getframerate() + .85)      # his speaker starts about 0.9 s late


if __name__ == "__main__":
    unittest.main()
