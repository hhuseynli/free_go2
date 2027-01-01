"""Living like a dog: strolls, standing about, sitting, naps by a wall, getting up for people. No network, no robot."""
import collections
import math
import random
import unittest
from unittest.mock import Mock, patch

import numpy as np

import life
from tests.test_neo import Base


class LifeTest(Base):
    def dog(self, battery=60, **kw):
        ctl, r = self.world((0., 0., 0.), battery)
        ctl.args.__dict__.update(dict(life=True, moods=True, greet=True, max_speed=.8), **kw)
        r.body = Mock(return_value=0)
        self.persons = []
        cam = ctl.cam = Mock()
        cam.status.return_value = None
        cam.can_track.return_value = True
        cam.latest = lambda: (dict(near=self.persons[0][:2] if self.persons else None, persons=self.persons, colours=None, pts=None,
                                   obs_xy=np.zeros((0, 2)), people=len(self.persons), search=None, ang=None, dist=None, msg=""), 0.)
        act, self.down, self.log = r.action, False, []

        def action(name):
            self.log.append((self.clock.t, name, (r.x, r.y)))
            if name in ("standdown", "sitdown"):
                self.down = True
            if name in ("recovery", "situp"):
                self.down = False
            r.state.body_height = .1 if self.down else .32
            return act(name)
        r.action = action
        move = r.move

        def moving(*c):
            self.assertFalse(self.down, "walks while it is down")
            return move(*c)
        r.move = moving
        for k in range(12):                                             # it has walked here before
            for q in range(6):
                ctl.grid.trail.append((-2. + 4. * k / 11, -1.2 + .5 * q))
        ctl.auto = True
        return ctl, r

    def test_a_while_in_the_room(self, minutes=15):
        random.seed(3)
        ctl, r = self.dog(battery=80)
        states = collections.Counter()
        for _ in range(int(minutes * 600)):
            self.clock.t += .1
            ctl.step(self.clock.t)
            s = ctl.state + (" walking" if ctl.state == "LIFE" and abs(ctl.gw.sent[0]) + abs(ctl.gw.sent[2]) > .05 else "")
            states[s] += 1
        n = sum(states.values())
        print({k: round(v / n, 2) for k, v in states.items()}, "odo", round(r.odo), "hits", r.collisions, collections.Counter(a[1] for a in self.log))
        self.assertGreater(states["LIFE walking"] / n, .75, states)      # always on the move
        self.assertEqual(states["WANDER"], 0)
        did = [a[1] for a in self.log]
        self.assertFalse({"sitdown", "standdown"} & set(did))           # rests on the charger only
        self.assertLessEqual(r.collisions, 1)

    def nap(self, ctl):
        ctl._rest_down(life.NAP, self.clock.t)
        ctl.life.until = ctl.rest.until = self.clock.t + 500
        self.go(ctl, 6)
        self.assertEqual((ctl.state, self.down), ("REST", True))

    def test_gets_up_for_somebody_and_greets(self):
        ctl, r = self.dog()
        self.nap(ctl)
        self.persons = [(.1, 3.5, 0)]                                   # passes by further away: it sleeps on
        self.go(ctl, 5)
        self.assertEqual(ctl.state, "REST")
        self.persons = [(.1, 1.3, 0)]
        self.go(ctl, 12, lambda: ctl.state == "GREET")
        self.assertEqual((ctl.state, self.down), ("GREET", False))
        self.assertEqual([a[1] for a in self.log], ["standdown", "recovery", "balancestand"])

    def test_gets_up_when_called_and_does_it_then(self):
        ctl, r = self.dog()
        self.nap(ctl)
        ctl._command = Mock()
        self.assertTrue(ctl.api("/api/voice", {"text": "Neo, stretch"})["ok"])
        ctl._command.assert_not_called()
        self.go(ctl, 8, lambda: ctl.rest is None)
        import time
        time.sleep(.05)
        ctl._command.assert_called_once_with("stretch", None)

    def test_stop_leaves_it_lying(self):
        ctl, r = self.dog()
        self.nap(ctl)
        ctl.api("/api/stop", {})
        self.go(ctl, 60)
        self.assertTrue(self.down)
        self.assertEqual([a[1] for a in self.log], ["standdown"])
        ctl.api("/api/auto", {"on": True})                              # wandering on again: up it gets
        self.go(ctl, 10)
        self.assertFalse(self.down)

    def test_after_the_remote_it_gets_up(self):
        ctl, r = self.dog()
        self.nap(ctl)
        r.remote = True
        self.go(ctl, 5)
        self.assertEqual(len(self.log), 1)
        r.remote = False
        self.go(ctl, 9)
        self.assertFalse(self.down)

    def test_no_nap_with_low_battery(self):
        ctl, r = self.dog()
        self.nap(ctl)
        r.battery = 25
        ctl._start_dock = lambda: "waiting"
        self.go(ctl, 90, lambda: ctl.home is not None)
        self.assertIsNotNone(ctl.home)
        self.assertFalse(self.down)

    def test_explores_first_in_a_new_place(self):
        ctl, r = self.dog()
        ctl.grid.trail = []
        self.go(ctl, 2)
        self.assertEqual(ctl.state, "WANDER")

    def test_explores_while_it_does_not_know_where_it_is(self):
        ctl, r = self.dog(80)
        ctl.finder = Mock()
        ctl._find_map = lambda *a: None
        seen = set()
        for _ in range(20):
            self.clock.t += .1
            ctl.step(self.clock.t)
            seen.add(ctl.state)
        self.assertEqual(seen & {"LIFE", "WANDER"}, {"WANDER"})

    def test_no_place_to_stroll_to_it_looks_around(self):
        ctl, r = self.dog(80)
        ctl.life.places = lambda *a: []
        ctl.life.begin(life.STROLL, self.clock.t)
        ctl.life.until = self.clock.t + 30
        r.odo = 0.
        for _ in range(250):
            self.clock.t += .1
            ctl.step(self.clock.t)
        self.assertGreater(r.odo, 1.)
        self.assertEqual(r.collisions, 0)

    def test_one_stroll_after_the_other(self):
        lf = life.Life(0., random.Random(1))
        for mood in ("calm", "sleepy", "excited", "curious"):
            for was in (None, life.STROLL, life.LINGER, life.SIT, life.NAP):
                lf.now, lf.nap_t = was, -1e9
                self.assertEqual(lf.choose(0., mood, True), life.STROLL)
        lf.begin(life.LINGER, 100.)                                     # with somebody he met: a moment
        self.assertLessEqual(lf.until - 100., 5.)


class ElsewhereTest(unittest.TestCase):
    def test_not_always_the_room_he_knows_best(self):
        lf = life.Life(0., random.Random(1))
        rnd = random.Random(2)
        room = lambda x, n: [(x + rnd.uniform(0, 3), rnd.uniform(0, 3)) for _ in range(n)]
        c = room(10., 60) + room(0., 2000)                              # the other room: a few steps, long ago
        goals = [lf.elsewhere(c)[0] > 5. for _ in range(400)]
        self.assertGreater(sum(goals), 200)
        self.assertLess(sum(goals), 380)


class SurveyTest(unittest.TestCase):
    """2026-12-28: on a new map he stopped exploring after 10 m."""

    def test_he_walks_about_the_whole_place_first(self):
        import cv2
        from gridnav import RES
        from tests.test_homing import Clock, make
        for scene in ("room", "tight"):
            random.seed(5)
            np.random.seed(5)
            clock = Clock()
            with patch("time.monotonic", clock):
                ctl, r = make(scene, [(-2.5, -.5)], (-2.5, -.5, 0.), (-2.9, -.6, math.pi), battery=90)
                ctl.args.life, ctl.args.no_pauses, ctl.auto = True, True, True
                ctl.life.new_place()
                log = ctl.log
                for _ in range(9000):
                    clock.t += .1
                    ctl.step(clock.t)
                    if ctl.life.whole:
                        break
                self.assertTrue(ctl.life.whole, scene)
                self.assertEqual(r.collisions, 0)
                left = len(ctl.life.left_out)
                self.assertEqual(ctl.life._to_unseen(ctl.grid, ctl.pose, clock.t), [])
                self.assertLessEqual(left, 1, scene)
                xs = np.array(ctl.grid.trail)
                self.assertGreater(np.ptp(xs[:, 0]), 3., scene)                    # not only where he began
                for _ in range(100):
                    clock.t += .1
                    ctl.step(clock.t)
                self.assertTrue(ctl.life.whole or ctl.life.trip is not None, scene)  # and not again, unless he sees a new place from there
                ctl.reset_map()
                self.assertFalse(ctl.life.whole)


if __name__ == "__main__":
    unittest.main()
