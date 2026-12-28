"""Cars: outlines, zones, and what he does with them. No network, no robot, no model."""
import json
import math
import os
import tempfile
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

import cars
import mapfind
from tests.test_neo import Base

BIG = np.array([[0., 0.], [4., 0.], [4., 2.], [0., 2.]])


def a_car(x, y, a=0., l=4.5, w=1.9, sure=True):
    c = cars.Car("car", (x, y, a, l, w), [cars.hull(cars.corners((x, y, a, l, w)))], sure)
    c.slip = 0.
    return c


def a_look(t, pose, *found):
    """found: (left, right, from, to) in degrees and m."""
    return {"t": t, "pose": tuple(pose), "list": [dict(l=math.radians(l), r=math.radians(r), cl=l > 36, cr=r < -36, lo=lo, hi=hi, soft=.2, kind="car", s=.9) for l, r, lo, hi in found]}


class Eye:
    """A camera that looks every step and sees what the test says."""
    ok, cars = True, False

    def __init__(self, ctl):
        self.ctl, self.found, self.dead = ctl, [], False
        self.car_look = None

    def watch(self, *a):
        pass

    def step(self):
        if not self.dead and self.ctl.pose is not None:
            self.car_look = a_look(time.monotonic(), self.ctl.pose[:3], *self.found)


class OutlineTest(unittest.TestCase):
    def test_gap_and_hull(self):
        H = cars.hull(BIG[::-1])
        self.assertAlmostEqual(float(cars.gap(H, (5., 1.))), 1., places=5)
        self.assertAlmostEqual(float(cars.gap(H, (2., .5))), -.5, places=5)
        self.assertAlmostEqual(float(cars.gap(H, (-3., -4.))), 5., places=5)

    def test_fit_one_whole_look(self):
        """A car across his way, its near side 3 m ahead: the outline holds the whole car and is not twice as large."""
        true, me = (3.9, .3, math.pi / 2, 4.5, 1.8), (0., 0., 0.)
        S = cars._sides(np.array([true]))[0]
        a = np.arctan2(S[:, 1], S[:, 0])
        side = np.stack((np.full(20, 3.), np.linspace(-1.8, 2.4, 20)), 1)
        best, H, _ = cars.fit([dict(a_look(1., me, (math.degrees(a.max()), math.degrees(a.min()), 2.2, 3.2))["list"][0], at=me, t=1.)], np.zeros((0, 2)), np.zeros((0, 2)), now=side)
        self.assertLess(float(cars.gap(H, S).max()), .1)
        self.assertLess(cars.cv2.contourArea(H.astype(np.float32)), 2.2 * 4.5 * 1.8)

    def test_only_a_part_makes_a_larger_outline(self):
        """The picture ends in the middle of the car: he does not know how long it is, the outline allows for all of it."""
        me = (0., 0., 0.)
        part = [dict(a_look(1., me, (45, 10, 1.4, 2.4))["list"][0], at=me, t=1.)]
        whole = [dict(a_look(1., me, (30, -30, 2.8, 3.4))["list"][0], at=me, t=1.)]
        size = [cars.cv2.contourArea(cars.fit(v, np.zeros((0, 2)), np.zeros((0, 2)))[1].astype(np.float32)) for v in (part, whole)]
        self.assertGreater(size[0], 1.3 * size[1])

    def test_not_where_he_walked(self):
        H = cars.hull(np.array([[-3., -1.], [3., -1.], [3., 4.], [-3., 4.]]))
        way = np.array([[x, 0.] for x in np.arange(-1., 1., .1)])
        out = cars.clear_of(H, (0., 2.5, 0., 4.5, 1.9), way)
        self.assertGreater(float(cars.gap(out, way).min()), .15)
        self.assertLess(float(cars.gap(out, cars.corners((0., 2.5, 0., 4.5, 1.9))).max()), .01)

    def test_picture_to_direction(self):
        """The middle of the picture is straight ahead; a box that ends at the bottom of the picture is near and has no far limit missing."""
        d = cars.edges((800, 500, 1120, 700), 1920, 1080, 0., .35)
        self.assertGreater(d["l"], 0)
        self.assertLess(d["r"], 0)
        self.assertFalse(d["cl"] or d["cr"])
        near = cars.edges((0, 0, 1920, 1080), 1920, 1080, 0., .35)
        self.assertTrue(near["cl"] and near["cr"])
        self.assertLess(near["hi"], 1.)


class ListTest(unittest.TestCase):
    def setUp(self):
        self.said = []
        self.c = cars.Cars(log=self.said.append)
        self.c.on = True

    def test_margin_grows_while_he_walks_without_seeing_it(self):
        k = a_car(5, 0)
        self.c.list = [k]
        m = k.margin()
        for i in range(300):
            self.c.tick(i * .1, (i * .02, 0., 0.), (.2, 0., 0.))
        self.assertGreater(k.margin(), m + .4)
        still = k.margin()
        for i in range(300, 600):
            self.c.tick(i * .1, (6., 0., 0.), (0., 0., 0.))
        self.assertAlmostEqual(k.margin(), still, places=2)
        self.assertAlmostEqual(a_car(0, 0, sure=False).margin(), a_car(0, 0).margin() + cars.MAYBE)

    def test_guard(self):
        self.c.list = [a_car(3.2, 0., math.pi / 2)]                   # near side at x = 2.25
        self.assertEqual(self.c.guard((0., 0., 0.), (.3, 0., 0.))[0], (.3, 0., 0.))
        x = 0.
        for _ in range(200):
            v = self.c.guard((x, 0., 0.), (.3, 0., 0.))[0]
            x += v[0] * .1
        self.assertGreater(self.c.nearest((x, 0., 0.))[1], self.c.list[0].margin() - .03)
        self.assertLess(x, 2.25 - cars.BASE)
        inside = (2.25 - .35 - .3, 0., 0.)                             # already in the zone: away from it, not nearer, not round it
        self.assertEqual(self.c.guard(inside, (.2, 0., 0.))[0], (0., 0., 0.))
        self.assertEqual(self.c.guard(inside, (-.22, 0., 0.))[0], (-.22, 0., 0.))
        self.c.on = False
        self.assertEqual(self.c.guard(inside, (.2, 0., 0.))[0], (.2, 0., 0.))

    def test_blind_steps(self):
        pose = (0., 0., 0.)
        self.assertTrue(self.c.unseen(100., pose, (-.2, 0., 0.)))
        for i in range(20):
            self.c.tick(95. + i * .25, (-1. + i * .05, 0., 0.), (.2, 0., 0.))
        self.assertFalse(self.c.unseen(100., pose, (-.2, 0., 0.)))      # he came from there
        self.assertTrue(self.c.unseen(100., pose, (0., .25, 0.)))
        self.assertTrue(self.c.unseen(200., pose, (-.2, 0., 0.)))       # long ago

    def test_stays_until_clearly_gone(self):
        k = a_car(4.2, 0., math.pi / 2)
        self.c.list = [k]
        for t in range(1, 300):                                        # five minutes from one place, nothing seen: stays
            self.c.take(a_look(float(t), (0., 0., 0.)), None)
        self.assertEqual(self.c.list, [k])
        for t in range(300, 420):                                      # and from three more places
            x, y = ((0., 0.), (.2, .9), (.2, -.9))[t % 3]
            self.c.take(a_look(float(t), (x, y, math.atan2(-y, 4.2 - x))), None)
        self.assertEqual(self.c.list, [])
        self.assertIn("gone", self.said[-1])

    def test_one_sure_look_is_enough(self):
        self.c.take(a_look(1., (0., 0., 0.), (28, -28, 2.4, 3.2)), None)
        self.assertEqual([k.sure for k in self.c.list], [True])
        self.assertEqual(self.c.zones()[0][1], self.c.list[0].margin())

    def test_a_near_look_is_not_the_far_car(self):
        self.c.list = [a_car(6., 0., math.pi / 2)]
        self.c.take(a_look(1., (0., 0., 0.), (28, -28, .3, 1.2)), None)
        self.assertLess(self.c.nearest((0., 0., 0.))[1], 1.2)

    def test_file(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "maps", "cars.json")
            c = cars.Cars(p, log=self.said.append)
            self.assertFalse(c.on)                                     # default: no
            c.switch(True)
            c.list = [a_car(1., 2., .5, sure=False)]
            c.store()
            c = cars.Cars(p)
            self.assertTrue(c.on)
            self.assertEqual((c.list[0].best, c.list[0].sure), ((1., 2., .5, 4.5, 1.9), False))
            self.assertGreater(c.list[0].margin(), 1.5)                # a night ago
            for bad in ("", "{}", "[1", "broken", '{"on": false, "cars": [{}], "old": []}'):     # careful
                with open(p, "w") as f:
                    f.write(bad)
                self.assertTrue(cars.Cars(p, log=self.said.append).on, bad)

    def test_with_the_map(self):
        self.c.list = [a_car(2., 0.)]
        T = (1., 0., math.pi / 2)
        want = mapfind.apply(T, (2., 0., 0.))
        self.c.move(T)
        np.testing.assert_allclose(self.c.list[0].best[:3], want, atol=1e-6)
        self.assertLess(abs(float(cars.gap(self.c.list[0].line, cars.corners(self.c.list[0].best)).max())), .01)
        self.c.lost()
        self.assertEqual((len(self.c.list), len(self.c.old)), (0, 1))
        self.c.found()
        self.assertEqual((len(self.c.list), len(self.c.old)), (1, 0))
        self.assertGreater(self.c.list[0].slip, 1000)


class NeoTest(Base):
    def cars_world(self, start=(0., 0., 0.), battery=60):
        ctl, r = self.world(start, battery)
        ctl.car_eye = Eye(ctl)
        ctl._in_background = lambda f: f()
        self.assertTrue(ctl.api("/api/cars", {"on": True})["ok"])
        return ctl, r

    def go(self, ctl, secs, until=lambda: False):
        t0 = self.clock.t
        while self.clock.t - t0 < secs and not until():
            self.clock.t += .1
            if isinstance(ctl.car_eye, Eye):
                ctl.car_eye.step()
            ctl.step(self.clock.t)

    def test_off_by_default_and_nothing_changes(self):
        ends = []
        for eye in (None, True):
            ctl, r = self.world((-.6, .9, 0.))
            if eye:
                ctl.car_eye = Eye(ctl)
                ctl.cars.list = [a_car(1., .9)]                        # known from another day, but the switch says no
            self.assertFalse(ctl.cars.on)
            np.random.seed(1)
            ctl.api("/api/joy", {"vx": .5})
            for _ in range(30):
                ctl.api("/api/joy", {"vx": .5, "wz": .2})
                Base.go(self, ctl, .1)
            ends.append((round(r.x, 3), round(r.y, 3)))
            self.assertEqual(ctl.grid.zones, [])
            self.assertEqual(ctl._cars_status(), {"on": False})
        self.assertEqual(*ends)

    def test_no_model_no_walk(self):
        ctl, r = self.cars_world()
        for eye, word in ((None, "camera is off"), (SimpleNamespace(ok=False, car_look=None, cars=False, watch=lambda *a: None), "cannot recognise")):
            ctl.car_eye = eye
            for path in ("/api/auto", "/api/track", "/api/party"):
                a = ctl.api(path, {"on": True})
                self.assertFalse(a["ok"], path)
                self.assertIn(word, a["error"])
            self.assertFalse(ctl.auto)
        Base.go(self, ctl, .2)
        self.assertIn("cannot recognise", ctl._cars_status()["why"])
        self.assertTrue(ctl.api("/api/cars", {"on": False})["ok"])
        self.assertTrue(ctl.api("/api/auto", {"on": True})["ok"])

    def test_camera_dies_on_the_way(self):
        ctl, r = self.cars_world((0., 0., 0.))
        self.go(ctl, 3)
        self.assertTrue(ctl.api("/api/auto", {"on": True})["ok"])
        self.go(ctl, 15)
        ctl.car_eye.dead = True
        self.go(ctl, cars.LOOK_OLD + 1.5)
        x, y, a = r.x, r.y, r.yaw_
        self.go(ctl, 10)
        self.assertLess(math.hypot(r.x - x, r.y - y) + abs(r.yaw_ - a), .02)
        self.assertIn("has not looked", ctl.car_why)
        ctl.car_eye.dead = False                                       # and on again
        self.go(ctl, 25)
        self.assertGreater(math.hypot(r.x - x, r.y - y) + abs(r.yaw_ - a), .1)

    def test_zone_is_in_his_map(self):
        ctl, r = self.cars_world()
        self.go(ctl, 2)
        x, y, _ = ctl.pose[:3]
        ctl.cars.list = [a_car(x + 3.5, y, math.pi / 2)]
        ctl.cars._changed()
        self.go(ctl, .3)
        i, j = ctl.grid.cell(x + 3.5, y)
        self.assertTrue(ctl.grid.blocked()[i, j])
        i, j = ctl.grid.cell(x + 3.5 - .95 - cars.BASE + .1, y)          # in the margin too
        self.assertTrue(ctl.grid.blocked()[i, j])
        ctl.api("/api/cars", {"on": False})
        self.go(ctl, .3)
        self.assertEqual(ctl.grid.zones, [])

    def test_remote_app_stops_before_a_car(self):
        ctl, r = self.cars_world((-.6, -1., 0.))
        self.go(ctl, 2)
        x, y, _ = ctl.pose[:3]
        ctl.cars.list = [a_car(x + 3.2, y, math.pi / 2)]
        ctl.cars._changed()
        for _ in range(120):
            ctl.api("/api/joy", {"vx": 1.})
            self.go(ctl, .1)
        self.assertGreater(ctl.cars.nearest(ctl.pose)[1], cars.BASE - .1)
        self.assertGreater(ctl.pose[0], x + .15)

    def test_car_turns_up_close_he_stops_and_goes_back(self):
        ctl, r = self.cars_world((-.6, -1., 0.))
        self.go(ctl, 2)
        for _ in range(25):
            ctl.api("/api/joy", {"vx": .5})
            self.go(ctl, .1)
        self.go(ctl, 4)
        ctl.auto = True
        x, y, a = ctl.pose[:3]
        ctl.cars.list = [a_car(x + .35 + .3 + .95, y, math.pi / 2 + a)]
        ctl.cars._changed()
        self.go(ctl, .3)
        self.assertEqual(ctl.state, "CAR")
        self.assertTrue(any("too close to a car" in k["text"] for k in ctl.alerts.list()))
        x0 = r.x
        self.go(ctl, 12, lambda: ctl.leave is None)
        self.assertIsNone(ctl.leave)
        self.assertLess(r.x, x0 - .08)
        self.assertGreater(ctl.cars.nearest(ctl.pose)[1], cars.BASE - .1)

    def test_floor_he_walked_on_is_not_trusted_for_long(self):
        """Somebody parked behind him while he backed away from another car (simulator, seed 6004321)."""
        c = cars.Cars(None)
        for k in range(20):
            c.trod.append((k * .4, (k * .1, 0., 0.)))                       # 1.9 m ahead in 7.6 s
        at, back = (1.9, 0., 0.), (-.22, 0., 0.)
        self.assertFalse(c.unseen(8., at, back))
        self.assertTrue(c.unseen(17., at, back))
        self.assertFalse(c.unseen(17., at, back, stood=at))                 # the first step away from where he stood
        self.assertTrue(c.unseen(17., (1.2, 0., 0.), back, stood=at))       # and no farther
        self.assertTrue(c.unseen(24., at, back, stood=at))

    def test_turns_and_looks_before_a_blind_step(self):
        ctl, r = self.cars_world((-.6, -1., 0.))
        self.go(ctl, 2)
        obs = SimpleNamespace(xy=np.zeros((0, 2)))
        cmd, why = ctl._cars_gate((0., .25, 0.), "WANDER", ctl.pose, self.clock.t, obs)
        self.assertEqual((cmd, why), ((0., 0., .5), "looks for cars there first"))
        # he looked there a moment ago: then he may
        a = ctl.pose[2] + math.pi / 2
        ctl.cars.looks.append((self.clock.t, (ctl.pose[0], ctl.pose[1] - .9, a), []))
        ctl.car_turn = None
        cmd, why = ctl._cars_gate((0., .25, 0.), "WANDER", ctl.pose, self.clock.t, obs)
        self.assertEqual(cmd[1], .25)
        ctl.cars.looks[-1] = (self.clock.t, (ctl.pose[0], ctl.pose[1] - .9, a), [(-.6, .6, 0.)])     # but not when a car was there
        self.assertNotEqual(ctl._cars_gate((0., .25, 0.), "WANDER", ctl.pose, self.clock.t, obs)[0][1:2], (.25,))

    def test_very_near_look_reaches_him(self):
        c = cars.Cars(log=lambda m: None)
        c.on = True
        c.take(a_look(1., (0., 0., 0.), (44, -44, 0., .8)), None)
        self.assertLess(c.nearest((0., 0., 0.))[1], .45)

    def test_stop_wins_over_leaving(self):
        ctl, r = self.cars_world((-.6, -1., 0.))
        self.go(ctl, 3)
        ctl.auto = True
        x, y, a = ctl.pose[:3]
        ctl.cars.list = [a_car(x + 1.5, y, math.pi / 2 + a)]
        ctl.cars._changed()
        self.go(ctl, .3)
        self.assertIsNotNone(ctl.leave)
        ctl.api("/api/stop", {})
        self.go(ctl, .3)
        self.assertIsNone(ctl.leave)
        x = r.x
        self.go(ctl, 5)
        self.assertLess(abs(r.x - x), .02)

    def test_car_at_the_charger(self):
        ctl, r = self.cars_world()
        self.go(ctl, 2)
        px, py, _ = ctl.pad.pose[:3]
        ctl.cars.list = [a_car(px, py + 1.4)]
        ctl.cars._changed()
        self.go(ctl, .3)
        ctl.args.sim = False
        for path in ("/api/home", "/api/dock"):
            a = ctl.api(path, {"on": True, "target_cm": 40})
            self.assertFalse(a["ok"], path)
            self.assertIn("charger", a["error"])

    def test_asks_for_help_on_the_way_home(self):
        ctl, r = self.cars_world()
        self.go(ctl, 2)
        ctl.home = SimpleNamespace(phase="go", active=lambda: True, result="", info="")
        obs = SimpleNamespace(xy=np.zeros((0, 2)))
        for i in range(125):
            self.clock.t += 1.
            ctl._cars_watch(self.clock.t, ctl.view, ctl.pose, obs, False, False)
        self.assertTrue(ctl.car_helpless)
        self.assertEqual(sum("does not get past" in a["text"] for a in ctl.alerts.list()), 1)
        ctl.home = None
        ctl._cars_watch(self.clock.t, ctl.view, ctl.pose, obs, False, False)
        self.assertFalse(ctl.car_helpless)

    def test_does_not_leave_the_charger_alone(self):
        ctl, r = self.cars_world()
        self.go(ctl, 2)
        with patch.object(ctl, "_dock_sensors") as go:
            ctl._start_undock("Charged", self.clock.t)
            go.assert_not_called()
        self.assertTrue(ctl.car_ask)

    def test_app(self):
        ctl, r = self.cars_world()
        self.go(ctl, 2)
        ctl.cars.list = [a_car(4., 0.), a_car(-4., 0., sure=False)]
        ctl.cars._changed()
        s = ctl._cars_status()
        self.assertEqual((s["on"], s["n"], s["maybe"]), (True, 1, 1))
        d = json.loads(json.dumps(ctl.cars.json()))
        self.assertEqual([k["sure"] for k in d], [True, False])
        self.assertTrue(ctl.api("/api/cars", {"forget": True})["ok"])
        self.assertEqual((ctl.cars.list, ctl.cars.on), ([], True))
        for bad in ("yes", 1, None):                                    # only a real true switches on, and that is what the app sends
            ctl.api("/api/cars", {"on": bad})
            self.assertFalse(ctl.cars.on)


if __name__ == "__main__":
    unittest.main()
