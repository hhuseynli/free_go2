"""What the app shows around Neo: walls, table legs, people, names. No robot, no camera."""
import math
import threading
import time
import unittest
from unittest.mock import Mock

import numpy as np

import scene
import spotter
from camera_worker import CameraWorker
from gridnav import RES, GridMap


def world(rects=(), posts=(), size=(6.0, 4.0), pose=(1.0, 1.0, 0.0), gap=None):
    g = GridMap()
    g._keep_inside(0.0, 0.0)
    g.pose = pose

    def fill(a, x0, x1, y0, y1, v):
        i0, j0 = g.cell(x0 + 1e-6, y0 + 1e-6)
        a[i0:i0 + max(1, round((x1 - x0) / RES)), j0:j0 + max(1, round((y1 - y0) / RES))] = v
    W, H = size
    fill(g.known, 0, W, 0, H, True)
    for r in ((0, W, 0, .1), (0, W, H - .1, H), (0, .1, 0, H), (W - .1, W, 0, H)) + tuple(rects) + tuple((x - .05, x + .05, y - .05, y + .05) for x, y in posts):
        fill(g.ev, *r, g.EV_MAX)
    if gap:
        fill(g.ev, *gap, 0.0)
    return g


def kinds(r):
    return sorted(t["k"] for t in r["things"])


class RoomTest(unittest.TestCase):
    def test_walls_are_straight_and_closed(self):
        r = scene.room(world(), (1.0, 1.0, 0.0))
        self.assertEqual(len(r["walls"]), 1)
        P = r["walls"][0]
        for a, b in zip(P, P[1:]):
            self.assertLess(min(abs(a[0] - b[0]), abs(a[1] - b[1])), .06)
        self.assertGreater(np.hypot(*np.diff(P, axis=0).T).sum(), 17)
        self.assertEqual(r["things"], [])

    def test_a_door_is_not_a_wall(self):
        g = world(gap=(5.9, 6.0, 1.0, 2.2))
        r = scene.room(g, g.pose)
        for P in r["walls"]:
            for a, b in zip(P, P[1:]):
                for t in np.linspace(0, 1, 40):
                    x, y = a + t * (b - a)
                    self.assertFalse(x > 5.7 and 1.25 < y < 1.95, (x, y))

    def test_what_lies_outside_is_left_out(self):
        g = world()
        i, j = g.cell(8, 1)
        g.known[i:i + 20, j:j + 20] = True
        self.assertLess(scene.room(g, g.pose)["floor"][:, 0].max(), 6.1)

    def test_legs_box_and_pole(self):
        chair, table = [(2, 2), (2.45, 2), (2, 2.45), (2.45, 2.45)], [(3.5, 1), (4.9, 1), (3.5, 1.8), (4.9, 1.8)]
        g = world([(1.0, 1.8, 2.6, 3.2)], chair + table + [(5.4, 3.2)])
        r = scene.room(g, g.pose)
        self.assertEqual(kinds(r), ["chair", "object", "post", "table"])
        t = next(q for q in r["things"] if q["k"] == "table")
        self.assertAlmostEqual(t["x"], 4.2, delta=.06)
        self.assertAlmostEqual(max(t["l"], t["w"]), 1.46, delta=.1)
        self.assertEqual(kinds(scene.room(world(posts=chair[:3]), (1.0, 1.0, 0.0))), ["chair"])          # the fourth leg is hidden
        self.assertEqual(kinds(scene.room(world(posts=table[:3]), (1.0, 1.0, 0.0))), ["post"] * 3)       # not enough for a table

    def test_nothing_yet(self):
        self.assertIsNone(scene.room(GridMap(), None))
        self.assertIsNone(scene.Scene().look(0.0, GridMap()))

    def test_fast_enough_for_the_jetson(self):
        g = world(posts=[(.5 + .37 * (k % 14), .6 + .43 * (k // 14)) for k in range(90)])
        t = time.perf_counter()
        scene.room(g, g.pose)
        self.assertLess(time.perf_counter() - t, .5)


class PeopleTest(unittest.TestCase):
    pose, none = (0.0, 0.0, 0.0), np.zeros((0, 2))

    def test_seen_twice_moves_and_goes(self):
        p = scene.People()
        p.update(0.0, self.pose, [(2, 0, False)], True, self.none)
        self.assertEqual(p.show(), [])                                   # once can be a mistake
        for k in range(1, 6):
            p.update(k * .2, self.pose, [(2, .1 * k, k == 5)], True, self.none)
        a = p.show()
        self.assertEqual((len(a), a[0]["hand"]), (1, True))
        self.assertGreater(a[0]["v"], .2)
        for k in range(1, 9):                                             # in view and no longer there
            p.update(1 + k * .2, self.pose, [], True, self.none)
        self.assertEqual(p.show(), [])

    def test_the_lidar_keeps_somebody_behind_him(self):
        p = scene.People()
        for k in range(4):
            p.update(k * .2, self.pose, [(1.5, 0, False)], True, self.none)
        back, near = (0.0, 0.0, math.pi), np.array([[1.4, .05], [1.4, 0], [1.42, -.05], [1.45, .1]])
        for k in range(1, 30):
            p.update(.6 + k * .2, back, [], True, near)
        self.assertEqual(len(p.show()), 1)
        for k in range(1, 20):
            p.update(6.4 + k * .2, back, [], True, self.none)
        self.assertEqual(p.show(), [])

    def test_two_people_stay_two(self):
        p = scene.People()
        for k in range(5):
            p.update(k * .2, self.pose, [(2, .5, False), (2, -.6, False)], True, self.none)
        self.assertEqual(len({q["id"] for q in p.show()}), 2)


class NamesTest(unittest.TestCase):
    def test_a_name_goes_onto_the_shape(self):
        n = scene.Names()
        box = [dict(k="object", x=2.0, y=1.0, a=0.0, l=.5, w=1.2)]
        n.add(0.0, "sofa", 2.1, 1.1)
        self.assertEqual(n.onto(box)[0]["k"], "object")                   # once is not enough
        n.add(1.0, "sofa", 2.0, 1.0)
        n.add(1.0, "plant", 5.0, 1.0)
        n.add(2.0, "plant", 5.1, 1.0)
        t = n.onto(box)
        self.assertEqual([q["k"] for q in t], ["sofa", "plant"])
        self.assertGreater(t[0]["l"], t[0]["w"])
        self.assertEqual(box[0]["k"], "object")

    def test_decode(self):
        out = np.zeros((1, 84, 5), np.float32)
        for k, (c, x) in enumerate(((56, 100), (56, 102), (58, 100), (0, 300), (56, 500))):
            out[0, :4, k], out[0, 4 + c, k] = (x, 200, 80, 120), .9 - .1 * k
        r = spotter.decode(out, 1.0, 0, 80)
        self.assertEqual(sorted(k for k, _, _ in r), ["chair", "chair", "plant"])          # the twin is gone, people come from the pose model
        self.assertAlmostEqual(min(b[1] for _, b, _ in r), 60)


class CameraTest(unittest.TestCase):
    def test_watching_changes_nothing_for_the_robot(self):
        w = CameraWorker.__new__(CameraWorker)
        w.lock, w.tracking, w.viewers, w.seek, w._reset_req, w._near_box = threading.Lock(), False, 0, False, False, None
        w.watch_t, w._watched, w.det_ms, w.tracker = -1e9, 0.0, 0.0, Mock(state="", msg="")
        w.cam = Mock(fx=600.0, cx=320.0, points_ground=lambda d: np.zeros((0, 3), np.float32), depth_at_box=lambda d, b: 2.0)
        kp = np.zeros((17, 3))
        w.detector = Mock(return_value=[dict(box=np.array([300, 100, 340, 400.0]), score=.9, kp=kp)])
        img, depth = np.zeros((480, 640, 3), np.uint8), np.zeros((480, 640), np.float32)
        w._process(img, depth, 1.0, False)
        a = w.snap
        self.assertIsNone(a["seen"])
        w.watch()
        w._process(img, depth, 1.0, False)
        b = w.snap
        self.assertEqual(len(b["seen"]), 1)
        for k in set(a) - {"seen", "pts", "obs_xy"}:
            self.assertEqual(a[k], b[k], k)


if __name__ == "__main__":
    unittest.main()
