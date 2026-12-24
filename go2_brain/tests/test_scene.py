"""What the app shows around Neo: walls, table legs, people, names. No robot, no camera."""
import math
import threading
import time
import unittest
from unittest.mock import Mock

import numpy as np

import scene
import sight
import spotter
from camera_worker import CameraWorker, is_body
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
        g = world(posts=table[:3])
        self.assertEqual(kinds(scene.room(g, g.pose)), ["post"] * 3)                                     # nothing where the fourth should be
        i, j = g.cell(4.9, 1.8)
        g.known[i - 3:i + 3, j - 3:j + 3] = False
        self.assertEqual(kinds(scene.room(g, g.pose)), ["table"])                                        # not seen yet

    def test_a_sofa_against_the_wall_is_not_the_wall(self):
        g = world([(2.0, 4.0, 3.0, 3.9)])
        g.known[g.cell(2.2, 3.2)[0]:g.cell(3.8, 3.2)[0], g.cell(2.2, 3.2)[1]:g.cell(2.2, 3.95)[1]] = False
        r = scene.room(g, g.pose)
        self.assertEqual(kinds(r), ["object"])
        t = r["things"][0]
        self.assertTrue(abs(t["x"] - 3) < .1 and abs(t["l"] - 2) < .25 and t["w"] > .6, t)
        for P in r["walls"]:
            self.assertFalse(any(2.3 < x < 3.7 and y < 3.6 and y > .5 for x, y in P), P)
        n = scene.Names()
        for k in (0.0, 1.0):
            n.add(k, "chair", 3.0, 3.2, 1.6)                           # the model says chair, the size says sofa
        t = n.onto(r["things"], r["walls"])[0]
        self.assertEqual(t["k"], "sofa")
        self.assertAlmostEqual(math.sin(t["a"] - math.atan2(0, -1)), 0, delta=.1)
        self.assertLess(math.cos(t["a"]), 0)                           # its back to the wall at the top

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
            p.update(k * .2, self.pose, [(2, .1 * k, k > 3)], True, self.none)
        a = p.show()
        self.assertEqual((len(a), a[0]["hand"]), (1, True))
        for k in range(1, 9):                                             # in view and no longer there
            p.update(1 + k * .2, self.pose, [], True, self.none)
        self.assertEqual(p.show(), [])

    def test_who_stands_stands_still_and_who_walks_walks(self):
        for hz, noise in ((5, .12), (12, .15)):
            r, p, X = np.random.default_rng(1), scene.People(), []
            for k in range(20 * hz):
                p.update(k / hz, self.pose, [(2.5 + r.normal(0, noise), .3 + r.normal(0, noise / 3), False)], True, self.none)
                if k > 3 * hz:
                    X.append([p.show()[0][n] for n in ("x", "y", "a", "v")])
            X = np.array(X)
            self.assertLess(np.abs(np.diff(X[:, :2], axis=0)).sum() / 17, .03, hz)            # m of wandering about per second
            self.assertEqual((np.ptp(X[:, 2]), X[:, 3].max()), (0, 0))                         # never turns, never steps
            self.assertLess(abs(X[:, 0].mean() - 2.5), .12)
            p, X = scene.People(), []
            for k in range(6 * hz):                                                            # walks across at 1 m/s
                p.update(k / hz, self.pose, [(3 + r.normal(0, noise), -3 + k / hz + r.normal(0, noise / 3), False)], True, self.none)
                if k > 3 * hz:
                    q = p.show()[0]
                    X.append([q["x"], q["y"] - (-3 + k / hz), q["a"], q["v"]])
            X = np.array(X)
            self.assertLess(np.abs(X[:, 1]).max(), .45)
            self.assertLess(np.abs(X[:, 2] - math.pi / 2).max(), .5)
            self.assertTrue((X[-hz:, 3] > .6).all() and (X[:, 3] < 1.4).all(), X[:, 3])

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

    def test_the_lidar_follows_somebody_who_walks_out_of_view(self):
        r, p = np.random.default_rng(2), scene.People()

        def legs(x, y):
            a = r.uniform(0, 2 * math.pi, 14)
            q = np.c_[x + .17 * np.cos(a), y + .17 * np.sin(a)]
            return q[np.hypot(*q.T) < math.hypot(x, y) + .03] + r.normal(0, .02, (int((np.hypot(*q.T) < math.hypot(x, y) + .03).sum()), 2))
        for k in range(12):
            p.update(k * .15, self.pose, [(1.8, 0, False)], True, legs(1.8, 0))
        n = p.show()[0]["id"]
        for k in range(12, 60):                                            # around him at 1 m/s, to his back; no camera
            a = max(0.0, (k - 14) * .15 / 1.8)
            x, y = 1.8 * math.cos(min(a, 2.4)), 1.8 * math.sin(min(a, 2.4))
            p.update(k * .15, self.pose, [], True, legs(x, y))
            q = p.show()
            self.assertEqual([v["id"] for v in q], [n], k)
            self.assertLess(math.hypot(q[0]["x"] - x, q[0]["y"] - y), .75, k)              # setting off costs half a second
        self.assertLess(math.hypot(q[0]["x"] - x, q[0]["y"] - y), .2)
        self.assertEqual(q[0]["v"], 0)

    def test_two_people_stay_two(self):
        p = scene.People()
        for k in range(5):
            p.update(k * .2, self.pose, [(2, .5, False), (2, -.6, False)], True, self.none)
        self.assertEqual(len({q["id"] for q in p.show()}), 2)


class MoreTest(unittest.TestCase):
    def test_one_person_is_one(self):
        p = scene.People()
        for k in range(8):
            p.update(k * .2, (0.0, 0.0, 0.0), [(2.0, 0.0, False)] + ([(2.95, 0.0, False)] if k == 2 else [(2.1, 0.1, False)] if k > 4 else []), True, np.zeros((0, 2)))
        self.assertEqual(len(p.show()), 1)

    def test_a_sofa_he_can_see_into(self):
        g = world([(2.0, 4.0, 2.7, 2.8), (2.0, 2.1, 2.7, 3.7), (3.9, 4.0, 2.7, 3.7)])      # an outline with a gap to the wall, its inside seen
        r = scene.room(g, g.pose)
        self.assertEqual([(t["k"], round(t["x"])) for t in r["things"]], [("object", 3)])

    def test_a_sofa_joined_to_the_wall_by_an_unseen_gap(self):
        W = [np.array([[-.59, 3.29], [-.59, 2.24], [-.69, 2.14], [-2.69, 2.13], [-2.79, 2.24], [-2.79, 3.19], [-2.34, 3.49], [-4.5, 3.51], [-4.48, -3.21]])]
        w, t = scene._furniture(W, 0.0, lambda x, y: not (-2.8 < x < -.6 and y > 2.1))
        self.assertEqual([(round(q["x"], 1), round(q["y"], 1), round(q["l"], 1), round(q["w"], 1)) for q in t], [(-1.7, 2.7, 2.2, 1.2)])
        self.assertEqual(len(w), 1)
        w, t = scene._furniture(W, 0.0, lambda x, y: True)                  # a niche he can walk into is a room, not a sofa
        self.assertEqual(t, [])

    def test_what_turns_up_on_empty_floor_has_to_stay(self):
        s = scene.Scene()
        thing = lambda x: [dict(k="object", x=x, y=0.0, l=.4, w=.4)]
        s.empty |= {(i, j) for i in range(8, 13) for j in range(-2, 3)}
        hit = np.array([[2.0, 0.0], [4.0, 0.0]])
        a = [s._sure(thing(4.0), hit)[0]["sure"] for _ in range(3)]       # he never saw this place empty: furniture he just found
        b = [s._sure(thing(2.0), hit)[0]["sure"] for _ in range(30)]
        self.assertEqual(a, [False, False, True])
        self.assertEqual((b.index(True), any(b[:29])), (29, False))

    def test_furniture_does_not_blink(self):
        s, o = scene.Scene(), dict(k="object", x=1.0, y=1.0, a=0.0, l=.6, w=.6, sure=True, n=12)
        s._stay([o], lambda x, y: False)
        self.assertEqual(s._stay([], lambda x, y: False), [o])
        self.assertEqual(s._stay([], lambda x, y: True), [])                 # carried away


class SceneTest(unittest.TestCase):
    def test_people_are_not_furniture_and_not_in_the_wall(self):
        s, g, hit = scene.Scene(), world([(3.0, 3.3, 1.8, 2.1)], pose=(1.0, 2.0, 0.0)), [[2.0, 0.0], [2.0, .05]]
        for k in range(3):
            self.assertEqual(s.json(0).get("room", dict(things=[]))["things"], [])       # a trace is not a thing yet
            s.look(-3.0 + k, g, hit)
        self.assertEqual([t["k"] for t in s.json(0)["room"]["things"]], ["object"])
        for k in range(1, 9):
            s.look(k * .2, g, hit, dict(t=k, seen=[(0.0, 1.8, False), (0.0, 5.6, False)]))
        d = s.json(0)
        self.assertEqual(([p["x"] for p in d["people"]], d["room"]["things"]), ([3.1], []))


    def test_a_chair_does_not_keep_somebody(self):
        s, g = scene.Scene(), world(posts=[(3, 2), (3.45, 2), (3, 2.45), (3.45, 2.45)], pose=(1.0, 2.2, 0.0))
        hit = [[2.0, -.2], [2.45, -.2], [2.0, .25], [2.45, .25]]
        for k in range(4):
            s.look(-5.0 + k, g, hit)
        self.assertEqual([t["k"] for t in s.json(0)["room"]["things"]], ["chair"])
        for k in range(1, 7):
            s.look(k * .2, g, hit, dict(t=k, seen=[(0.0, 1.6, False)]))
        self.assertEqual(len(s.json(0)["people"]), 1)
        for k in range(7, 20):
            s.look(k * .2, g, hit, dict(t=k, seen=[]))
        self.assertEqual(s.json(0)["people"], [])

    def test_somebody_behind_his_back_stays_somebody(self):
        s, g = scene.Scene(), world([(2.85, 3.15, 1.85, 2.15)], pose=(1.0, 2.0, 0.0))
        for k in range(12):
            s.look(k * .3, g, None, dict(t=k, seen=[(0.0, 1.6, False)]))
        g.pose = (1.0, 2.0, math.pi)                                       # turns round: no camera, no LiDAR there
        for k in range(12, 40):
            s.look(k * .3, g, None, dict(t=k, seen=[]))
        d = s.json(0)
        self.assertEqual((len(d["people"]), d["room"]["things"]), (1, []))

    def test_both_cameras_one_person(self):
        s, g = scene.Scene(), world(pose=(1.0, 2.0, 0.0))
        up = []
        for k in range(1, 25):                                             # the depth camera sees the raised hand, the front camera only legs
            look = {"t": k * .2, "list": [(0.0, 1.6, True, None)]}
            front = {"t": k // 2 * .4, "list": [(.05, 1.9, False, None), (-.5, 2.0, False, None)]}
            s.look(k * .2, g, None, dict(t=k * .2 + (k % 3) * .06, seen=look, front=front))
            up.append([p.get("hand") for p in s.json(0)["people"]])
        self.assertEqual(up[-10:], [[True, False]] * 10)
        s.look(20.0, g, None, dict(t=20.0, seen=look, front=front))         # an old look is no look
        self.assertEqual(s.json(0)["people"], [])

    def test_a_robot_is_shown_as_a_robot(self):
        s, g = scene.Scene(), world(pose=(1.0, 2.0, 0.0))
        for k in range(1, 9):
            s.look(k * .2, g, None, dict(t=k, seen=[(0.0, 1.6, False, None if k > 5 else True), (.5, 1.6, False, False)]))
        self.assertEqual([p.get("robot", False) for p in s.json(0)["people"]], [True, False])

    def test_a_plant_behind_a_sofa_is_not_on_it(self):
        n, sofa = scene.Names(), [dict(k="object", x=2.0, y=3.0, a=0.0, l=2.1, w=1.0, sure=True)]
        for k in (0.0, 1.0, 2.0):
            n.add(k, "sofa", 2.0, 2.8, 1.8)
            n.add(k, "plant", 1.2, 2.7)
        self.assertEqual([t["k"] for t in n.onto(sofa)], ["sofa"])

    def test_a_table_stays_a_table(self):
        L, s = [(2.5, 1), (3.9, 1), (2.5, 1.8), (3.9, 1.8)], scene.Scene()
        hit = [(x - 1, y - 1) for x, y in L]
        for k, n in enumerate((4, 4, 4, 2, 1, 1, 1)):
            s.look(2.0 * k, world(posts=L[:n]), hit)
            self.assertEqual([t["k"] for t in s.json(0)["room"]["things"]], [[], [], ["table"], ["table"], [], [], []][k], k)             # one leg left on empty floor: that is somebody, or a trace


class NamesTest(unittest.TestCase):
    def test_a_name_goes_onto_the_shape(self):
        n = scene.Names()
        box = [dict(k="object", x=2.0, y=1.0, a=0.0, l=.5, w=1.2)]
        n.add(0.0, "sofa", 2.1, 1.1, .9)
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
        w.front = None
        w.watch_t, w._watched, w.det_ms, w.tracker = -1e9, 0.0, 0.0, Mock(state="", msg="")
        w.cam = sight.View()
        w.cam.fx = w.cam.fy = 600.0
        w.cam.cx, w.cam.cy = 320.0, 240.0
        w.cam.points_ground, w.cam.depth_at_box = lambda d: np.zeros((0, 3), np.float32), lambda d, b: 2.0
        kp = np.zeros((17, 3))
        kp[5:13, 2] = .9
        w.detector = Mock(return_value=[dict(box=np.array([300, 100, 340, 400.0]), score=.9, kp=kp)])
        img, depth = np.zeros((480, 640, 3), np.uint8), np.zeros((480, 640), np.float32)
        w._process(img, depth, 1.0, False)
        a = w.snap
        self.assertIsNone(a["seen"])
        w.watch()
        w._process(img, depth, 1.0, False)
        b = w.snap
        self.assertEqual(len(b["seen"]["list"]), 1)
        for k in set(a) - {"seen", "pts", "obs_xy"}:
            self.assertEqual(a[k], b[k], k)


    def test_a_plant_is_nobody(self):
        self.assertTrue(is_body(dict(kp=np.c_[np.zeros((17, 2)), [.9] * 5 + [.1] * 12])))
        self.assertFalse(is_body(dict(kp=np.c_[np.zeros((17, 2)), [.9, .7, .55] + [.2] * 14])))


if __name__ == "__main__":
    unittest.main()
