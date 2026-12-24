"""Things stay on the map while they seem to be there. No robot, no camera."""
import json
import math
import os
import tempfile
import unittest

import numpy as np

import mapfind
import scene
from gridnav import GridMap, MapLock, wrap
from memory import Memory
from tests.test_scene import world

FREE, POSE = (lambda x, y: True), (0.0, 0.0, 0.0)


def chair(x=2.0, y=0.0, k="chair", l=.5, w=.5, named=True):
    return dict(k=k, x=x, y=y, a=0.0, l=l, w=w, named=named)


def around(*things):
    """Free floor but for these things, as the LiDAR sees it."""
    return lambda x, y: not any(abs(x - t["x"]) < t["l"] / 2 + .05 and abs(y - t["y"]) < t["w"] / 2 + .05 for t in things)


def run(m, t0, n, things, pose=POSE, free=FREE, **k):
    out = []
    for i in range(n):
        out.append(m.look(t0 + i, things, pose, free, **k))
    return out


class StayTest(unittest.TestCase):
    def setUp(self):
        self.m = Memory()
        run(self.m, 0, 5, [chair()], free=around(chair()))

    def test_it_stays_when_he_does_not_see_it_any_more(self):
        self.assertEqual(len(self.m.things), 1)
        for pose, free in ((POSE, around(chair())), ((0, 0, math.pi), FREE), ((-4, 0, 0), FREE)):       # the model misses it; behind him; far away
            for out in run(self.m, 100, 40, [], pose, free):
                self.assertEqual([t["k"] for t in out], ["chair"])

    def test_something_stands_in_between(self):
        self.assertEqual(len(run(self.m, 100, 40, [], free=lambda x, y: not .9 < x < 1.1)[-1]), 1)

    def test_it_goes_after_several_looks_at_the_empty_place(self):
        n = [len(o) for o in run(self.m, 100, 20, [])]
        self.assertEqual(n[:8], [1] * 8)                                    # not at the first look
        self.assertEqual(n[-1], 0)
        self.assertEqual(sorted(n, reverse=True), n)                        # and it does not blink
        run(self.m, 200, 5, [chair()], free=around(chair()))
        run(self.m, 300, 6, [])                                             # a few empty looks, then he sees it again: from the start
        run(self.m, 306, 1, [chair()])
        self.assertEqual(len(run(self.m, 310, 6, [])[-1]), 1)

    def test_no_lidar_no_forgetting(self):
        self.assertEqual(len(run(self.m, 100, 40, [], fresh=False)[-1]), 1)

    def test_a_moved_thing_is_there_once(self):
        new = chair(3.2, .9)
        for out in run(self.m, 100, 10, [new], free=around(new)):
            self.assertEqual([(t["k"], t["x"], t["y"]) for t in out], [("chair", 3.2, .9)])
        self.assertEqual(len(self.m.things), 1)

    def test_two_chairs_are_two(self):
        two = [chair(), chair(2.0, .7)]
        self.assertEqual(len(run(self.m, 100, 10, two, free=around(*two))[-1]), 2)
        self.assertEqual(len(run(self.m, 120, 10, two[:1], free=around(*two))[-1]), 2)

    def test_no_trembling(self):
        rng, seen = np.random.default_rng(1), set()
        for i in range(200):
            t = chair(2 + rng.normal(0, .04), rng.normal(0, .04), l=.5 + rng.normal(0, .04))
            out = self.m.look(100 + i, [t] if i % 3 else [], POSE, around(chair()))
            seen.add(tuple((q["x"], q["y"], q["l"]) for q in out))
        self.assertLessEqual(len(seen), 3)

    def test_something_else_stands_there_now(self):
        plant = chair(k="plant")
        out = run(self.m, 100, 20, [plant], free=around(plant))
        self.assertTrue(all(len(o) == 1 for o in out))                      # never both
        self.assertEqual(out[-1][0]["k"], "plant")

    def test_a_screen_on_a_table_and_a_chair_under_it(self):
        L = [chair(k="table", l=1.4, w=.8), chair(k="screen", l=1.0, w=.12), chair(2.3, .2)]
        m = Memory()
        self.assertEqual(sorted(t["k"] for t in run(m, 0, 20, L, free=around(*L))[-1]), ["chair", "screen", "table"])

    def test_floor_under_a_table_is_no_empty_place(self):
        m, t = Memory(), chair(k="table", l=1.4, w=.8, named=False)
        legs = [chair(2 + i * .67, j * .37, l=.02, w=.02) for i in (-1, 1) for j in (-1, 1)]
        run(m, 0, 12, [t], free=around(*legs))
        self.assertEqual(len(run(m, 100, 40, [], free=around(*legs))[-1]), 1)
        self.assertEqual(len(run(m, 200, 40, [])[-1]), 0)


class WhatIsKeptTest(unittest.TestCase):
    def test_no_people_no_unknown_shapes(self):
        m = Memory()
        run(m, 0, 60, [chair(k=k) for k in ("object", "post", "animal")])
        run(m, 100, 60, [chair(k="bag"), chair(named=False)], people=[(2.1, .1)])        # what somebody carries, and his legs
        self.assertEqual(m.things, [])

    def test_four_legs_have_to_stay_longer(self):
        m = Memory()
        run(m, 0, 9, [chair(named=False)])
        self.assertEqual(m.things, [])
        run(m, 9, 1, [chair(named=False)])
        self.assertEqual(len(m.things), 1)

    def test_not_too_many(self):
        m = Memory(os.path.join(tempfile.mkdtemp(), "things.json"))
        for r in range(4):
            L = [chair(1.0 * i, 1.0 * j + 30 * r) for i in range(6) for j in range(6)]
            run(m, 10 * r, 5, L, free=around(*L))
        m.save()
        self.assertEqual(len(m.things), m.MOST)
        self.assertLess(os.path.getsize(m.path), 10_000)


class DiskTest(unittest.TestCase):
    def setUp(self):
        self.path = os.path.join(tempfile.mkdtemp(), "maps", "things.json")
        self.m = Memory(self.path)
        run(self.m, 0, 5, [chair()], free=around(chair()))

    def test_across_a_restart(self):
        self.assertTrue(self.m.due(1e9))
        self.m.save()
        self.assertFalse(self.m.due(1e9))
        with open(self.path) as f:
            d = json.load(f)
        self.assertEqual(set(d["things"][0]), set("xyalwkn") | {"legs"})
        wait = [True]
        m = Memory(self.path, hold=lambda: wait[0])
        self.assertEqual(run(m, 0, 20, [])[-1], [])                         # not sure yet that this is the right map: nothing shown, nothing forgotten
        wait[0] = False
        self.assertEqual([(t["k"], t["x"]) for t in m.look(30, [], POSE, around(chair()))], [("chair", 2.0)])

    def test_a_broken_file(self):
        self.m.save()
        with open(self.path) as f:
            good = f.read()
        for bad in ("", good[:40], "[]", good.replace('"chair"', '"person"'), good.replace("2.0", "NaN"), '{"things": [1], "old": []}'):
            with open(self.path, "w") as f:
                f.write(bad)
            self.assertEqual(Memory(self.path).things, [], bad)

    def test_nowhere_to_write(self):
        said = []
        m = Memory("/proc/no/things.json", said.append)
        run(m, 0, 5, [chair()])
        m.save()
        self.assertEqual((len(said), m.dirty), (1, True))


class OtherMapTest(unittest.TestCase):
    T = (1.3, -2.1, 2.2)

    def test_carried_and_found_again(self):
        m = Memory()
        run(m, 0, 5, [chair()], free=around(chair()))
        m.lost()
        self.assertEqual((m.things, len(m.old)), ([], 1))
        inv = mapfind.inverse(self.T)                                        # the new numbers -> the old ones
        x, y, a = mapfind.apply(self.T, (2.0, 0.0, 0.0))[:3]
        run(m, 10, 5, [dict(chair(x, y), a=a), chair(9, 9)])
        m.move(inv)
        m.found()
        self.assertEqual(len(m.things), 2)                                   # the chair both maps know, once, and the new one
        self.assertAlmostEqual(m.things[0]["x"], 2.0)
        self.assertAlmostEqual(m.things[0]["y"], 0.0)

    def test_a_map_that_is_thrown_away(self):
        m = Memory()
        run(m, 0, 5, [chair()], free=around(chair()))
        m.lost()
        run(m, 10, 5, [chair(5, 5)])
        m.lost(keep=False)                                                   # the older map waits on, with its own things
        self.assertEqual([o["x"] for o in m.old], [2.0])

    def test_another_odometry(self):
        s, g = scene.Scene(), world()
        g.version = 500
        run(s.memory, 0, 5, [chair()], free=around(chair()))
        s.look(0.0, g)
        self.assertEqual(len(s.memory.things), 1)
        g.version = 40
        s.look(1.0, g)
        self.assertEqual(s.memory.things, [])


class DriftTest(unittest.TestCase):
    def test_things_keep_their_place_while_the_drift_is_taken_out(self):
        """The odometry turns 7 deg a minute, as measured on 2026-12-23. gridnav.MapLock corrects the pose and leaves the map: so things stay where they are."""
        rng = np.random.default_rng(3)
        wall = np.array([(x, y) for x in np.arange(0, 7, .04) for y in (0., 5.)] + [(x, y) for y in np.arange(0, 5, .04) for x in (0., 7.)]
                        + [(5 + i * .04, 3.5 + j * .04) for i in range(12) for j in range(12)])
        floor = rng.uniform((.1, .1), (6.9, 4.9), (6000, 2))
        g = GridMap()
        lk, m, at, last = MapLock(g, lambda s: None), Memory(), [], 0.0
        for k in range(1500):                                                # 5 minutes, five pictures a second
            t, w = k * .2, 2 * math.pi * k * .2 / 40
            true = 3 + 1.2 * math.cos(w), 2.5 + 1.0 * math.sin(w), wrap(w + math.pi / 2)
            D = (0.0, 0.0, math.radians(-7) * t / 60)                        # map -> odometry
            P = np.concatenate([np.c_[wall, rng.uniform(-.1, .3, len(wall))], np.c_[floor[k % 3::3], np.full(2000, -.3)]])
            P = P[np.hypot(P[:, 0] - true[0], P[:, 1] - true[1]) < 5]
            c, s = math.cos(D[2]), math.sin(D[2])
            Q = np.c_[c * P[:, 0] - s * P[:, 1], s * P[:, 0] + c * P[:, 1], P[:, 2]].astype(np.float32)
            raw = mapfind.apply(D, true) + ("lidar",)
            pts, pose = lk.points(Q), lk.pose(raw)
            lk.update(pts, pose, t)
            g.update(pts, pose, t)
            if k % 5 == 0:                                                   # the camera sees a chair, relative to him
                dx, dy = 5.25 - true[0], 3.75 - true[1]
                f, l = math.cos(true[2]) * dx + math.sin(true[2]) * dy, -math.sin(true[2]) * dx + math.cos(true[2]) * dy
                if f > .5 and abs(l) < f:
                    x, y = scene.Scene.at(g.pose, f, l)
                    m.look(t, [chair(x, y)], g.pose, lambda *q: False)
                    at.append((m.things[0]["x"], m.things[0]["y"]) if m.things else None)
        turned = abs(math.degrees(lk.fix[2]))
        self.assertGreater(turned, 25)                                       # that much was taken out
        self.assertEqual(len(m.things), 1)
        first = next(q for q in at if q is not None)
        print("drift taken out %.0f deg, chair moved %.2f m on the map" % (turned, math.hypot(at[-1][0] - first[0], at[-1][1] - first[1])))
        self.assertLess(math.hypot(at[-1][0] - first[0], at[-1][1] - first[1]), .25)


if __name__ == "__main__":
    unittest.main()
