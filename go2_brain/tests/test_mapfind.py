import json
import math
import os
import sys
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import gridnav
import mapfind
import walls
import wander


def world(T=(0., 0., 0.), part=None):
    """A room of 6 x 4 m with a few things in it, in the numbers of T."""
    q = [(x, y) for x in np.arange(0, 6, .04) for y in (0., 4.)] + [(x, y) for y in np.arange(0, 4, .04) for x in (0., 6.)]
    q += [(x, 1.2) for x in np.arange(0, 1.7, .04)] + [(4.3, y) for y in np.arange(2.6, 4, .04)]
    q += [(2.5 + dx, 2.8 + dy) for dx in np.arange(0, .5, .04) for dy in (0., .3)]
    q += [(x, .8 + (x - 3.2) * .6) for x in np.arange(3.2, 4.8, .03)] + [(1.2, y) for y in np.arange(2.2, 3.1, .04)]
    f = [(x, y) for x in np.arange(.15, 5.9, .04) for y in np.arange(.15, 3.9, .04)]
    g = gridnav.GridMap()
    g._keep_inside(0., 0.)
    g.ground_z, g.src = -.3, "lidar"
    for pts, wall in ((f, False), (q, True)):
        for p in pts:
            if part and not part(*p):
                continue
            i, j = g.cell(*mapfind.apply(T, p))
            g.known[i, j] = True
            g.ev[i, j] = 6. if wall else g.ev[i, j]
    return g


T = (1.3, -2.1, 2.2)                        # the old numbers -> the new ones


class FindTest(unittest.TestCase):
    def test_finds_shift_and_turn(self):
        at = mapfind.apply(T, (3., 2., .3))
        r, v, other = mapfind.Old(mapfind.copy_map(world())).find(mapfind.copy_map(world(T, lambda x, y: x > 1.5)), at)
        off = mapfind.apply(r, at)
        self.assertLess(math.hypot(off[0] - 3., off[1] - 2.), .06)
        self.assertLess(abs(gridnav.wrap(off[2] - .3)), math.radians(1.5))
        self.assertGreater(v, mapfind.GOOD)

    def test_two_places_alike_are_refused(self):
        g = gridnav.GridMap()                                          # an empty rectangle: turned by 180 deg it is the same
        g._keep_inside(0., 0.)
        i, j = g.cell(0., 0.)
        g.known[i:i + 100, j:j + 60] = True
        for s in ((i, slice(j, j + 60)), (i + 99, slice(j, j + 60)), (slice(i, i + 100), j), (slice(i, i + 100), j + 59)):
            g.ev[s] = 6.
        f = mapfind.Finder(g, None)
        for k in range(3):
            f.start(g, (1. + k, 1., 0.), k * 40.)()
        self.assertIsNone(f.result)

    def test_wants_the_same_answer_twice_but_the_charger_once(self):
        new = world(T)
        f = mapfind.Finder(world(), (1., 3., 0.))
        f.start(new, mapfind.apply(T, (3., 2., 0.)), 0.)()
        self.assertIsNone(f.result)
        f.start(new, mapfind.apply(T, (4., 1., 1.)), 10.)()
        self.assertIsNotNone(f.result)
        f = mapfind.Finder(world(), (1., 3., 0.))
        f.start(new, mapfind.apply(T, (1., 3., 0.)), 0., mapfind.apply(T, (1.05, 2.95, .1)))()
        self.assertIsNotNone(f.result)

    def looks(self, *looks, wall=.95):
        """(place, score, score of the next best, where the robot is) one after the other -> the look that settled it, or None"""
        f = mapfind.Finder(world(), (1., 3., 0.))
        it = iter(looks)
        f.old = SimpleNamespace(find=lambda m, at, hint=None, never=(): next(it)[:3], on_wall=lambda T, m: wall)
        for k, q in enumerate(looks):
            f.start(world(T), q[3] + (0.,), k * 10.)()
            if f.result is not None:
                return k + 1

    def test_many_looks_that_agree_make_up_for_a_low_score(self):
        look = lambda k, v=.55, other=.38, t=(1., 2., .5), step=.5: (t, v, other, (k * step, 0.))
        self.assertEqual(self.looks(*[look(k) for k in range(12)]), mapfind.SAME_N)
        self.assertIsNone(self.looks(*[look(k, step=.05) for k in range(12)]))                    # always from the same spot
        self.assertIsNone(self.looks(*[look(k, other=.47) for k in range(12)]))                   # another place is nearly as good
        self.assertIsNone(self.looks(*[look(k, v=.4, other=.1) for k in range(12)]))              # does not fit at all
        self.assertIsNone(self.looks(*[look(k, t=(1. + (k % 4 == 3), 2., .5)) for k in range(12)]))      # now here, now there
        self.assertIsNone(self.looks(*[look(k) for k in range(60)], wall=.80))                    # patience does not make it right

    def test_walls_on_ground_it_knows(self):
        """A right place fits even if only a part was known; walls it cannot know do not count against it."""
        old = mapfind.Old(mapfind.copy_map(world(part=lambda x, y: x < 3.)))
        new = mapfind.copy_map(world(T))
        self.assertGreater(old.on_wall(mapfind.inverse(T), new), .97)
        wrong = mapfind.apply(mapfind.inverse(T), (.5, .6, .4))
        self.assertLess(old.on_wall(wrong, new), mapfind.ON_WALL)
        self.assertEqual(old.on_wall((40., 40., 0.), new), 0.)                                    # nowhere near: no proof

    def test_charger_was_moved(self):
        new, f = world(T), mapfind.Finder(world(), (1., 3., 0.))
        for k, p in enumerate(((3., 2., 0.), (4., 1., 1.))):
            f.start(new, mapfind.apply(T, p), k * 10., mapfind.apply(T, (5., 1., 2.)))()
        off = mapfind.apply(f.result, mapfind.apply(T, (3., 2., 0.)))
        self.assertLess(math.hypot(off[0] - 3., off[1] - 2.), .06)

    def test_merge_takes_the_new_over_the_old(self):
        back = mapfind.between(T, (0., 0., 0.))
        old, new = world(part=lambda x, y: x < 4.), world(T, lambda x, y: x > 2.)
        gone, came = old.cell(2.5, 2.8), old.cell(5., 2.)
        i, j = new.cell(*mapfind.apply(T, (2.5, 2.8)))
        new.ev[i - 3:i + 4, j - 3:j + 4] = 0.                                       # taken away since
        self.assertTrue(old.occupied()[gone])
        self.assertFalse(old.known[came])
        mapfind.merge(old, new, back)
        self.assertFalse(old.occupied()[gone])
        self.assertTrue(old.known[came])
        self.assertTrue(old.occupied()[old.cell(0.01, 2.)] or old.occupied()[old.cell(-.01, 2.)])      # only on the old one
        k = old.occupied()[old.cell(3., -.3)[0], old.cell(0, -.3)[1]:old.cell(0, .3)[1]].sum()
        self.assertLessEqual(k, 2)                                                  # one wall, not two beside each other


class RestartTest(unittest.TestCase):
    """The files, over a restart."""

    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.old = wander.MAP_DIR, wander.MAP_FILE
        wander.MAP_DIR, wander.MAP_FILE = self.dir.name, os.path.join(self.dir.name, "last.npz")
        world().save(wander.MAP_FILE)
        with open(os.path.join(self.dir.name, "dock.json"), "w") as f:
            json.dump(dict(x=1., y=3., yaw=0., src="lidar"), f)

    def tearDown(self):
        wander.MAP_DIR, wander.MAP_FILE = self.old
        self.dir.cleanup()

    def controller(self):
        a = SimpleNamespace(sim=False, auto=False, speed=.3, manual_speed=.5, fresh_map=False, no_camera=True)
        c = wander.Controller(a, Mock(motion_mode=Mock(return_value="?")))
        c._in_background = lambda job: job()
        c.log = c.pad.log = lambda m: None
        return c

    def misfit(self, c):
        c.grid.match_score = lambda *a: .2
        c._verify_map(None, (0., 0., 0., "lidar"))
        del c.grid.match_score

    def test_map_and_charger_survive(self):
        c = self.controller()
        self.misfit(c)
        self.assertIsNone(c.pad.pose)
        self.assertIsNotNone(c.finder)
        c = self.controller()                                           # restarted again before it was found
        self.assertEqual(c.finder.pad, (1., 3., 0.))
        c.grid.__dict__.update(world(T).__dict__)
        for k, p in enumerate(((3., 2., 0.), (4., 1., 1.), (4., 1., 1.))):
            c._find_map(mapfind.apply(T, p) + ("lidar",), 100. + k * 10)
        self.assertIsNone(c.finder)
        self.assertEqual(c.pad.pose, (1., 3., 0.))
        here = c.lock_map.pose(mapfind.apply(T, (4., 1., 1.)))
        self.assertLess(math.hypot(here[0] - 4., here[1] - 1.), .06)
        self.assertTrue(os.path.exists(os.path.join(self.dir.name, "aside.npz")))       # not proved yet
        c.pad.since = 200.
        c._check_joined(True, 204.)
        self.assertIsNone(c.joined)
        self.assertFalse(os.path.exists(os.path.join(self.dir.name, "aside.npz")))
        self.assertTrue(os.path.exists(os.path.join(self.dir.name, "dock.json")))

    def test_map_without_a_charger_does_not_push_out_the_one_with(self):
        c = self.controller()
        self.misfit(c)
        world().save(wander.MAP_FILE)
        c = self.controller()
        self.misfit(c)
        self.assertEqual(c.finder.pad, (1., 3., 0.))

    def test_taken_apart_when_the_charger_is_not_there(self):
        c = self.controller()
        self.misfit(c)
        c.grid.__dict__.update(world(T, lambda x, y: x > 1.5).__dict__)
        before, at = c.grid.known.sum(), mapfind.apply(T, (4., 1., 1.))
        c.finder.result = mapfind.inverse(T)
        c._find_map(at + ("lidar",), 100.)
        self.assertGreater(c.grid.known.sum(), before)
        self.assertEqual(c.pad.pose, (1., 3., 0.))
        c.home = Mock(active=lambda: True, phase="wait", rounds=1)
        c._check_joined(False, 200.)
        self.assertIsNotNone(c.joined)
        c.home.rounds = 2                                               # one more round of tries: nothing there either
        c._check_joined(False, 300.)
        self.assertEqual(c.grid.known.sum(), before)
        self.assertTrue(np.allclose(c.lock_map.fix, 0., atol=1e-9))
        self.assertIsNone(c.pad.pose)
        self.assertEqual((c.home.phase, c.auto), ("failed", True))
        for k in range(3):                                              # the same place is not taken again ...
            c.home = None
            c._find_map(at + ("lidar",), 310. + k * 40)
        self.assertIsNotNone(c.finder)
        for k in range(3):                                              # ... for ten minutes
            c._find_map(at + ("lidar",), 1000. + k * 40)
        self.assertIsNone(c.finder)

    def test_reset_drops_the_old_map(self):
        c = self.controller()
        self.misfit(c)
        c.reset_map()
        self.assertIsNone(c.finder)
        self.assertIsNone(self.controller().finder)

    def test_reset_forgets_the_charger_and_does_not_go_on_to_it(self):
        c = self.controller()
        c.pad.move((1., 2., 0.), "lidar")
        c.home = Mock(active=Mock(return_value=True))
        with patch.object(c, "_home_cancel") as stop:
            c.reset_map()
        stop.assert_called_once()
        self.assertIsNone(c.pad.pose)
        self.assertIsNone(self.controller().pad.pose)                       # also after the next start

    def test_a_fresh_map_keeps_its_own_lines_and_not_the_old_ones(self):
        old = self.controller()
        old.walls.add((5., 5., 0.))
        old.pad.move((1., 2., 0.), "lidar")
        old._save_map()
        a = SimpleNamespace(sim=False, auto=False, speed=.3, manual_speed=.5, fresh_map=True, no_camera=True)
        c = wander.Controller(a, Mock(motion_mode=Mock(return_value="?")))
        self.assertEqual((c.walls.lines, c.pad.pose), ([], None))
        self.assertEqual(len(walls.Walls(old.walls.path).lines), 1)          # nothing lost by a mere start
        c._save_map()
        n = self.controller()
        self.assertEqual((n.walls.lines, n.pad.pose), ([], None))            # the new map comes without the old place
        c.walls.add((0., 0., 0.))
        self.assertEqual(self.controller().walls.lines, c.walls.lines)       # a line drawn on the fresh map stays
        self.assertEqual(len([f for f in os.listdir(wander.MAP_DIR) if f.endswith("_walls.json")]), 1)

    def thing(self, x, y):
        return dict(k="table", legs=True, n=9, empty=0, look=-1e9, x=x, y=y, a=0., l=1., w=.6)

    def test_lost_twice_lines_and_things_stay_with_their_own_map(self):
        """The older map knows the charger and waits on. The new one is given up: its lines must not turn up on the older map in wrong numbers."""
        for how in ("lost", "misfit"):
            c = self.controller()
            c.walls.add((1., 1., 0.)); c.things.things = [self.thing(1., 1.)]
            self.misfit(c)
            mine = list(c.walls.old)
            self.assertEqual((len(mine), len(c.things.old)), (1, 1))
            c.walls.add((9., 9., 0.)); c.things.things = [self.thing(9., 9.)]
            if how == "lost":
                c._lost(10.)
            else:
                world().save(wander.MAP_FILE)
                self.misfit(c)
            self.assertEqual((c.walls.lines, c.walls.old), ([], mine), how)
            self.assertEqual((c.things.things, [t["x"] for t in c.things.old]), ([], [1.]), how)
            c.reset_map()
            self.assertEqual((c.walls.old, c.things.old), ([], []))
            self.tearDown(); self.setUp()

    def test_clear_map_forgets_the_things_also_after_a_restart(self):
        c = self.controller()
        c.things.things = [self.thing(1., 1.)]
        c.things.save()
        c.reset_map()
        self.assertEqual(c.things.things, [])
        with open(os.path.join(wander.MAP_DIR, "things.json")) as f:
            self.assertEqual(json.load(f), {"things": [], "old": [], "names": 2})

    def test_a_fresh_map_does_not_get_the_old_things_back(self):
        old = self.controller()
        old.things.things = [self.thing(5., 5.)]
        old.things.save()
        a = SimpleNamespace(sim=False, auto=False, speed=.3, manual_speed=.5, fresh_map=True, no_camera=True)
        c = wander.Controller(a, Mock(motion_mode=Mock(return_value="?")))
        self.assertEqual(c.things.things, [])
        c.things.things, c.things.dirty = [self.thing(2., 2.)], True
        self.assertFalse(c.things.due(1e9))                                  # not before the new map itself is on the disk
        c.grid.__dict__.update(world().__dict__)
        c._save_map()
        self.assertEqual([t["x"] for t in self.controller().things.things], [2.])
        self.assertEqual(len([f for f in os.listdir(wander.MAP_DIR) if f.endswith("_things.json")]), 1)

    def test_not_while_going_home(self):
        c = self.controller()
        self.misfit(c)
        c.finder.result, c.home = (0., 0., 0.), Mock(active=lambda: True)
        c._find_map((0., 0., 0., "lidar"), 1.)
        self.assertIsNotNone(c.finder)

    def test_the_map_from_before_the_jump_is_looked_for(self):
        c = self.controller()
        c.walls.add((1., 1., 0.))
        c.pad.move((1., 3., 0.), "lidar")
        before = world()
        c.trust = mapfind.Trust()                                             # too young a map: it has no copy at all
        c._lost(10., before)
        self.assertIs(c.finder.grid, before)
        self.assertEqual((c.finder.pad, c.pad.pose, len(c.walls.old)), ((1., 3., 0.), None, 1))
        self.assertFalse(os.path.exists(wander.MAP_FILE))                     # a restart must not take it for the map of this place
        self.assertEqual(self.controller().finder.pad, (1., 3., 0.))          # but goes on looking for the place on it

    def test_carried_before_the_join_was_proved(self):
        """Not the join was wrong: the same old map again, with its lines, and the place on it is not ruled out."""
        c = self.controller()
        c.walls.add((1., 1., 0.))
        self.misfit(c)
        c.grid.__dict__.update(world(T, lambda x, y: x > 1.5).__dict__)
        f, c.finder.result = c.finder, mapfind.inverse(T)
        c._find_map(mapfind.apply(T, (4., 1., 1.)) + ("lidar",), 100.)
        lines = list(c.walls.lines)
        self.assertEqual(len(lines), 1)
        self.assertGreater(self.controller().grid.known.sum(), 0.9 * c.grid.known.sum())      # the joined map is on the disk at once, like its charger
        c._lost(200., world())
        self.assertIsNone(c.joined)
        self.assertIs(c.finder.grid, f.grid)
        self.assertEqual((c.finder.pad, c.finder.wrong, c.walls.old, c.walls.lines), ((1., 3., 0.), [], lines, []))

    def test_after_many_looks_it_goes_on_looking_only_less_often(self):
        f = mapfind.Finder(world(), None)
        f.t, f.at, f.tries = 100., (0., 0.), f.TRIES
        self.assertFalse(f.due((5., 5., 0.), 110., False))
        self.assertTrue(f.due((5., 5., 0.), 131., False))


class TrustTest(unittest.TestCase):
    def walk(self, off, n=25):
        g = world()
        trust = mapfind.Trust(g)
        i, j = np.nonzero(g.ev > 3)
        w = np.stack([g.ox + (i + .5) * gridnav.RES, g.oy + (j + .5) * gridnav.RES], 1)
        for k in range(n):
            p = (2. + k * .08, 1.9, .1 * k)                             # where it really is
            q = w[np.hypot(*(w - p[:2]).T) < 3.5]
            c, s = np.cos(off[2]), np.sin(off[2])
            d = q - p[:2]
            pts = np.stack([p[0] + off[0] + c * d[:, 0] - s * d[:, 1], p[1] + off[1] + s * d[:, 0] + c * d[:, 1], np.zeros(len(d))], 1)
            if trust.check(pts, (p[0] + off[0], p[1] + off[1], p[2] + off[2]), g, k * 1.1):
                return k
        return None

    def test_quiet_when_in_place_or_slightly_off(self):
        self.assertIsNone(self.walk((0., 0., 0.)))
        self.assertIsNone(self.walk((.10, -.08, math.radians(3))))

    def test_notices_another_place(self):
        k = self.walk((.9, .6, 1.2))
        self.assertIsNotNone(k)
        self.assertLess(k, 15)

    def test_a_place_seen_only_from_afar_is_not_judged(self):
        g = world()
        g.trail = [(5.5, 3.5), (5.4, 3.4)]                             # it never walked where it is now
        t = mapfind.Trust(g)
        pts = np.random.RandomState(1).uniform(0, 4, (400, 3)) * (1, 1, 0)
        self.assertFalse(any([t.check(pts, (2. + .1 * k, 1.9, 0.), g, k * 1.1) for k in range(20)]))
        self.assertIsNone(t.fit)

    def test_no_renewal_right_after_a_pause_or_a_poor_fit(self):
        g = world()
        t = mapfind.Trust(g)
        first, none = t.old, np.zeros((5, 3))
        t.check(none, (2., 1.9, 0.), g, 100.)                          # docking took 100 s: look first
        self.assertIs(t.old, first)
        t.recent = 0.7
        for k in range(40):
            t.check(none, (2., 1.9, 0.), g, 101. + k)
        self.assertIs(t.old, first)
        t.recent = 0.95
        t.check(none, (2., 1.9, 0.), g, 142.)
        self.assertIs(t.old, first)                                    # carried just now? some looks have to fit first
        t.moves += t.PROOF
        t.check(none, (2., 1.9, 0.), g, 144.)
        self.assertIsNot(t.old, first)

    def test_a_new_map_is_not_judged(self):
        t = mapfind.Trust()
        self.assertFalse(t.check(np.zeros((300, 3)), (2., 1.9, 0.), world(), 0.))
        self.assertIsNone(t.fit)


class DoubtTest(unittest.TestCase):
    def looks(self, fit, n=200):
        bad = 0.
        for k in range(1, n + 1):
            bad = mapfind.Trust.doubt(bad, fit)
            if bad > mapfind.Trust.SURE:
                return k

    def test_small_doubts_fade_and_big_ones_do_not(self):
        self.assertIsNone(self.looks(.74))                      # in place, a few crooked walls on the map: simulated, 34 looks and he gave up his map
        self.assertLessEqual(self.looks(.68), 13)               # carried: the best fit that was seen
        self.assertLessEqual(self.looks(.5), 4)


class JumpTest(unittest.TestCase):
    """Put down somewhere else, on a map only seconds old: Trust says nothing there."""
    def scan(self, g, at, believed, extra=None):
        i, j = np.nonzero(g.ev > 3)
        w = np.stack([g.ox + (i + .5) * gridnav.RES, g.oy + (j + .5) * gridnav.RES], 1)
        q = w[np.hypot(*(w - at[:2]).T) < 3.8] if extra is None else np.concatenate([w[np.hypot(*(w - at[:2]).T) < 3.8], extra])
        T = mapfind.between(at, believed)
        return np.array([mapfind.apply(T, p) + (0.,) for p in q])

    def looks(self, places, crowd=False):
        """places: (where it is, where it thinks it is) each second. -> number of the look that noticed, the map it kept."""
        g, jump, r = world(), mapfind.Jump(), np.random.RandomState(3)
        for k, (at, believed) in enumerate(places):
            people = None
            if crowd:
                a, d = r.uniform(0, 6.28, 6), r.uniform(.6, 1.3, 6)
                people = np.array([(at[0] + d_ * math.cos(a_) + .2 * math.cos(b), at[1] + d_ * math.sin(a_) + .2 * math.sin(b)) for a_, d_ in zip(a, d) for b in np.arange(0, 6.28, .4)])
            if jump.check(self.scan(world(), at, believed, people), believed, g, k * 1.1):
                return k, jump
        return None, jump

    def test_walking_and_turning_is_no_jump(self):
        self.assertIsNone(self.looks([((2. + .2 * k, 1.9, .5 * k),) * 2 for k in range(12)])[0])

    def test_people_round_him_are_no_jump(self):
        self.assertIsNone(self.looks([((2. + .1 * k, 1.9, .2 * k),) * 2 for k in range(15)], crowd=True)[0])

    def test_carried_is_noticed_within_seconds_and_the_map_from_before_is_kept(self):
        here, there = (2., 1.9, 0.), (4.9, 2.9, 2.)
        k, jump = self.looks([(here, here)] * 5 + [(there, here)] * 10)
        self.assertEqual(k, 5 + mapfind.Jump.LOOKS - 1)
        self.assertEqual(jump.made, 4 * 1.1)

    def test_since_when_nobody_carried_him(self):
        """This overrules Trust, so it must never hide a carry."""
        here, there = (2., 1.9, 0.), (4.9, 2.9, 2.)
        jump = self.looks([((2. + .1 * k, 1.9, .2 * k),) * 2 for k in range(15)])[1]
        self.assertEqual(jump.since, 0.)                                       # every look fitted
        g, last = world(), (3.4, 1.9, 2.8)
        for t, at in ((16.5, there), (17.6, there)):
            jump.check(self.scan(g, at, last), last, g, t)
            self.assertGreater(jump.since, t)                                  # not even one look there counts
        jump = self.looks([(here, here)] * 5)[1]
        jump.check(self.scan(g, there, (9., 9., 0.)), (9., 9., 0.), g, 6.)       # too far away to compare: nobody knows
        self.assertEqual(jump.since, 6.)
        self.assertGreater(mapfind.Trust.KNOWS, .7)                            # 0.68: the best fit seen after a carry

    def test_no_look_for_a_while_is_no_jump_but_a_short_pause_does_not_hide_one(self):
        g, here = world(), (2., 1.9, 0.)
        for pause, found in ((20., True), (60., False)):
            jump = mapfind.Jump()
            jump.check(self.scan(g, here, here), here, g, 0.)
            got = [jump.check(self.scan(g, (4.9, 2.9, 2.), here), here, g, pause + 1.1 * k) for k in range(4)]
            self.assertEqual(any(got), found)


if __name__ == "__main__":
    unittest.main()
