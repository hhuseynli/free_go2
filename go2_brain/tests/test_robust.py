"""What the 2026-12-22 recordings and the office simulation taught: lens, drift, tight places, stray points."""
import math
import os
import sys
import unittest
from unittest.mock import Mock

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import dock
import dock_line as dl
import gridnav
import nav


class LensTest(unittest.TestCase):
    def test_taught_spot_agrees_with_the_lidar(self):
        """dock_teach.json: LiDAR measured the wall +2.7 deg; without the lens the tag said -1.1."""
        tag = {"corners": [[640.5, 772.4], [961.2, 777.4], [963.4, 455.8], [643.4, 452.6]], "img": [1920, 1080], "cx": 801.7, "side": 320.6}
        _, l, yaw = dock.tag_view(tag)[:3]
        self.assertAlmostEqual(yaw, 2.7, delta=1.5)
        self.assertTrue(dl.ok_on_pad(l, yaw))


class TurnerTest(unittest.TestCase):
    def test_learns_how_far_it_rolls_on(self):
        """A robot that reacts 0.4 s late: the first turn overshoots, later ones do not."""
        t, yaw, now, rate = dl.Turner(), 0.0, 0.0, [0.0] * 4
        errs = []
        for goal in (1.2, 0.2, 1.4, 0.1):
            for _ in range(300):
                now += .1
                w = t.step(now, yaw, goal - yaw, math.radians(5))
                if w is None:
                    break
                rate.append(w)
                yaw += rate.pop(0) * .1
            self.assertIsNone(w)
            errs.append(abs(goal - yaw))
        self.assertLess(max(errs), math.radians(6))
        self.assertGreater(t.coast, math.radians(7))

    def test_notices_that_it_does_not_turn(self):
        t = dl.Turner()
        for i in range(40):
            t.step(i * .1, 0.0, 1.0, .1)
        self.assertTrue(t.stuck)


def walls(segments, step=.02):
    out = []
    for x0, y0, x1, y1 in segments:
        n = max(2, int(math.hypot(x1 - x0, y1 - y0) / step))
        out.append(np.stack([np.linspace(x0, x1, n), np.linspace(y0, y1, n)], 1))
    return np.concatenate(out)


ROOM = walls([(-2, -2, 3, -2), (3, -2, 3, 1), (3, 1, 1, 1), (1, 1, 1, 2), (1, 2, -2, 2), (-2, 2, -2, -2)])


class MapLockTest(unittest.TestCase):
    def standing(self, rate, secs, gyro=0., vx=0., lk=None, yaw=0., t0=0.):
        """rate: how fast the odometry turns, gyro: how fast the robot really turns (rad/s) -> (lock, heading on the map, odometry)"""
        lk, g = lk or gridnav.MapLock(gridnav.GridMap(), Mock()), np.random.default_rng(1)
        for k in range(int(secs * 10)):
            yaw += (rate + gyro) * .1
            lk.stand((2., -1., yaw), (vx, 0., gyro + g.normal(0, .01)), t0 + k * .1)
        return lk, lk.pose((2., -1., yaw)), yaw

    def test_odometry_that_turns_while_it_stands(self):
        lk, p, yaw = self.standing(math.radians(-7) / 60, 360)                        # measured on the robot, 2026-12-23
        self.assertLess(yaw, math.radians(-40))
        self.assertLess(abs(p[2]), math.radians(1))
        self.assertLess(math.hypot(p[0] - 2., p[1] + 1.), .001)                       # the place stays
        self.assertAlmostEqual(math.degrees(lk.rate) * 60, -7., delta=.7)
        _, q, _ = self.standing(math.radians(-7) / 60, 120, vx=.3, lk=lk, yaw=yaw, t0=360.)
        self.assertLess(abs(q[2]), math.radians(3))                                   # the same drift while it walks

    def test_short_stops_are_enough_to_learn_it(self):
        lk, yaw, t = gridnav.MapLock(gridnav.GridMap(), Mock()), 0., 0.
        for _ in range(6):                                                            # stands 3 s, walks 10 s
            lk, _, yaw = self.standing(math.radians(5) / 60, 3, lk=lk, yaw=yaw, t0=t)
            lk, _, yaw = self.standing(math.radians(5) / 60, 10, lk=lk, yaw=yaw, t0=t + 3, vx=.3)
            t += 13.
        self.assertAlmostEqual(math.degrees(lk.rate) * 60, 5., delta=.5)

    def test_a_real_turn_is_not_drift(self):
        for gyro in (.03, .3):                                                        # by hand, slowly; by itself
            _, p, yaw = self.standing(0., 10, gyro=gyro)
            self.assertGreater(p[2], .85 * yaw)
        lk = gridnav.MapLock(gridnav.GridMap(), Mock())
        for k in range(50):
            lk.stand((0., 0., k * .1), None, k * .1)                                  # no news from the legs
        self.assertEqual(lk.fix, (0., 0., 0.))

    def test_takes_the_drift_out(self):
        rng = np.random.default_rng(0)
        g = gridnav.GridMap()
        lk = gridnav.MapLock(g, Mock())
        x = y = 0.0
        yaw = off = 0.0
        for i in range(1500):                                       # 150 s in a circle, the odometry turns 4 deg away: as slow as the real one
            now = i * .1
            yaw = i * .02
            x, y = .8 * math.cos(yaw), .8 * math.sin(yaw)
            off = math.radians(4) * i / 1500
            p = np.concatenate([ROOM[rng.random(len(ROOM)) < .4]] * 2)
            pts = np.column_stack([p, rng.choice([0., .2], len(p))]) + rng.normal(0, .015, (len(p), 3))
            fa, fr = rng.uniform(-3.14, 3.14, 600), rng.uniform(.4, 1.1, 600)
            pts = np.concatenate([pts, np.column_stack([x + fr * np.cos(fa), y + fr * np.sin(fa), rng.normal(-.32, .01, 600)])]).astype(np.float32)
            c, s = math.cos(off), math.sin(off)
            raw = np.column_stack([c * pts[:, 0] - s * pts[:, 1], s * pts[:, 0] + c * pts[:, 1], pts[:, 2]]).astype(np.float32)
            pose = (c * x - s * y, s * x + c * y, gridnav.wrap(yaw + off), "lidar")
            q, p2 = lk.points(raw), lk.pose(pose)
            lk.update(q, p2, now)
            g.update(q, p2, now)
        got = lk.pose(pose)
        self.assertLess(abs(math.degrees(gridnav.wrap(got[2] - yaw))), 1.0)
        self.assertLess(math.hypot(got[0] - x, got[1] - y), .12)

    def turning(self, lag, turning=None):
        """Turns on the spot, 5 rad to the right and 5 back, in a room he knows. The picture runs ahead by lag s. -> worst and last map error, deg"""
        rng, g, w = np.random.default_rng(0), gridnav.GridMap(), .45
        lk = gridnav.MapLock(g, Mock())
        if turning is not None:
            lk.TURNING = turning
        yaw, worst = 0., 0.
        for i in range(420):
            now, rate = i * .1, 0. if i < 100 or 210 <= i < 230 or i >= 340 else -w if i < 210 else w
            yaw += rate * .1
            np.random.seed(i)
            p = np.concatenate([ROOM[rng.random(len(ROOM)) < .4]] * 2)
            pts = np.column_stack([p, rng.choice([0., .2], len(p))]) + rng.normal(0, .015, (len(p), 3))
            fa, fr = rng.uniform(-3.14, 3.14, 600), rng.uniform(.4, 1.1, 600)
            pts = np.concatenate([pts, np.column_stack([fr * np.cos(fa), fr * np.sin(fa), rng.normal(-.32, .01, 600)])])
            c, s = math.cos(rate * lag), math.sin(rate * lag)
            raw = np.column_stack([c * pts[:, 0] - s * pts[:, 1], s * pts[:, 0] + c * pts[:, 1], pts[:, 2]]).astype(np.float32)
            pose = (0., 0., gridnav.wrap(yaw), "lidar")
            lk.stand(pose, (0., 0., rate), now)
            lk.update(lk.points(raw), lk.pose(pose), now)
            g.update(lk.points(raw), lk.pose(pose), now)
            worst = max(worst, abs(math.degrees(lk.fix[2])))
        return worst, abs(math.degrees(lk.fix[2]))

    def test_the_map_does_not_turn_with_him(self):
        """2026-12-28: he turned on the spot and the map turned 29 deg, his own heading was right all the time."""
        self.assertGreater(self.turning(.2, turning=99.)[0], 4.)               # without the pause it does
        worst, end = self.turning(.2)
        self.assertLess(worst, 3.)
        self.assertLess(end, 2.)

    def test_a_crooked_picture_is_not_drawn_and_not_judged(self):
        """2026-12-28: three maps lost in five minutes, each time in a fast turn, and the walls drawn meanwhile closed the corridor."""
        lk, t, yaw = gridnav.MapLock(gridnav.GridMap(), Mock()), 0., 0.
        lk.old = object()                                                      # he knows some of the place
        seen = {}
        for name, rate, secs in (("still", 0., 2.), ("curve", .45, 2.), ("fast", 1., 2.), ("after", 0., 3.)):
            for _ in range(int(secs * 10)):
                t, yaw = t + .1, yaw + rate * .1
                lk.stand((0., 0., gridnav.wrap(yaw), "lidar"), (0., 0., rate), t)
                seen.setdefault(name, []).append((lk.turning(t), lk.spinning(t)))
        self.assertFalse(any(map(any, seen["still"])))
        self.assertEqual(seen["curve"][-1], (True, False))                     # drawn, or he would not see that somebody left the doorway
        self.assertEqual(seen["fast"][-1], (True, True))
        self.assertEqual((seen["after"][2], seen["after"][-1]), ((True, True), (False, False)))
        lk.old, lk.spin_t = None, t                                            # a map only just begun: better crooked than blind
        self.assertFalse(lk.spinning(t))

    def test_a_wrong_wall_cannot_turn_the_map_far(self):
        lk, ask = gridnav.MapLock(gridnav.GridMap(), Mock()), math.radians(1.7)
        def go(secs, sign=1, t0=0.):
            for k in range(int(secs * 2)):
                lk.fix = 0., 0., lk.fix[2] + sign * ask * lk._believed(sign * ask, t0 + k * .5)
                lk.mine = lk.fix[2]
            return math.degrees(lk.fix[2])
        self.assertAlmostEqual(go(2.), 5., delta=.6)                          # a few degrees at once: a start that is a bit off
        self.assertLess(go(18., t0=2.), 9.)                                   # after 20 s; it was 24 deg on the robot
        self.assertLess(go(4., -1, 20.), 5.)                                  # and back is not held up
        lk.fix = 0., 0., lk.fix[2] + 1.                                       # found on another map: that counts at once
        before = lk.fix[2]
        self.assertGreater(lk._believed(ask, 24.5) + lk._believed(-ask, 24.5), 0.)
        self.assertEqual(lk.fix[2], before)

    def test_fix_is_kept_with_the_map(self):
        import tempfile
        g = gridnav.GridMap()
        g.update(None, (0., 0., 0., "lidar"))
        g.fix = (.1, -.2, .3)
        with tempfile.TemporaryDirectory() as d:
            g.save(os.path.join(d, "m.npz"))
            h = gridnav.GridMap()
            h.load(os.path.join(d, "m.npz"))
        np.testing.assert_allclose(h.fix, g.fix)


class TightTest(unittest.TestCase):
    def view(self, left, right):
        n = 140
        occ = np.zeros((n, n), bool)
        for wy in (left, -right):
            occ[:, int((wy + 3.5) / gridnav.RES)] = True
        return gridnav.LocalView(-3.5, -3.5, occ, np.ones_like(occ))

    def test_wall_alongside_is_no_reason_to_stop(self):
        raw = np.stack([np.linspace(-.5, 1., 60), np.full(60, -.24)], 1)
        cmd, _ = gridnav.check_cmd(self.view(.6, .3), (0., 0., 0.), (-.2, 0., 0.), raw)
        self.assertAlmostEqual(cmd[0], -.2)
        ahead = np.stack([np.full(10, .42), np.linspace(-.1, .1, 10)], 1)
        cmd, _ = gridnav.check_cmd(self.view(.6, .3), (0., 0., 0.), (.2, 0., 0.), ahead)
        self.assertEqual(cmd, (0., 0., 0.))

    def test_slides_off_the_wall_then_backs_out(self):
        gw = gridnav.GridWanderer(Mock(virtual=[]))
        v = self.view(.50, .24)
        self.assertEqual(gw._slide_way(v, (0., 0., 0.)), 1)
        self.assertEqual(gw._slide_way(self.view(.37, .37), (0., 0., 0.)), 0)
        gw.crumbs = [(-1.5 + .1 * i, 0., 0.) for i in range(15)]
        gw.esc = dict(kind="slide", t=0., start=(0., 0.), moved=0., last=(0., 0.), slides=0, n=15)
        self.assertGreater(gw._escape(v, (0., 0., 0.), .1, None)[1], 0)
        out = gw._escape(self.view(.37, .37), (0., 0., 0.), .2, None)
        self.assertLess(out[0], -.1)


class FeelTest(unittest.TestCase):
    def test_leaves_out_a_way_that_does_nothing(self):
        gw = gridnav.GridWanderer(Mock(virtual=[]))
        occ = np.zeros((140, 140), bool)
        v = gridnav.LocalView(-3.5, -3.5, occ, np.ones_like(occ))
        gw._walk = lambda *a: (0.22, -0.12, 0.0)
        out = [gw.step(v, (0., 0., 0.), .3, i * .1) for i in range(200)]
        self.assertEqual(out[5], (0.22, -0.12, 0.0))
        self.assertGreater(len(set(out)), 4)                          # goes through the others
        self.assertTrue(all(gridnav.check_cmd(v, (0., 0., 0.), c)[0] == c for c in set(out)))

    def test_weak_or_changing_commands_prove_nothing(self):
        occ = np.zeros((140, 140), bool)
        v = gridnav.LocalView(-3.5, -3.5, occ, np.ones_like(occ))
        gw = gridnav.GridWanderer(Mock(virtual=[]))
        gw._walk = lambda *a: (0.0, 0.25, 0.0)
        for i in range(100):                                          # cut down by the safety check: the Go2 ignores it
            self.assertEqual(gw.step(v, (0., 0., 0.), .3, i * .1), (0.0, 0.25, 0.0))
            gw.sent = (0.0, 0.11, 0.0)
        gw = gridnav.GridWanderer(Mock(virtual=[]))
        for i in range(100):                                          # to and fro, never long one way
            gw._walk = lambda *a: (0.22 if i // 10 % 2 else -0.22, 0.0, 0.0)
            gw.step(v, (0., 0., 0.), .3, i * .1)
        self.assertEqual(gw.no_way, {})

    def test_no_change_while_it_moves(self):
        gw = gridnav.GridWanderer(Mock(virtual=[]))
        occ = np.zeros((140, 140), bool)
        v = gridnav.LocalView(-3.5, -3.5, occ, np.ones_like(occ))
        gw._walk = lambda *a: (0.22, 0.0, 0.0)
        self.assertEqual({gw.step(v, (i * .02, 0., 0.), .3, i * .1) for i in range(100)}, {(0.22, 0.0, 0.0)})


class StrayPointTest(unittest.TestCase):
    def test_lone_far_point_ignored_real_things_not(self):
        cmd, floor = (.25, 0., 0.), np.tile([1.6, 0., -.32], (450, 1))
        lone = nav.Obstacles(np.vstack((floor, [[.9, 0., 0.]])))
        leg = nav.Obstacles(np.vstack((floor, [[.9, 0., 0.], [.91, .02, .1], [.9, .01, .2]])))
        nose = nav.Obstacles(np.vstack((floor, [[.5, 0., 0.]])))
        self.assertEqual(nav.dock_filter(cmd, lone, 1.2)[0][0], .25)
        self.assertEqual(nav.dock_filter(cmd, leg, 1.2)[0][0], 0.)
        self.assertEqual(nav.dock_filter(cmd, nose, 1.2)[0][0], 0.)


class LoopGuardTest(unittest.TestCase):
    """2026-12-28: single steps took up to 12 s while he walked."""

    def guard(self, moving=True, remote=False):
        import threading
        import time
        import wander
        c = wander.Controller.__new__(wander.Controller)
        c.args, c.robot, c.log = Mock(dry_run=False), Mock(), Mock()
        c.robot.remote_active.return_value = remote
        c.cmd_lock, c._send_stop, c.moving, c.SLOW_S = threading.Lock(), Mock(), moving, .3
        threading.Thread(target=c.watch_loop, daemon=True).start()
        for secs in (.05, .05, 1.0):
            c.began = time.monotonic(), threading.get_ident()
            if secs < .1:
                c._send_stop.assert_not_called()
            time.sleep(secs)
        c.began = None
        return c

    def test_he_is_stopped_once_and_the_log_says_where(self):
        c = self.guard()
        c._send_stop.assert_called_once_with(force=True)
        self.assertEqual(c.log.call_count, 1)
        self.assertIn("test_robust.py", c.log.call_args[0][0])

    def test_nothing_is_sent_when_he_stands_or_the_remote_has_him(self):
        for kw in (dict(moving=False), dict(remote=True)):
            self.guard(**kw)._send_stop.assert_not_called()


if __name__ == "__main__":
    unittest.main()
