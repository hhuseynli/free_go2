"""Going back to the charger: the real controller drives the simulated robot on a fast clock."""
import math
import os
import sys
import tempfile
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import homing
import sim_robot
import wander


class Clock:
    t = 1000.0

    def __call__(self):
        return self.t


def make(scene, tour, start, pad, battery=60):
    """Controller + simulated robot whose map was built along `tour`."""
    args = SimpleNamespace(sim=True, auto=False, speed=.3, manual_speed=.5, max_speed=.8, fresh_map=True, dry_run=False,
                           resume_after=3, need_panel=False, no_pauses=True, rate=10., no_camera=True)
    r = sim_robot.SimRobot(scene)
    with patch.object(threading.Thread, "start"):
        ctl = wander.Controller(args, r)
    ctl.log = Mock()
    for x, y in tour:
        for yaw in (0., 2., 4.):
            r.x, r.y, r.yaw_ = x, y, yaw
            for _ in range(3):
                for pts, cp in r.take_clouds():
                    ctl.grid.update(pts, cp, 0.)
    r.x, r.y, r.yaw_ = start
    r.battery = battery
    ctl.pad.pose, ctl.pad.src = pad, "sim"
    ctl.step(1000.)
    return ctl, r


def run(ctl, r, clock, secs=150.):
    out = []
    ctl._start_dock = lambda: "waiting"
    t0 = clock.t
    while clock.t - t0 < secs:
        clock.t += .1
        ctl.step(clock.t)
        out.append((r.x, r.y))
        if ctl.home is not None and (ctl.home.phase == "dock" or not ctl.home.active()):
            break
    return out


class HomingTest(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        p = patch("time.monotonic", self.clock)
        p.start()
        self.addCleanup(p.stop)

    def arrived(self, ctl, r):
        self.assertEqual(ctl.home.phase, "dock", (ctl.home.info, r.x, r.y))
        self.assertEqual(r.collisions, 0, getattr(r, "last_hit", None))
        back, left = ctl.pad.ahead((r.x, r.y))
        self.assertTrue(1.0 < back < 2.8 and abs(left) < .9, (back, left))
        x, y, a = ctl.pad.pose
        err = math.atan2(y + .62 * math.sin(a) - r.y, x + .62 * math.cos(a) - r.x) - r.yaw_
        self.assertLess(abs(homing.wrap(err)), math.radians(25))      # tag well inside the 80 deg picture

    TIGHT = [(-2.5, -.5), (-.8, 1.), (.4, 1.), (.4, -1.5), (2., -1.4)]

    def test_through_the_doorway(self):
        ctl, r = make("tight", self.TIGHT, (2., -1.4, 0.), (-2.9, -.6, math.pi))
        self.assertEqual(ctl.api("/api/home", {"on": True})["ok"], True)
        run(ctl, r, self.clock)
        self.arrived(ctl, r)

    def test_around_a_new_obstacle(self):
        ctl, r = make("room", [(0., 0.), (-2., -1.), (2., -2.), (0., 1.5), (2.5, .8)], (3.2, 1., 0.), (-3.3, .2, math.pi))
        new = sim_robot._rect_pts(-1.2, -.7, .3, 1.2)                 # not on the map
        r.surface = np.concatenate([r.surface, new]).astype(np.float32)
        r.world = np.concatenate([r.world] + [np.column_stack([new, np.full(len(new), z)]) for z in (-.2, 0., .2)]).astype(np.float32)
        self.assertTrue(ctl.api("/api/home", {"on": True})["ok"])
        run(ctl, r, self.clock)
        self.arrived(ctl, r)

    def coming(self, tag, secs=1., pose=(0., 0., 0.), pad=(3., 2., 1.)):
        """A Homing that sees this from one place. pad: where the map has the charger."""
        p = homing.Pad()
        p.pose = pad
        h = homing.Homing(Mock(blocked=Mock(return_value=np.zeros((4, 4), bool)), known=np.zeros((4, 4), bool)), Mock(), p, 0., log=Mock())
        for k in range(int(secs * 10)):
            if h._sight(tag, pose, k * .1):
                return h, True
        return h, False

    def test_docks_from_where_he_sees_the_code(self):
        """2026-12-28: it was 1.5 m in front of him, 14 deg to the left, and he turned to the right, where the map had the charger."""
        h, go = self.coming((1.75, .38, .3, 12.))
        self.assertTrue(go)
        self.assertEqual(h.side, 1)
        self.assertEqual(self.coming((1.75, -.38, .3, 12.))[0].side, -1)

    def test_a_glimpse_is_not_enough(self):
        self.assertFalse(self.coming((1.75, .38, .3, 12.), secs=.3)[1])

    def test_too_far_or_aslant_it_only_corrects_the_map(self):
        for tag in ((2.9, .2, .1, 3.), (1.6, .1, 1.4, 20.), (1.6, .1, .2, 50.)):
            h, go = self.coming(tag)
            self.assertFalse(go, tag)
            x, y, a = h._pad().pose
            self.assertAlmostEqual(x + homing.TAG_AHEAD * math.cos(a), tag[0], 5)
            self.assertAlmostEqual(y + homing.TAG_AHEAD * math.sin(a), tag[1], 5)
        self.assertEqual(h.pad.pose, (3., 2., 1.))                       # the saved place stays: only charging teaches it
        h._sight(None, (0., 0., 0.), 1. + h.MARK_S + 1.)
        self.assertIs(h._pad(), h.pad)

    def test_not_again_from_where_docking_failed(self):
        h, _ = self.coming((1.75, .38, .3, 12.))
        h.tried.append((.1, .1))
        self.assertFalse(any(h._sight((1.75, .38, .3, 12.), (0., 0., 0.), 5. + k * .1) for k in range(20)))
        self.assertTrue(any(h._sight((1.75, .38, .3, 12.), (.6, 0., 0.), 8. + k * .1) for k in range(20)))

    def test_the_camera_looks_for_the_code_only_on_the_way_home(self):
        ctl, r = make("tight", self.TIGHT, (2., -1.4, 0.), (-2.9, -.6, math.pi))
        ctl.args.sim, s = False, Mock(latest=Mock(return_value=([], "")))
        ctl.dock_sens = s
        self.assertIsNone(ctl._home_tag(1.))
        s.set_enabled.assert_called_once_with(True)
        ctl._home_eye_off(Mock(active=lambda: True), None)
        s.set_enabled.assert_called_once_with(True)
        ctl._home_eye_off(Mock(active=lambda: False), Mock(active=lambda: True))       # docking needs it
        s.set_enabled.assert_called_once_with(True)
        ctl._home_tag(2.)
        ctl._home_eye_off(Mock(active=lambda: False), None)
        s.set_enabled.assert_called_with(False)

    def test_specks_in_the_doorway(self):
        ctl, r = make("tight", self.TIGHT + [(x, 1.) for x in np.arange(-.6, .8, .1)], (.7, 1., 0.), (-2.9, -.6, math.pi))
        for y in np.arange(.65, 1.35, .1):
            ctl.grid.ev[ctl.grid.cell(0., y)] = 8
        self.assertTrue(ctl.api("/api/home", {"on": True})["ok"])
        run(ctl, r, self.clock)
        self.arrived(ctl, r)

    def test_never_asks_for_a_turn_too_weak_to_happen(self):
        ctl, r = make("tight", self.TIGHT, (2., -1.4, 0.), (-2.9, -.6, math.pi))
        gw, sent = ctl.gw, []
        for i in range(400):
            self.clock.t += .1
            ctl._update_map(r.pose(), self.clock.t)
            v = gw.step(ctl.view, r.pose(), .3, self.clock.t, r.velocity())
            sent.append(v)
            r.move(*wander.check_cmd(ctl.view, r.pose(), v)[0])
        self.assertFalse([v for v in sent if any(v) and abs(v[0]) < .14 and abs(v[1]) < .2 and abs(v[2]) < .45])
        self.assertGreater(r.odo, 3.)
        self.assertEqual(r.collisions, 0)

    def test_no_room_to_turn_in_front_of_the_pad(self):
        ctl, r = make("room", [(0., 0.), (-2., -1.), (-2., .2), (-1.8, 0.)], (-1.8, .2, 0.), (-3.3, .2, math.pi))
        new = sim_robot._rect_pts(-1.9, -1.6, .55, .7)                # 22:10: something 35 cm beside it
        r.surface = np.concatenate([r.surface, new]).astype(np.float32)
        r.world = np.concatenate([r.world] + [np.column_stack([new, np.full(len(new), z)]) for z in (-.2, 0., .2)]).astype(np.float32)
        for _ in range(5):
            self.clock.t += .1
            ctl.step(self.clock.t)
        self.assertTrue(ctl.api("/api/home", {"on": True})["ok"])
        run(ctl, r, self.clock, 240.)
        self.arrived(ctl, r)

    def test_low_battery_while_wandering(self):
        ctl, r = make("room", [(0., 0.), (-2., -1.), (2., -2.), (0., 1.5)], (0., 0., 0.), (-3.3, .2, math.pi), battery=25)
        ctl.auto = True
        run(ctl, r, self.clock)
        self.assertFalse(ctl.auto)
        self.arrived(ctl, r)


class RulesTest(unittest.TestCase):
    def test_a_gap_that_is_too_tight_is_given_up(self):
        """No closer for GAP_S: that gap is shut for the route, even though the robot once walked there."""
        g = homing.GridMap() if hasattr(homing, "GridMap") else __import__("gridnav").GridMap()
        g._keep_inside(0., 0.)
        a, b = g.cell(0., -1.), g.cell(4., 1.)
        g.known[a[0]:b[0], a[1]:b[1]] = True
        w = g.cell(2., 0.)[0]
        g.ev[w, a[1]:b[1]] = 6.
        c = g.cell(2., 0.)[1]
        g.ev[w, c - 6:c + 7] = 0.
        g.visit[:] = 1.
        me, goal = (.6, 0., 0.), [(3.4, 0.)]
        g.ev[w, a[1] - 40:a[1]] = g.ev[w, b[1]:b[1] + 40] = 6.
        self.assertTrue(homing.route(g, me, goal, 0.))
        self.assertGreater(len([p for p in homing.route(g, me, goal, 0.) if abs(p[1]) < .3]), 5)
        shut = homing.route(g, me, goal, 0., [(2., 0., 300.)])
        self.assertTrue(all(math.hypot(p[0] - 2., p[1]) > .2 for p in shut))
        self.assertTrue(homing.route(g, me, goal, 301., [(2., 0., 300.)]))        # later it may try again

    def setUp(self):
        self.clock = Clock()
        p = patch("time.monotonic", self.clock)
        p.start()
        self.addCleanup(p.stop)
        self.ctl, self.r = make("room", [(0., 0.), (-2., -1.)], (1.5, -1.5, 0.), (-3.3, .2, math.pi))

    def go(self):
        self.assertTrue(self.ctl.api("/api/home", {"on": True})["ok"])
        for _ in range(5):
            self.clock.t += .1
            self.ctl.step(self.clock.t)
        self.assertEqual(self.ctl.state, "HOME")

    def test_stop_joystick_and_remote_cancel(self):
        self.go()
        self.assertFalse(self.ctl.api("/api/auto", {"on": True})["ok"])
        self.ctl.api("/api/stop", {})
        self.assertFalse(self.ctl.home.active())
        self.ctl.step(self.clock.t + .1)
        self.assertEqual(self.r.cmd, (0., 0., 0.))
        self.go()
        self.ctl.api("/api/joy", {"vx": 0, "vy": 0, "wz": .3})
        self.ctl.step(self.clock.t + .1)
        self.assertFalse(self.ctl.home.active())
        self.clock.t += 5
        self.go()
        self.r.remote = True
        self.ctl.step(self.clock.t + .1)
        self.assertFalse(self.ctl.home.active())

    def test_refuses_without_a_known_charger_or_while_charging(self):
        self.ctl.step(self.clock.t)
        self.r.charging = lambda: True
        self.assertIn("charging", self.ctl._go_home())
        self.r.charging = lambda: False
        self.ctl.pad.forget()
        self.assertIn("where his charger is", self.ctl._go_home())

    def test_wandering_stays_on_when_battery_is_fine(self):
        self.ctl.auto = True
        self.r.battery = 26
        for _ in range(130):
            self.clock.t += .1
            self.ctl._check_low_battery(True, False, self.clock.t)
        self.assertIsNone(self.ctl.home)

    def test_tag_not_found_tries_another_spot_then_gives_up(self):
        h = homing.Homing(self.ctl.grid, self.ctl.gw, self.ctl.pad, 0., log=Mock())
        for n in range(1, h.TRIES):
            h.phase = "dock"
            h.docked("failed", "Tag 0 not found", 1.)
            self.assertEqual((h.phase, h.tries), ("go", n))
        h.phase = "dock"
        h.docked("failed", "Tag 0 not found", 1.)
        self.assertEqual((h.phase, h.tries, h.tried), ("wait", 0, []))                    # later again, with all its tries
        h = homing.Homing(self.ctl.grid, self.ctl.gw, self.ctl.pad, 0., log=Mock())
        h.docked("failed", "Path blocked: no room", 1.)
        self.assertEqual((h.phase, h.tries), ("go", 1))
        h.docked("failed", "Aborted: remote", 1.)
        self.assertEqual(h.phase, "failed")
        h = homing.Homing(self.ctl.grid, self.ctl.gw, self.ctl.pad, 0., log=Mock())
        h.docked("docked", "Charging confirmed", 1.)
        self.assertEqual(h.phase, "home")

    def test_no_way_back(self):
        self.ctl.grid.ev[:] = 0
        i, j = self.ctl.grid.cell(-1., 0.)
        self.ctl.grid.ev[i:i + 2, :] = 8                              # a closed wall in between
        h = homing.Homing(self.ctl.grid, self.ctl.gw, self.ctl.pad, 0., log=Mock())
        view = self.ctl.grid.local(1.5, -1.5, 0.)
        step = lambda t: h.step(view, (1.5, -1.5, 0., "sim"), .3, t, (0., 0., 0.))
        self.assertEqual([step(t) for t in (0., 10.)], [(0., 0., homing.TURN)] * 2)      # looks around
        self.assertEqual((step(15.), h.phase), ("stop", "explore"))                       # then wanders a bit
        for t in np.arange(16., 5000., 1.):
            h.waited(True, float(t)) if h.phase == "wait" else step(float(t))
            if h.phase == "failed":
                break
        self.assertGreater(h.rounds, 5)
        self.assertEqual(h.phase, "failed")                                               # not forever
        self.assertTrue(3000. < t <= h.LIMIT_S + 120., t)                                   # it finishes the try it is in
        self.assertIn("No way back", h.result)

    def test_waits_for_the_way_to_clear_then_starts_over(self):
        self.go()
        h = self.ctl.home
        h.tries, h.phase = h.TRIES - 1, "dock"
        h.docked("failed", "Path blocked by something in front of the charger", self.clock.t)
        self.assertEqual(h.phase, "wait")
        for _ in range(10):                                           # the last turn runs out
            self.clock.t += .1
            self.ctl.step(self.clock.t)
        at = (self.r.x, self.r.y, self.r.yaw_)
        # the LiDAR may be gone for a while
        with patch.object(self.ctl, "_update_map", return_value=None):
            for _ in range(int(h.WAITS[0] * 10) + 50):
                self.clock.t += .1
                self.ctl.step(self.clock.t)
        self.assertEqual((h.phase, self.r.cmd), ("wait", (0., 0., 0.)))          # due, but blind: it stays
        self.assertEqual((self.r.x, self.r.y, self.r.yaw_), at)
        for _ in range(20):
            self.clock.t += .1
            self.ctl.step(self.clock.t)
        self.assertNotIn(h.phase, ("wait", "failed"))

    def test_stop_and_remote_end_the_waiting(self):
        for how in ("stop", "remote"):
            self.go()
            h = self.ctl.home
            h.tries, h.phase = h.TRIES - 1, "dock"
            h.docked("failed", "Tag lost", self.clock.t)
            self.assertEqual(h.phase, "wait")
            if how == "stop":
                self.ctl.api("/api/stop", {})
            else:
                self.r.remote = True
            self.clock.t += .1
            self.ctl.step(self.clock.t)
            self.assertEqual(h.phase, "failed")
            self.r.remote = False
            self.clock.t += 5

    def test_route_uses_walked_places_but_not_unknown_ones(self):
        g = self.ctl.grid
        g.ev[:], g.known[:], g.visit[:] = 0, True, 0
        i, j = g.cell(-1., 0.)
        me, spots = (1.5, 0., 0.), [(-2.5, 0.)]
        self.assertTrue(homing.route(g, me, spots, 0.))
        g.known[i:i + 6, :] = False
        self.assertEqual(homing.route(g, me, spots, 0.), [])
        g.known[:] = True
        g.ev[i:i + 2, :] = 8                                          # wall across the whole map
        self.assertEqual(homing.route(g, me, spots, 0.), [])
        g.visit[(i - 12) // g.VISIT:(i + 14) // g.VISIT, (j + 20) // g.VISIT] = 1       # but it walked through there
        path = homing.route(g, me, spots, 0.)
        self.assertTrue(path and max(p[1] for p in path) > .8, path)
        self.assertTrue(homing.route(g, (-.2, 1., 0.), spots, 0.))              # also from close by (doorway, 22:05)

    def test_pad_is_learnt_only_while_charging_and_survives_a_restart(self):
        with tempfile.TemporaryDirectory() as d:
            p = homing.Pad(os.path.join(d, "maps", "dock.json"), log=Mock())
            p.learn(False, (1., 2., .5, "lidar"), 0.)
            p.learn(True, (1., 2., .5, "lidar"), 1.)
            p.learn(True, (1., 2., .5, "lidar"), 2.)
            self.assertIsNone(p.pose)
            p.learn(True, (1., 2., .5, "lidar"), 5.)
            q = homing.Pad(p.path, log=Mock())
            q.load()
            self.assertEqual((q.pose, q.src), ((1., 2., .5), "lidar"))
            x, y = q.spot(1.4, .3)
            np.testing.assert_allclose(q.ahead((x, y)), (1.4, .3), atol=1e-9)
            q.forget()
            self.assertFalse(os.path.exists(p.path))

    def test_specks_between_the_legs_are_cleared_but_not_beside_the_body(self):
        g = self.ctl.grid
        pose = (1.5, -1.5, .4)
        c, s = math.cos(.4), math.sin(.4)
        cell = lambda a, b: g.cell(1.5 + c * a - s * b, -1.5 + s * a + c * b)
        g.ev[:] = 0
        g.ev[cell(-.06, .13)] = g.ev[cell(-.06, -.13)] = g.ev[cell(-.17, -.26)] = 8
        g._mark_body(*pose)
        self.assertEqual((g.ev[cell(-.06, .13)], g.ev[cell(-.06, -.13)], g.ev[cell(-.17, -.26)]), (0, 0, 8))

    def test_map_picture_shows_the_charger(self):
        g = self.ctl.grid
        self.assertNotEqual(self.ctl.map_png(), g.render(None, None))


class GotoTest(HomingTest):
    """A place tapped on the map (the owner, 2026-12-28)."""
    TOUR = [(0., 0.), (-2., -1.), (2., -2.), (0., 1.5), (2.5, .8)]
    test_through_the_doorway = test_around_a_new_obstacle = None

    def room(self, start=(2.5, .8, 0.)):
        return make("room", self.TOUR, start, (-3.3, .2, math.pi))

    def test_he_walks_there_and_stands(self):
        for on_auto in (False, True):
            ctl, r = self.room()
            ctl.auto = on_auto
            self.assertTrue(ctl.api("/api/goto", {"x": -2., "y": -1.})["ok"])
            self.assertEqual((ctl.auto, ctl._homeward()), (False, False))
            self.assertEqual(ctl.scene_json()["goto"], {"x": -2., "y": -1.})
            run(ctl, r, self.clock)
            self.assertEqual(ctl.home.phase, "there", ctl.home.info)
            self.assertLess(math.hypot(r.x + 2., r.y + 1.), .5)
            self.assertEqual(r.collisions, 0)
            x, y = r.x, r.y
            for _ in range(50):
                self.clock.t += .1
                ctl.step(self.clock.t)
            self.assertLess(math.hypot(r.x - x, r.y - y), .08)
            self.assertEqual((ctl.status["goto"]["phase"], ctl.status["home"]["active"]), ("there", False))
            self.assertNotIn("goto", ctl.scene_json())

    def test_stop_and_cancel_and_the_charger_after_it(self):
        for path, body in (("/api/stop", {}), ("/api/goto", {"on": False})):
            ctl, r = self.room()
            ctl.api("/api/goto", {"x": -2., "y": -1.})
            for _ in range(20):
                self.clock.t += .1
                ctl.step(self.clock.t)
            self.assertEqual(ctl.status["goto"]["phase"], "go")
            self.assertTrue(ctl.api(path, body)["ok"])
            self.assertFalse(ctl.home.active())
            self.assertFalse(ctl.home_wanted)
        ctl.api("/api/goto", {"x": -2., "y": -1.})
        self.assertTrue(ctl.api("/api/home", {"on": True})["ok"])           # home counts more
        self.assertTrue(ctl._homeward())
        self.assertIn("charger", ctl.api("/api/goto", {"x": -2., "y": -1.})["error"])

    def test_no_place_no_walk(self):
        ctl, r = self.room()
        for body in ({}, {"x": 1.}, {"x": "1", "y": 2.}, {"x": float("nan"), "y": 0.}, {"x": True, "y": 0.}, {"x": 90., "y": 90.}):
            self.assertFalse(ctl.api("/api/goto", body)["ok"], body)
        r.chg = True
        with patch.object(r, "charging", lambda: True):
            self.assertIn("charger", ctl.api("/api/goto", {"x": -2., "y": -1.})["error"])
        self.assertIsNone(ctl.home)

    def test_somebody_stood_in_the_only_doorway(self):
        """He remembers them there. He goes and looks, and does not walk into anybody who still stands there."""
        import gridnav
        ctl, r = make("tight", HomingTest.TIGHT, (2., -1.4, 0.), (-2.9, -.6, math.pi))
        g, goal = ctl.grid, (-2.3, -.5)
        way = homing.route(g, ctl.pose, [goal], 0.)
        d = [float(ctl.view.dist_at(np.array(x), np.array(y))) if abs(y) < 9 else 9. for x, y in way]
        ev, ii, jj = g.ev.copy(), *np.ogrid[:g.n, :g.n]
        g.visit[:] = 0.
        for k in np.argsort(d):                                                  # the place where one person really shuts the way
            i, j = g.cell(*way[k])
            g.ev[:] = ev
            g.ev[np.hypot(ii - i, jj - j) < 5] = ev.max()
            g.version += 1
            if not homing.route(g, ctl.pose, [goal], 0.):
                break
        g.visit[:] = 0.                                                          # seen from afar only
        g.version += 1
        self.assertTrue(g.blocked()[i, j])
        self.assertEqual(homing.route(g, ctl.pose, [goal], 0.), [])
        self.assertTrue(homing.route(g, ctl.pose, [goal], 0., hope=True))
        self.assertTrue(ctl.api("/api/goto", {"x": goal[0], "y": goal[1]})["ok"])
        run(ctl, r, self.clock, 240)
        self.assertEqual(ctl.home.phase, "there", ctl.home.info)
        self.assertEqual(r.collisions, 0)

    def test_what_the_app_counts_on(self):
        ctl, r = self.room()
        self.assertTrue(ctl.api("/api/goto", {"on": False})["ok"])               # nothing to stop
        self.assertTrue(ctl.api("/api/goto", {"x": -2., "y": -1.})["ok"])
        for _ in range(10):
            self.clock.t += .1
            ctl.step(self.clock.t)
        self.assertTrue(ctl.scene_json().get("path"))                            # the way is drawn
        self.assertTrue(ctl.api("/api/goto", {"x": 0., "y": 1.5})["ok"])         # another place on the way
        run(ctl, r, self.clock)
        self.assertLess(math.hypot(r.x, r.y - 1.5), .6)
        for _ in range(60):
            self.clock.t += .1
            ctl.step(self.clock.t)
        self.assertEqual(ctl.status["goto"]["phase"], "there")                   # long enough for the app to see it
        ctl.reset_map()
        self.assertFalse(ctl.api("/api/goto", {"x": -2., "y": -1.})["ok"])

    def test_when_he_loses_his_place_he_does_not_go_home_instead(self):
        ctl, r = self.room()
        ctl.api("/api/goto", {"x": -2., "y": -1.})
        with patch.object(ctl, "_take_apart"), patch("wander.mapfind.Finder"), patch("os.makedirs"), patch("os.remove"), patch("os.path.exists", lambda p: False):
            ctl._lost(self.clock.t, before=Mock())
        self.assertFalse(ctl.home_wanted or ctl.home.active())


class AirTest(unittest.TestCase):
    """With "Cars here" on he keeps more distance from everything: the LiDAR sees only the lower edge of a car, the camera on his back is higher."""

    def test_distances(self):
        import cars
        import gridnav
        g = gridnav.GridMap()
        g._start = None
        ctl, r = make("room", [(0., 0.), (-2., -1.), (2., -2.), (2.5, .8)], (0., 0., 0.), (-3.3, .2, math.pi))
        g = ctl.grid
        plain = g.local(0., 0., 0.)
        g.air, g.air_free = cars.AIR, (-3.3, .2, cars.AIR_PAD)
        v = g.local(0., 0., 0.)
        x, y = np.meshgrid(np.linspace(-3., 3., 40), np.linspace(-2., 2., 30))
        a, b, near = plain.dist_at(x, y), v.dist_at(x, y), np.hypot(x + 3.3, y - .2) < cars.AIR_PAD - .1
        self.assertTrue(np.allclose(a[near], b[near]))
        far = np.hypot(x + 3.3, y - .2) > cars.AIR_PAD + g.AIR_RISE + .1
        self.assertTrue(np.allclose(a[far] - cars.AIR, b[far], atol=1e-4))
        way = homing.route(g, (2.5, .8, 0.), [(0., 0.)], 0.)
        self.assertGreater(min(float(plain.dist_at(np.array(p[0]), np.array(p[1]))) for p in way[5:]), homing.R_PASS + cars.AIR - .08)

    def test_less_when_he_stands_wedged_in(self):
        """2026-12-28, simulator: between two things nearer than the extra distance he did not move for minutes."""
        import cars
        a = cars.Air()
        for t in range(0, 20):
            self.assertEqual(a.step(t, (0., 0., 0.), True, .1), cars.AIR)
        self.assertAlmostEqual(a.step(21., (0., 0., 0.), True, .1), .07)         # so close already: no nearer
        a.now = cars.AIR
        self.assertEqual(a.step(42., (0., 0., 0.), True, .2), cars.Air.LEAST)
        self.assertGreaterEqual(cars.Air.LEAST, .15)
        self.assertEqual(a.step(43., (.5, 0., 0.), True, .2), cars.Air.LEAST)     # not out yet
        self.assertEqual(a.step(44., (.9, 0., 0.), True, .4), cars.AIR)
        a = cars.Air()
        for t in range(0, 100):                                                  # standing with people or by hand is not being stuck
            self.assertEqual(a.step(t, (0., 0., 0.), False, .1), cars.AIR)

    def test_he_stops_well_before_a_wall(self):
        import cars
        for on, least in ((False, 0.), (True, cars.AIR)):
            ctl, r = make("room", [(0., 0.)], (-.2, 0., 0.), (-3.3, .2, math.pi))
            clock = Clock()
            with patch("time.monotonic", clock):
                ctl.cars.on = on
                ctl.cars.nearest, ctl._cars_watch, ctl._cars_gate = Mock(return_value=None), Mock(), lambda cmd, *a: (cmd, None)
                for _ in range(200):
                    clock.t += .1
                    ctl.api("/api/joy", {"vx": .6, "vy": 0., "wz": 0.})
                    ctl.step(clock.t)
            P = r.surface[(r.surface[:, 0] > r.x + .3) & (np.abs(r.surface[:, 1] - r.y) < .15)]
            gap = P[:, 0].min() - r.x - .33
            self.assertEqual(r.collisions, 0)
            self.assertTrue(least - .04 < gap < least + .15, (on, gap))


if __name__ == "__main__":
    unittest.main()
