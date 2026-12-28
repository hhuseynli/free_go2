"""No network to the robot and no SDK initialization. Run with unittest discover -s tests."""
import json
import math
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

import dock
import dock40 as d
import wander


def tag(m=0.40, deg=0.0):
    return dict(img=[1920, 1080], side=110.0 / m, cx=960 - 1100 * math.tan(math.radians(deg)))


def plan(m=0.40, deg=0.0):
    return d.plan([tag(m, deg)] * 3)



_no_recovery = [patch.object(d.DockRun, k, 0) for k in ("RECOVERIES", "SHIFTS", "LIE_AGAIN")]


def setUpModule():
    """Here every fault must end the attempt; helping itself afterwards is tested in test_dock_line."""
    for q in _no_recovery:
        q.start()


def tearDownModule():
    for q in _no_recovery:
        q.stop()


class RunTest(unittest.TestCase):
    def setUp(self):
        self.run40 = d.DockRun(0, log=lambda msg: None)
        self.run40.SQUARE_UP = False       # centring only; lining up is tested in test_dock_line.py

    def tick(self, now, p, yaw=0, charging=False, **kw):
        return self.run40.step(now, p, yaw, charging, **kw)

    def test_search_then_align_then_approach(self):
        cmd, _, _ = self.tick(1, d.plan([]))
        self.assertEqual(cmd[:2], (0, 0))
        self.assertGreater(cmd[2], 0)
        self.assertEqual(self.tick(1.1, d.plan([tag(1.0)]))[0], "stop")
        for a in (-12, 12):
            turn = self.tick(1.2, plan(1, a))[0]
            self.assertEqual(turn[0], 0)
            self.assertGreater(turn[2] * a, 0)
        self.assertEqual(self.tick(1.5, plan(1))[0][0], d.FAR)
        self.assertEqual(self.tick(3, plan(.55))[0][0], d.NEAR)

    def test_sweep_bounded_and_wraps(self):
        for i in range(66):
            cmd, act, _ = self.tick(i * .2, d.plan([]), (3 + .1 * i) % (2 * math.pi) - math.pi)
            self.assertIsNone(act)
            self.assertTrue(cmd == "stop" or cmd[:2] == (0, 0))
        self.assertEqual(self.run40.phase, "failed")

    def test_camera_failure_never_commands_search(self):
        self.assertEqual(self.tick(1, d.plan([]), camera_ok=False)[0], "stop")
        self.assertEqual(self.tick(3, d.plan([]), camera_ok=False)[0], "stop")
        self.assertEqual(self.tick(7, d.plan([]), camera_ok=False)[0], "stop")
        self.tick(9.1, d.plan([]), camera_ok=False)
        self.assertFalse(self.run40.active())

    def test_camera_numpy_to_panel_json(self):
        t = tag()
        t["side"] = np.float64(t["side"])
        for count in (1, 2, 3):
            self.assertFalse(json.loads(json.dumps(d.plan([t] * count)))["too_close"])

    def test_sensor_stale_and_missed_frame(self):
        s = dock.DockSensors.__new__(dock.DockSensors)
        s.lock, s.recent, s.misses = threading.Lock(), [], 0
        s._record(1, tag())
        self.assertTrue(s.latest(1.1)[0])
        self.assertFalse(s.latest(1.1, after=1)[0])
        self.assertTrue(s.latest(1.5)[1])
        s._record(1.6, None)
        self.assertEqual(s.latest(1.61), ([], ""))      # the old sighting is not brought back
        s._record(1.62, tag())
        s._record(1.65, None)
        self.assertTrue(s.latest(1.66)[0])              # one blurred frame does not lose the tag
        s._record(1.68, None)
        self.assertEqual(s.latest(1.69), ([], ""))      # two do
        s._record(1.7, None, "RPC")
        self.assertEqual(s.latest(1.71), ([], "RPC"))

    def test_lost_no_blind_search_or_advance(self):
        self.tick(1, plan(1))
        self.assertEqual(self.tick(1.1, d.plan([]))[:2], ("stop", None))
        self.assertEqual(self.tick(5.2, d.plan([]))[:2], ("stop", None))
        self.assertFalse(self.run40.active())

    def test_reacquire_after_sway(self):
        self.tick(1, plan())
        self.tick(2, plan())
        self.tick(2.4, plan(), still=False)
        self.assertIsNone(self.tick(2.6, plan())[1])
        self.assertEqual(self.tick(3.3, plan())[1], "standdown")
        self.assertIsNone(self.tick(5, None, charging=None)[1])
        self.assertNotEqual(self.run40.phase, "docked")
        self.tick(8, None, charging=True)
        self.assertEqual(self.run40.phase, "docked")

    def test_lost_in_settle_does_not_lie(self):
        self.tick(1, plan())
        self.tick(2, plan())
        self.assertIsNone(self.tick(2.6, d.plan([]))[1])
        self.assertIsNone(self.tick(2.8, plan())[1])

    def test_no_false_success_or_uncommanded_reverse(self):
        self.tick(0, plan())
        self.tick(.2, plan())
        self.assertEqual(self.tick(1.6, plan())[1], "standdown")
        self.assertEqual(self.tick(32, None)[:2], ("stop", None))
        self.assertEqual(self.run40.phase, "failed")

    def test_wrong_range_angle_latest_outlier(self):
        for m, deg in [(.34, 0), (.44, 0), (.40, -9)]:
            self.assertFalse(plan(m, deg)["at_dock"])
        self.assertFalse(d.plan([tag(), tag(), tag(.5)])["at_dock"])
        self.assertEqual(self.tick(0, plan(.34))[:2], ("stop", None))
        self.assertFalse(self.run40.active())

    def test_stalled_and_unexpected_charge(self):
        self.tick(1, plan(1))
        self.assertEqual(self.tick(7, plan(1))[0], "stop")
        self.assertFalse(self.run40.active())
        for charge in (True, None):
            run = d.DockRun(0, log=Mock())
            self.assertEqual(run.step(1, plan(1), 0, charge)[0], "stop")
            self.assertFalse(run.active())

    def test_closed_loop(self):
        # Integrate the commanded yaw and forward velocity with an actual off-axis tag.
        for bearing in (-1.8, 0.4, 2.6):
            x, y, yaw = 0., 0., 0.
            tx, ty = 2 * math.cos(bearing), 2 * math.sin(bearing)
            samples = []
            run = d.DockRun(0, log=Mock())
            run.SQUARE_UP = False
            down = []
            for i in range(500):
                t = i * .1
                dx, dy = tx - x, ty - y
                z = dx * math.cos(yaw) + dy * math.sin(yaw) - .30
                a = math.degrees(math.atan2(dy * math.cos(yaw) - dx * math.sin(yaw), z))
                samples = (samples + [tag(z, a)])[-3:] if abs(a) < 36 else []
                cmd, act, _ = run.step(t, d.plan(samples), yaw, bool(down and t - down[0] >= 3))
                if act:
                    self.assertEqual(act, "standdown")
                    self.assertAlmostEqual(z, .40, delta=.03)
                    self.assertLessEqual(abs(a), 4)
                    down.append(t)
                if isinstance(cmd, tuple):
                    x += cmd[0] * math.cos(yaw) * .1
                    y += cmd[0] * math.sin(yaw) * .1
                    yaw += cmd[2] * .1
                if not run.active():
                    break
            self.assertEqual(run.phase, "docked", (bearing, run.result, z, a))
            self.assertEqual(len(down), 1)


class ControllerTest(unittest.TestCase):
    def setUp(self):
        r = self.r = Mock()
        r.age.return_value = 0.
        r.state = SimpleNamespace(body_height=.32, mode=0, imu_state=SimpleNamespace(rpy=[0, 0, 0]))
        r.remote_active.return_value = r.charging.return_value = False
        r.action.return_value = 0
        r.velocity.return_value = (0., 0., 0.)
        r.pose.return_value = None
        r.take_clouds.return_value = []
        r.lidar_points_base.return_value = np.array([[2., 0., -.32]])
        r.debug.return_value = None
        args = SimpleNamespace(sim=False, auto=False, speed=.3, manual_speed=.5, max_speed=.8,
                               fresh_map=True, dry_run=False, resume_after=3, need_panel=False)
        with patch.object(threading.Thread, "start"):
            self.ctl = wander.Controller(args, r)
        self.ctl.log = Mock()
        self.ctl.dock_sens = Mock()
        self.ctl.dock_sens.latest.return_value = ([], "")

    def start(self):
        self.assertTrue(self.ctl.api("/api/dock", {"on": True, "target_cm": 40})["ok"])
        self.ctl.dockrun.started -= 1
        self.ctl.dockrun.look_t -= 1.1       # first look done
        self.ctl.step(time.monotonic())

    def test_panel_abort_and_stop(self):
        self.start()
        self.assertEqual(self.ctl.status["dock"]["target_cm"], 40)
        self.r.move.assert_called_once_with(0., 0., d.TURN)
        self.assertFalse(self.ctl.api("/api/auto", {"on": True})["ok"])
        self.ctl.api("/api/stop", {})
        self.assertFalse(self.ctl.dockrun.active())
        self.r.stop.assert_called()
        self.ctl.step(time.monotonic())
        self.assertEqual(self.r.move.call_count, 1)

    def test_preview_never_moves(self):
        self.ctl.api("/api/dock_shadow", {"on": True})
        self.ctl.step(time.monotonic())
        self.r.action.assert_not_called()
        self.r.move.assert_not_called()

    def test_obstacle_blocks_motion(self):
        self.r.lidar_points_base.return_value = np.array([[.44, 0., 0.]])
        self.ctl.dock_sens.latest.return_value = ([tag(1.5)] * 3, "")
        with patch.object(dock, "tag_view", return_value=None):
            self.start()
        self.r.move.assert_not_called()
        self.assertEqual(self.ctl.dock_info, "Path blocked")

    def test_docking_carries_on_without_the_panel(self):
        self.start()
        self.ctl.heartbeat -= 60
        self.ctl.step(time.monotonic())
        self.assertTrue(self.ctl.dockrun.active())
        self.assertEqual(self.r.move.call_count, 2)

    def test_remote_override(self):
        self.start()
        self.r.remote_active.return_value = True
        self.ctl.step(time.monotonic())
        self.assertFalse(self.ctl.dockrun.active())
        self.assertEqual(self.r.move.call_count, 1)

    def test_lidar_required(self):
        self.start()
        self.r.lidar_points_base.return_value = None
        moves = self.r.move.call_count
        self.ctl.step(time.monotonic())
        self.assertEqual(self.r.move.call_count, moves)       # stands still while it waits
        self.r.stop.assert_called()
        self.ctl.dock_blind -= 6
        self.ctl.step(time.monotonic())
        self.assertFalse(self.ctl.dockrun.active())

    def test_stands_up_again_when_there_is_no_charge(self):
        self.start()
        run = self.ctl.dockrun
        with patch.object(d.DockRun, "RECOVERIES", 2):
            run.phase, run.since = "lie", time.monotonic() - 31
            self.ctl.step(time.monotonic())
            self.assertEqual((run.phase, self.r.action.call_args[0]), ("getup", ("recovery",)))
            run.since -= 3.5
            self.ctl.step(time.monotonic())
            self.assertEqual(self.r.action.call_args[0], ("balancestand",))
            n = self.r.action.call_count
            self.r.remote_active.return_value = True              # someone takes over: nothing more is sent
            self.ctl.step(time.monotonic())
            self.assertFalse(run.active())
            self.assertEqual(self.r.action.call_count, n)

    def test_goes_to_the_charger_on_the_map_when_the_tag_is_not_here(self):
        for result, expect in (("Tag 0 not found", 1), ("Aborted: STOP", 0)):
            self.start()
            with patch.object(self.ctl, "_go_home", return_value=None) as go:
                self.ctl.dockrun.fail(result)
                self.ctl.step(time.monotonic())
                self.ctl.step(time.monotonic())
                self.assertEqual(go.call_count, expect)

    def test_posture_failure(self):
        self.start()
        self.ctl.dockrun.SQUARE_UP = False
        self.ctl.dock_sens.latest.return_value = ([tag()] * 3, "")
        self.r.action.return_value = -1
        with patch.object(dock, "tag_view", return_value=None):
            self.ctl.step(time.monotonic())
            self.ctl.dockrun.since -= 2
            self.ctl.dockrun.stable = time.monotonic() - 1
            self.ctl.step(time.monotonic())
        self.r.action.assert_called_with("standdown")
        self.assertEqual(self.ctl.dockrun.phase, "failed")

    def test_dry_run(self):
        self.ctl.args.dry_run = True
        self.start()
        self.r.action.assert_not_called()
        self.r.move.assert_not_called()
class QuickPictureTest(unittest.TestCase):
    """2026-12-28: the picture in the app came 5 times a second."""

    def run_it(self, **how):
        import threading
        import time as clock
        import dock
        with patch("threading.Thread"):
            s = dock.DockSensors(Mock(), log=Mock())
        s._cam, s._finder, n = Mock(), Mock(), [0]
        s._finder.find = Mock(return_value=None)
        end = clock.monotonic() + 1.2

        def grab():
            if clock.monotonic() > end:
                raise SystemExit
            n[0] += 1
            return "picture"
        s._cam.grab = grab
        for k, v in how.items():
            (s.set_enabled(v) if k == "enabled" else setattr(s, k, v))
        t = threading.Thread(target=lambda: self.assertRaises(SystemExit, s._run))
        t.start()
        t.join(4)
        return n[0], s.raw_n, s._finder.find.call_count

    def test_quicker_while_somebody_watches_the_tag_as_often_as_before(self):
        for how in (dict(raw_viewers=1), dict(raw_viewers=1, enabled=True, keep=True)):
            n, raw, tags = self.run_it(**how)
            self.assertGreaterEqual(n, 14)
            self.assertEqual(raw, n)
            self.assertTrue(7 <= tags <= 11, tags)

    def test_docking_is_as_it_was(self):
        n, raw, tags = self.run_it(raw_viewers=1, enabled=True)
        self.assertEqual(n, tags)
        self.assertLessEqual(n, 11)


