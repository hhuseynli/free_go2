"""Getting off the charger and wandering on. No network, no robot."""
import math
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

import wander
from gridnav import RES
from tests.test_homing import Clock, make


class Base(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        p = patch("time.monotonic", self.clock)
        p.start()
        self.addCleanup(p.stop)

    def world(self, start=(0., 0., 0.), battery=60):
        ctl, r = make("room", [(0., 0.), (-2., -1.), (2., -2.), (0., 1.5), (-2., .2)], start, (-3.3, .2, math.pi), battery)
        r.state = SimpleNamespace(body_height=.32, mode=0, imu_state=SimpleNamespace(rpy=[0, 0, 0]))
        r.age = lambda t: 0.
        r._cloud_t = r.lidar_pose_t = r.state_t = 0.
        ctl._dock_action = Mock()
        ctl.dock_sens = Mock()
        ctl.dock_sens.latest.return_value = ([], "")
        ctl.audio = Mock()
        ctl.audio.status.return_value = {"names": ["bark_1", "yes_1", "no_1", "happy_1"]}
        return ctl, r

    def go(self, ctl, secs, until=lambda: False):
        t0 = self.clock.t
        while self.clock.t - t0 < secs and not until():
            self.clock.t += .1
            ctl.step(self.clock.t)


class ChargeCycleTest(Base):
    def on_the_pad(self, soc):
        ctl, r = self.world((-2.6, .2, math.pi), soc)
        scan, pose = r.take_clouds, r.pose                       # undocking wants the real LiDAR as the source
        r.take_clouds = lambda: [(p, q[:3] + ("lidar",)) for p, q in scan()]
        r.pose = lambda: pose()[:3] + ("lidar",)
        ctl.grid.src = ctl.pad.src = "lidar"
        ctl.lock_map.src = "lidar"
        r.lying = True
        r.charging = lambda: r.lying
        act = r.action

        def action(name):
            if name in ("recovery", "standdown"):
                r.lying = name == "standdown"
                r.state.body_height = .1 if r.lying else .32
            return act(name)
        r.action = action
        r.state.body_height = .1
        ctl.dockrun = SimpleNamespace(phase="docked", active=lambda: False, since=self.clock.t, lidar_off=False, started=0., result="")
        return ctl, r

    def test_leaves_when_charged_and_wanders_on(self):
        ctl, r = self.on_the_pad(89)
        ctl.roam = True
        self.go(ctl, 30)
        self.assertEqual(r.actions, [])                          # not yet
        r.battery = 90
        self.go(ctl, 60, lambda: ctl.auto)
        self.assertEqual(r.actions, ["recovery", "balancestand"])
        self.assertTrue(ctl.auto)
        self.assertGreater(r.x, -2.2)
        self.assertEqual(r.collisions, 0)
        self.go(ctl, 5)
        self.assertEqual(ctl.state, "WANDER")

    def test_the_button_works_at_any_battery(self):
        for roam in (False, True):
            ctl, r = self.on_the_pad(50)
            ctl.roam = roam
            self.go(ctl, 5)
            self.assertTrue(ctl.api("/api/undock", {})["ok"])
            self.assertFalse(ctl.api("/api/undock", {})["ok"])                 # already on its way
            self.go(ctl, 60, lambda: not ctl.leaving)
            self.assertEqual(r.actions, ["recovery", "balancestand"])
            self.assertGreater(r.x, -2.2)
            self.assertEqual(ctl.auto, roam)                                      # as it was before
            self.assertEqual(r.collisions, 0)
            self.assertIn("not on the charger", ctl.api("/api/undock", {})["error"])

    def test_waits_until_the_lidar_is_back(self):
        """Switched off on the charger, it needs a while. It backed out on the last picture from before and gave up after 5 s: 2026-12-23."""
        ctl, r = self.on_the_pad(50)
        self.go(ctl, 3)
        x, back = r.x, self.clock.t + 40
        r.age = lambda t: 0. if self.clock.t > back else 9.
        ctl.api("/api/undock", {"sure": True})
        self.go(ctl, 30)
        self.assertEqual((r.x, ctl.dockrun.phase), (x, "getup"))
        self.go(ctl, 60, lambda: not ctl.leaving)
        self.assertGreater(r.x, x + .4)

    def test_the_button_after_a_restart_on_the_pad(self):
        """It has never seen the floor behind. Somebody looked: go. Something on the map there still stops it.
        (The LiDAR is blind straight behind: that is why the app asks to look first.)"""
        for sure, wall in ((False, False), (True, False), (True, True)):
            ctl, r = self.on_the_pad(50)
            self.go(ctl, 3)
            real = ctl.grid.local

            def local(*a, **k):
                v = real(*a, **k)
                x, y = np.meshgrid(v.ox + (np.arange(v.known.shape[0]) + .5) * RES, v.oy + (np.arange(v.known.shape[1]) + .5) * RES, indexing="ij")
                v.known = v.known & (x < ctl.pose[0] + .3)                        # it looks to -x, behind is +x
                return v
            if wall:
                (i, j), (k, m) = ctl.grid.cell(-2.0, -.3), ctl.grid.cell(-1.8, .7)
                ctl.grid.known[i:k, j:m], ctl.grid.ev[i:k, j:m] = True, 6.
            with patch.object(ctl.grid, "local", local):
                ctl.api("/api/undock", {"sure": sure})
                self.go(ctl, 150, lambda: not ctl.leaving)
            self.assertEqual(r.collisions, 0)
            self.assertFalse(ctl.leaving)
            self.assertEqual(r.x > -2.2, sure and not wall, (sure, wall, r.x))

    def test_stays_when_somebody_sent_it_to_charge(self):
        ctl, r = self.on_the_pad(95)
        ctl.roam = True
        ctl.api("/api/home", {"on": True})                       # already there: the wish counts all the same
        self.go(ctl, 60)
        self.assertEqual(r.actions, [])
        ctl.api("/api/auto", {"on": True})                       # wandering wanted again: off it goes
        self.go(ctl, 60, lambda: bool(r.actions) and not ctl.leaving)
        self.assertEqual(r.actions, ["recovery", "balancestand"])
        self.assertGreater(r.x, -2.2)

    def test_sent_from_the_room_it_stays_its_own_idea_does_not(self):
        ctl, r = self.world((0., 0., 0.), 95)
        ctl.roam = True
        with patch.object(ctl, "_go_home", return_value=None):
            self.assertTrue(ctl.api("/api/home", {"on": True})["ok"])
            self.assertTrue(ctl.stay)
            r.battery, ctl.low_since = 5, -1e9
            ctl._check_low_battery(True, False, self.clock.t)
        self.assertFalse(ctl.stay)

    def test_clearing_the_map_waits_for_the_next_step(self):
        ctl, r = self.world()
        self.go(ctl, 5)
        ox = ctl.grid.ox
        ctl.api("/api/map/reset", {})
        self.assertEqual(ctl.grid.ox, ox)
        with patch.object(ctl, "reset_map", wraps=ctl.reset_map) as m:
            self.go(ctl, 2)
        self.assertEqual(m.call_count, 1)

    def test_a_trick_from_the_remote_is_not_a_fall(self):
        ctl, r = self.world()
        r.state.imu_state.rpy, r.state.error_code = [0, -1.3, 0], 2011
        self.go(ctl, 10)
        self.assertNotIn("fell", [q["kind"] for q in ctl.alerts.list()])
        r.state.error_code = 1001                                                     # not a trick (any more), and still on its side
        self.go(ctl, 4)
        self.assertIn("fell", [q["kind"] for q in ctl.alerts.list()])

    def test_heart_is_not_a_fall(self):
        ctl, r = self.world()
        r.state.imu_state.rpy = [0, -1.3, 0]
        ctl.trick_until = self.clock.t + 10
        self.go(ctl, 8)
        self.assertNotIn("fell", [q["kind"] for q in ctl.alerts.list()])
        self.go(ctl, 6)
        self.assertIn("fell", [q["kind"] for q in ctl.alerts.list()])

    def test_stood_up_by_hand_and_lying_elsewhere_is_not_docked(self):
        """2026-12-23: stood up from the charger in the app, lay down in the room later, and wanted to back off a charger."""
        ctl, r = self.on_the_pad(62)
        ctl.roam = True
        self.go(ctl, 3)
        r.action("recovery")
        self.go(ctl, 6)
        r.action("standdown")
        r.charging = lambda: False
        r.actions.clear()
        self.go(ctl, 100)
        self.assertEqual((r.actions, ctl.leaving), ([], False))

    def test_the_current_is_gone_it_docks_again(self):
        ctl, r = self.on_the_pad(62)
        ctl.roam = True
        self.go(ctl, 3)
        r.charging = lambda: False                              # still lying there
        self.go(ctl, 90, lambda: ctl.leaving)
        self.assertTrue(ctl.leaving)

    def test_hot_motors_stay_on_the_charger(self):
        ctl, r = self.on_the_pad(95)
        ctl.roam, ctl.heat.state, ctl.heat.over, ctl.heat.hot_t = True, "hot", 1, 1e9
        self.go(ctl, 40)
        self.assertEqual(r.actions, [])

    def test_stays_when_nobody_wanted_it_to_wander(self):
        ctl, r = self.on_the_pad(100)
        self.go(ctl, 60)
        self.assertEqual(r.actions, [])

    def test_stop_and_remote_while_leaving(self):
        for how in ("stop", "remote"):
            ctl, r = self.on_the_pad(95)
            ctl.roam = True
            self.go(ctl, 30, lambda: ctl.leaving)
            self.go(ctl, 1)
            if how == "stop":
                ctl.api("/api/stop", {})
            else:
                r.remote = True
            self.go(ctl, 1)
            r.remote = False
            x = r.x
            self.go(ctl, 90)
            self.assertFalse(ctl.leaving or ctl.auto)
            self.assertAlmostEqual(r.x, x, delta=.02)

    def test_waits_for_whoever_stands_behind(self):
        ctl, r = self.on_the_pad(95)
        ctl.roam = True
        i, j = ctl.grid.cell(-2.1, .2)
        ctl._start_undock("test", self.clock.t)
        with patch.object(wander.undock.Undock, "_free", return_value=(.1, .1)):
            self.go(ctl, 30)
            self.assertAlmostEqual(r.x, -2.6, delta=.02)
        self.go(ctl, 20, lambda: ctl.auto)
        self.assertTrue(ctl.auto)

    def test_goes_home_again_after_somebody_touched_the_remote(self):
        ctl, r = self.world(battery=20)
        ctl._start_dock = lambda: "waiting"
        ctl.auto = True
        self.go(ctl, 30, lambda: ctl.home is not None)
        r.remote = True
        self.go(ctl, 1)
        r.remote = False
        first = ctl.home
        self.assertFalse(first.active())
        self.go(ctl, 60, lambda: ctl.home is not first)
        self.assertTrue(ctl.home is not first and ctl.home.active())


if __name__ == "__main__":
    unittest.main()
