"""Offline tests. Distances from the 71 cm path-blocked event on the Go2."""
import unittest

import numpy as np

import dock40
import dock_space
import gridnav
import nav


class StationEdgeTest(unittest.TestCase):
    def setUp(self):
        self.pose = (0., 0., 0., "lidar")
        self.cmd = (.25, 0., -.049)
        self.p = dict(dist=.713, e_b=-2.8, locked=True, centred=True, cmd=self.cmd)
        self.occ = np.zeros((100, 100), bool)
        self.occ[72, 47:52] = True
        self.known = np.ones_like(self.occ)
        self.floor = np.tile([1.6, 0., -.32], (450, 1))
        self.cam = np.array([[.69, y, .35] for y in [.22,.222,.224,.227,.23,.24]])
        self.obs = nav.Obstacles(self.floor, self.cam)

    def filter(self):
        view = gridnav.LocalView(-2.5, -2.5, self.occ, self.known)
        def corridor():
            return dock_space.station_corridor(view, self.pose, self.p, self.obs, dock40.TARGET_M)
        return nav.dock_filter(self.cmd, self.obs, self.p["dist"], corridor)[0][0]

    def test_recorded_edge_is_excluded_only_for_docking(self):
        self.assertEqual(nav.dock_filter(self.cmd, self.obs, .713)[0][0], 0.)
        original = self.obs.xy.copy()
        self.assertEqual(self.filter(), .25)
        np.testing.assert_array_equal(original, self.obs.xy)
        self.assertAlmostEqual(self.obs.clear(0.), .33, places=4)

    def test_lidar_cannot_be_masked(self):
        self.obs = nav.Obstacles(np.vstack((self.floor, [.69, .22, 0.])), self.cam)
        self.assertEqual(self.filter(), 0.)

    def test_central_obstacle(self):
        self.obs = nav.Obstacles(self.floor, np.vstack((self.cam, [.69,.0,.3])))
        self.assertEqual(self.filter(), 0.)

    def test_unrelated_obstacle_at_edge(self):
        self.obs.add_points([[.54,.23]])
        self.assertEqual(self.filter(), 0.)

    def test_turn_towards_edge(self):
        self.p["e_b"] = 2.8
        self.cmd = self.p["cmd"] = (.25,0.,.049)
        self.assertEqual(self.filter(), 0.)

    def test_requires_tag_and_map(self):
        self.p["locked"] = False
        self.assertEqual(self.filter(), 0.)
        self.p["locked"] = True
        self.occ[:] = False
        self.assertEqual(self.filter(), 0.)

    def test_unknown_path(self):
        self.known[:] = False
        self.assertEqual(self.filter(), 0.)

    def test_blocked_map(self):
        self.occ[60, 50] = True
        self.assertEqual(self.filter(), 0.)

    def test_emergency_stop_not_overridden(self):
        obs = nav.Obstacles(self.floor, np.tile([.47,.225,.4], (20,1)))
        self.assertEqual(nav.dock_filter(self.cmd, obs, .53, lambda: 5.)[0][0], 0.)

    def test_no_single_echo_exception(self):
        self.obs = nav.Obstacles(self.floor, self.cam[:1])                 # one stray point 33 cm ahead: noise
        self.assertEqual(self.filter(), .25)
        near = nav.Obstacles(self.floor, np.array([[.55, .0, .35]]))       # one right at the nose: stop
        self.assertEqual(nav.dock_filter(self.cmd, near, .713)[0][0], 0.)
        three = nav.Obstacles(self.floor, np.array([[.69, y, .35] for y in (0., .02, .04)]))
        self.assertEqual(nav.dock_filter(self.cmd, three, .713)[0][0], 0.)
