"""No DDS. Exercise the real controller against local maps and simulated pose feedback."""
import math
import unittest
from unittest.mock import Mock, patch
from types import SimpleNamespace

import numpy as np

import cars
import dock40
import dock_space
import gridnav
import nav
import wander


def obstacles():
    return nav.Obstacles(np.tile([1.8, 0., -.32], (480, 1)))


def visual(distance=2.1, angle=-24):
    return dict(img=[1920, 1080], cx=960-1100*math.tan(math.radians(angle)), side=110/distance)


def blocked_grid():
    # A single rear-left cell overlaps the left hind leg during a clockwise turn.
    occ = np.zeros((80, 80), bool)
    occ[34, 45] = True
    return gridnav.LocalView(-2., -2., occ, np.ones_like(occ))



_no_recovery = [patch.object(dock40.DockRun, k, 0) for k in ("RECOVERIES", "SHIFTS", "LIE_AGAIN")]


def setUpModule():
    """Here every fault must end the attempt; helping itself afterwards is tested in test_dock_line."""
    for q in _no_recovery:
        q.start()


def tearDownModule():
    for q in _no_recovery:
        q.stop()


class SpaceTest(unittest.TestCase):
    def setUp(self):
        self.run = dock40.DockRun(0, log=Mock())
        self.pose = (0., 0., 0., "lidar")
        self.obs = obstacles()
        self.view = blocked_grid()
        self.p = dock40.plan([visual()] * 3)
        self.run.turn_limited(0, self.p)

    def step(self, t, **kw):
        args = dict(view=self.view, pose=self.pose, obs=self.obs)
        args.update(kw)
        return self.run.step(t, self.p, 0., False, **args)

    def test_wait_stop_move_then_realign(self):
        self.assertEqual(self.step(.2)[0], "stop")
        self.assertEqual(self.step(.5, still=False)[0], "stop")
        self.assertEqual(self.step(.7)[0], (dock_space.SPEED, 0., 0.))
        self.assertIn(self.run.advance.distance, dock_space.DISTANCES)
        self.pose = (self.run.advance.distance, 0., 0., "lidar")
        self.assertEqual(self.step(1.3)[0], "stop")
        self.assertEqual(self.run.phase, "recheck")
        self.assertEqual(self.step(2.)[0], "stop")
        self.assertEqual(self.step(2.1)[0], (0., 0., -dock40.TURN))
        self.run.turn_limited(2.2, self.p)
        self.assertEqual(self.run.phase, "failed")

    def test_unknown_cells(self):
        self.view.known[:] = False
        self.assertEqual(self.step(.5)[0], "stop")
        self.assertFalse(self.run.active())

    def test_no_clear_turn(self):
        self.view.occ[38:50,44:48] = True
        self.view = gridnav.LocalView(-2., -2., self.view.occ, self.view.known)
        self.assertEqual(self.step(.5)[0], "stop")
        self.assertEqual(self.run.phase, "failed")

    def test_blocked_ahead(self):
        self.obs.add_points([[.62, .0]])
        self.assertEqual(self.step(.5)[0], "stop")
        self.assertFalse(self.run.active())

    def test_stalls(self):
        self.step(.5)
        self.assertEqual(self.step(1.6)[0], "stop")
        self.assertIn("stalled", self.run.result)

    def test_front_coverage_required(self):
        self.assertEqual(self.step(.5, obs=nav.Obstacles(np.array([[1.8, 0., -.32]])))[0], "stop")
        self.assertFalse(self.run.active())

    def test_new_obstacle(self):
        self.assertEqual(self.step(.5)[0][0], dock_space.SPEED)
        self.obs.add_points([[.7, .1]])
        self.assertEqual(self.step(.6)[0], "stop")
        self.assertFalse(self.run.active())

    def test_loss_of_pose(self):
        self.step(.5)
        self.assertEqual(self.step(.6, pose=None)[0], "stop")
        self.assertFalse(self.run.active())

    def test_lateral_drift(self):
        self.step(.5)
        self.assertEqual(self.step(.6, pose=(.05, .1, 0, "lidar"))[0], "stop")
        self.assertFalse(self.run.active())

    def test_tag_lost_during_step(self):
        self.step(.5)
        self.p = dock40.plan([])
        self.assertEqual(self.step(.6)[0], "stop")
        self.assertFalse(self.run.active())

    def test_camera_stale_during_step(self):
        self.step(.5)
        self.assertEqual(self.step(.6, camera_ok=False)[0], "stop")
        self.assertFalse(self.run.active())

    def test_near_pad(self):
        run = dock40.DockRun(0, log=Mock())
        self.assertEqual(run.turn_limited(0, {"dist": .6})[0], "stop")
        self.assertFalse(run.active())

    def test_controller_reduced_turn(self):
        ctl = wander.Controller.__new__(wander.Controller)
        ctl.robot = Mock()
        ctl.robot.state = SimpleNamespace(body_height=.32, mode=0, imu_state=SimpleNamespace(rpy=[0.,0.,0.]))
        ctl.robot.charging.return_value = False
        ctl.robot.velocity.return_value = (0.,0.,0.)
        ctl.robot.age.return_value = 0.
        ctl.dock_sens = Mock()
        ctl.dock_sens.latest.return_value = ([visual()] * 3, "")
        ctl.grid = SimpleNamespace(src="lidar")
        ctl.map_pending = False
        ctl.cars = cars.Cars()
        ctl.dock_on, ctl.disp = False, None
        run = dock40.DockRun(0, log=Mock())
        with patch.object(wander.time, "monotonic", side_effect=[.05, .55]):
            cmd = ctl._dock_step(run, self.obs, self.view, self.pose)[0]
            self.assertEqual(cmd, "stop")
            self.assertEqual(run.phase, "turn_check")
            self.assertEqual(ctl._dock_step(run, self.obs, self.view, self.pose)[0], (.18, 0., 0.))
