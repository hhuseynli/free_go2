"""Tests for dock.py on synthetic geometry. Run from go2_brain/:  python3 -m unittest tests.test_dock -v"""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import dock as D  # noqa: E402
from dock_teach import fit_wall  # noqa: E402

WALL_X = 0.77           # world: wall is the line x = WALL_X, robot faces +x
TAG_Y = 0.05            # tag on the wall at y = TAG_Y
IMG_W = 1920


def body(p, pose):
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    d = np.asarray(p, np.float64) - [x, y]
    return np.stack([c * d[..., 0] + s * d[..., 1], -s * d[..., 0] + c * d[..., 1]], -1)


def observe(pose, rng):
    """What the robot would see from pose: (tag dict, wall dict) through dock's own camera model."""
    ys = np.linspace(-1.5, 1.5, 3000) + pose[1]
    wp = np.stack([np.full_like(ys, WALL_X) + rng.normal(0, 0.005, ys.shape), ys], 1)
    b = body(wp, pose)
    pts = np.column_stack([b, rng.uniform(0.0, 0.5, len(b))])
    wall = fit_wall(pts)
    wall = {k: v for k, v in wall.items() if not k.startswith("_")}
    tp = body([WALL_X, TAG_Y], pose)
    bearing = math.atan2(tp[1], tp[0] - D.CAM_X)
    cx = IMG_W / 2.0 - D.FOCAL_PX * math.tan(bearing)
    return {"cx": cx, "img": [IMG_W, 1080]}, wall


class DockPlanTest(unittest.TestCase):
    def setUp(self):
        self.rng = np.random.default_rng(1)
        self.teach_pose = (0.0, 0.0, math.radians(-2.7))       # taught: a bit turned right, like the real one
        tag, wall = observe(self.teach_pose, self.rng)
        v = D.view_coords(tag, wall)
        self.teach = {"D": v[0], "l": v[1], "yaw": v[2]}

    def check_back(self, pose, tol_m=0.01, tol_deg=0.5):
        tag, wall = observe(pose, self.rng)
        r = D.plan(tag, wall, self.teach)
        self.assertTrue(r["ok"], r)
        x0, y0, th0 = self.teach_pose
        want = body([x0, y0], pose)                                  # where the taught spot is, in the body frame
        n = np.asarray(wall["normal"])
        got = r["e_d"] * n + r["e_l"] * np.array([-n[1], n[0]])
        self.assertLess(np.linalg.norm(got - want), tol_m, (pose, got, want))
        self.assertAlmostEqual(r["e_yaw"], math.degrees(th0 - pose[2]), delta=tol_deg)
        return r

    def test_at_teach_pose(self):
        r = self.check_back(self.teach_pose)
        self.assertTrue(r["at_dock"])
        self.assertEqual(r["cmd"], (0.0, 0.0, 0.0))

    def test_straight_back(self):
        r = self.check_back((-1.0, 0.0, self.teach_pose[2]))
        self.assertGreater(r["cmd"][0], 0.05)                       # drive forward
        self.assertFalse(r["at_dock"])

    def test_off_to_the_right_and_turned(self):
        r = self.check_back((-0.8, -0.3, math.radians(15)))
        self.assertLess(r["cmd"][2], 0)                             # turned left of taught -> turn right
        self.assertLessEqual(math.hypot(*r["cmd"][:2]), D.V_MAX + 1e-3)   # components rounded to mm/s

    def test_many_poses(self):
        for x in (-1.5, -0.6, -0.1):
            for y in (-0.4, 0.0, 0.3):
                for deg in (-20, 0, 12):
                    self.check_back((x, y, math.radians(deg)))

    def test_small_offset_not_at_dock(self):
        r = self.check_back((0.0, 0.04, self.teach_pose[2]))
        self.assertFalse(r["at_dock"])
        self.assertLess(r["cmd"][1], 0)                             # 4 cm too far left -> slide right

    def test_missing_inputs(self):
        tag, wall = observe(self.teach_pose, self.rng)
        self.assertFalse(D.plan(None, wall, self.teach)["ok"])
        self.assertFalse(D.plan(tag, None, self.teach)["ok"])
        weak = dict(wall, inliers=10)
        self.assertFalse(D.plan(tag, weak, self.teach)["ok"])
        side = dict(wall, yaw_deg=91.5)
        self.assertFalse(D.plan(tag, side, self.teach)["ok"])


if __name__ == "__main__":
    unittest.main()
