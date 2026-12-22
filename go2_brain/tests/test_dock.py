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
    side = D.FOCAL_PX * 0.1 / math.hypot(tp[0] - D.CAM_X, tp[1])
    return {"cx": cx, "img": [IMG_W, 1080], "side": side}, wall


class DockPlanTest(unittest.TestCase):
    def setUp(self):
        self.rng = np.random.default_rng(1)
        self.teach_pose = (0.0, 0.0, math.radians(-2.7))       # taught: a bit turned right, like the real one
        tag, wall = observe(self.teach_pose, self.rng)
        v = D.view_coords(tag, wall)
        self.teach = {"D": v[0], "l": v[1], "yaw": v[2], "bearing": D.bearing(tag), "side": tag["side"]}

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
        r = self.check_back((0.0, 0.06, self.teach_pose[2]))
        self.assertFalse(r["at_dock"])
        self.assertLess(r["cmd"][1], 0)                             # 6 cm too far left -> slide right
        self.assertGreaterEqual(abs(r["cmd"][1]), D.V_MIN - 1e-3)   # never a speed too small to move

    def test_inside_tolerance_is_at_dock(self):
        r = self.check_back((0.02, 0.03, self.teach_pose[2] + math.radians(6)))
        self.assertTrue(r["at_dock"])

    def test_missing_inputs(self):
        tag, wall = observe(self.teach_pose, self.rng)
        self.assertFalse(D.plan(None, wall, self.teach)["ok"])
        self.assertFalse(D.plan(tag, None, self.teach)["ok"])
        weak = dict(wall, inliers=10)
        self.assertFalse(D.plan(tag, weak, self.teach)["ok"])
        side = dict(wall, yaw_deg=91.5)
        self.assertFalse(D.plan(tag, side, self.teach)["ok"])     # close to the tag: never drive blind

    def test_far_mode_heads_for_the_tag(self):
        tag, _ = observe((-2.2, 0.3, math.radians(-30)), self.rng)    # turned 30 deg right: tag far to the left
        r = D.plan(tag, None, self.teach)
        self.assertTrue(r["ok"] and r["far"], r)
        self.assertGreater(r["cmd"][2], 0)                          # turn left first
        self.assertEqual(r["cmd"][0], 0.0)                          # and do not walk yet
        tag, _ = observe((-2.2, TAG_Y, self.teach_pose[2]), self.rng)
        r = D.plan(tag, None, self.teach)
        self.assertGreater(r["cmd"][0], 0)                          # straight at it: walk

    def test_side_wall_cannot_win(self):
        front = np.column_stack([np.full(300, 2.6), np.linspace(-0.6, 0.6, 300), np.full(300, 0.3)])
        side = np.column_stack([np.linspace(0.2, 3.5, 900), np.full(900, -0.5), np.full(900, 0.3)])
        w = fit_wall(np.vstack([front, side]), max_yaw=D.MAX_WALL_YAW)
        self.assertLess(abs(w["yaw_deg"]), 5)
        self.assertAlmostEqual(w["dist"], 2.6, delta=0.02)


def P(e_d=0.0, e_l=0.0, e_yaw=0.0):
    """A plan as dock.plan() would return it."""
    at = abs(e_d) < D.TOL_D and abs(e_l) < D.TOL_L and abs(e_yaw) < D.TOL_YAW
    aimed = abs(e_d) < D.AIM_D and abs(e_l) < D.AIM_L and abs(e_yaw) < D.AIM_YAW
    return {"ok": True, "e_d": e_d, "e_l": e_l, "e_yaw": e_yaw, "at_dock": at, "aimed": aimed,
            "cmd": (0.0, 0.0, 0.0) if aimed else (0.08, 0.0, 0.0)}


LOST = {"ok": False, "why": "tag yoxdur"}


class DockRunTest(unittest.TestCase):
    def run_until(self, r, t, plan, charging=False, lying=False, until=None, step=0.1, limit=200.0, soc=None):
        out = []
        while t < limit:
            o = r.step(t, plan, charging, lying, soc)
            out.append((round(t, 1), r.phase) + o)
            t += step
            if until is not None and r.phase == until:
                break
        return t, out

    def test_normal_dock(self):
        r = D.DockRun(0.0, log=lambda m: None)
        cmd, act, _ = r.step(0.0, P(e_d=0.5), False, False)
        self.assertEqual((r.phase, cmd[0] > 0, act), ("approach", True, None))
        t, out = self.run_until(r, 0.1, P(e_d=0.01, e_yaw=2), until="lie")
        self.assertIn("standdown", [o[3] for o in out])             # lay down once, after settling
        self.assertEqual([o[3] for o in out].count("standdown"), 1)
        settle_t = [o[0] for o in out if o[1] == "settle"]
        self.assertGreaterEqual(t - settle_t[0], D.DockRun.SETTLE_S)
        t, out = self.run_until(r, t, None, charging=True, lying=True, until="docked")
        self.assertEqual(r.result, "docked")
        self.assertFalse(r.active())

    def test_good_enough_when_stalled(self):
        r = D.DockRun(0.0, log=lambda m: None)
        t, out = self.run_until(r, 0.0, P(e_d=0.035, e_l=-0.03, e_yaw=7), until="settle")   # inside outer band only
        self.assertGreaterEqual(t, D.DockRun.STALL_S)
        self.assertLess(t, D.DockRun.STALL_S + 1)

    def test_no_charge_retries_then_gives_up(self):
        r = D.DockRun(0.0, log=lambda m: None)
        t, acts = 0.0, []
        for attempt in range(1, 4):
            self.assertEqual(r.attempt, attempt)
            t, out = self.run_until(r, t, P(), until="lie")
            t, out2 = self.run_until(r, t, P(), lying=True, until="standup" if attempt < 3 else "failed")
            acts += [o[3] for o in out + out2 if o[3]]
            if attempt < 3:
                t, out3 = self.run_until(r, t, P(), until="approach")
                self.assertTrue(any(o[2] is not None and o[2] != "stop" and o[2][0] < 0 for o in out3))   # backed off
        self.assertEqual(r.phase, "failed")
        self.assertEqual(acts.count("standdown"), 3)
        self.assertEqual(acts.count("standup"), 2)
        self.assertEqual(r.step(t, P(), False, True)[0], "stop")

    def test_lost_view(self):
        r = D.DockRun(0.0, log=lambda m: None)
        cmd, act, info = r.step(1.0, LOST, False, False)
        self.assertEqual(cmd, "stop")                                # stop and wait, do not guess
        t, out = self.run_until(r, 1.0, LOST, until="failed")
        self.assertGreater(t, D.DockRun.LOST_S)
        self.assertNotIn("backoff", [o[1] for o in out])             # never backs off blind
        self.assertTrue(all(o[2] == "stop" for o in out))

    def test_new_attempt_has_a_fresh_clock(self):
        r = D.DockRun(0.0, log=lambda m: None)
        t, _ = self.run_until(r, 0.0, P(), until="lie")
        t, _ = self.run_until(r, t, None, lying=True, until="approach")   # no charge -> stand up, back off
        o = r.step(t + 1.0, LOST, False, False)
        self.assertEqual(r.phase, "approach")                        # 1 s without view is not 6 s

    def test_settle_interrupted(self):
        r = D.DockRun(0.0, log=lambda m: None)
        self.run_until(r, 0.0, P(), until="settle")
        r.step(0.5, P(e_d=0.2), False, False)                        # pushed out of place
        self.assertEqual(r.phase, "approach")

    def test_lidar_off_and_on(self):
        r = D.DockRun(0.0, log=lambda m: None)
        t, _ = self.run_until(r, 0.0, P(), until="lie")
        t, _ = self.run_until(r, t, None, charging=True, lying=True, until="docked")
        t, out = self.run_until(r, t, None, charging=True, lying=True, limit=t + 12, soc=60)
        self.assertEqual([o[3] for o in out].count("lidar_off"), 1)
        o = r.step(t, None, True, True, 85)
        self.assertEqual(o[1], "lidar_on")


if __name__ == "__main__":
    unittest.main()
