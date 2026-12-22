"""Tests for dock.py on synthetic geometry. Run from go2_brain/:  python3 -m unittest tests.test_dock -v"""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import dock as D  # noqa: E402

WALL_X = 0.77           # world: wall is the line x = WALL_X, robot faces +x
TAG_Y = 0.05            # tag on the wall at y = TAG_Y
IMG_W = 1920


def body(p, pose):
    x, y, th = pose
    c, s = math.cos(th), math.sin(th)
    d = np.asarray(p, np.float64)[..., :2] - [x, y]
    return np.stack([c * d[..., 0] + s * d[..., 1], -s * d[..., 0] + c * d[..., 1]], -1)


TAG_Z = -0.05           # tag centre height against the camera (it sits a bit below the image centre)
IMG_H = 1080


def observe(pose, rng=None, noise_px=0.0):
    """The dock tag as the front camera would see it from pose (same pinhole model as dock.py)."""
    h = D.TAG_SIZE_M / 2
    world = {"lt": (WALL_X, TAG_Y + h, TAG_Z + h), "rt": (WALL_X, TAG_Y - h, TAG_Z + h),
             "rb": (WALL_X, TAG_Y - h, TAG_Z - h), "lb": (WALL_X, TAG_Y + h, TAG_Z - h)}
    px = {}
    for k, (wx, wy, wz) in world.items():
        bx, by = body([wx, wy], pose)
        X, Y, Z = -by, -wz, bx - D.CAM_X
        u, v = IMG_W / 2 + D.FOCAL_PX * X / Z, IMG_H / 2 + D.FOCAL_PX * Y / Z
        if noise_px and rng is not None:
            u, v = u + rng.normal(0, noise_px), v + rng.normal(0, noise_px)
        px[k] = [u, v]
    c = [px["lb"], px["rb"], px["rt"], px["lt"]]
    side = np.mean([np.hypot(*np.subtract(c[i], c[(i + 1) % 4])) for i in range(4)])
    return {"corners": c, "img": [IMG_W, IMG_H], "cx": float(np.mean([q[0] for q in c])), "side": float(side)}


class DockPlanTest(unittest.TestCase):
    def setUp(self):
        self.rng = np.random.default_rng(1)
        self.teach_pose = (0.0, 0.0, math.radians(-2.7))       # taught: a bit turned right, like the real one
        tag = observe(self.teach_pose)
        v = D.tag_view(tag)
        self.teach = {"D": v[0], "l": v[1], "yaw": v[2], "bearing": D.bearing(tag), "side": tag["side"]}

    def check_back(self, pose, tol_m=0.01, tol_deg=0.5, tags=None):
        r = D.plan(tags or [observe(pose)], self.teach)
        self.assertTrue(r["ok"], r)
        self.assertFalse(r["far"], r)
        x0, y0, th0 = self.teach_pose
        want = body([x0, y0], pose)                                  # where the taught spot is, in the body frame
        n = np.array([math.cos(math.radians(r["e_yaw"] + self.teach["yaw"])),
                      math.sin(math.radians(r["e_yaw"] + self.teach["yaw"]))])
        got = r["e_d"] * n + r["e_l"] * np.array([-n[1], n[0]])
        self.assertLess(np.linalg.norm(got - want), tol_m, (pose, got, want))
        self.assertAlmostEqual(r["e_yaw"], math.degrees(th0 - pose[2]), delta=tol_deg)
        return r

    def test_pose_from_corners(self):
        v = D.tag_view(observe((0.0, 0.0, 0.0)))
        self.assertAlmostEqual(v[0], WALL_X, delta=0.002)           # distance to the tag plane from the body centre
        self.assertAlmostEqual(v[1], TAG_Y, delta=0.002)            # tag is 5 cm to the left
        self.assertAlmostEqual(v[2], 0.0, delta=0.2)

    def test_at_teach_pose(self):
        r = self.check_back(self.teach_pose)
        self.assertTrue(r["at_dock"] and r["aimed"])
        self.assertEqual(r["cmd"], (0.0, 0.0, 0.0))

    def test_many_near_poses(self):
        for x in (-0.25, -0.1, 0.0):
            for y in (-0.1, 0.0, 0.08):
                for deg in (-12, 0, 10):
                    self.check_back((x, y, math.radians(deg)))

    def test_noisy_corners_median(self):
        pose = (-0.15, 0.05, math.radians(6))
        tags = [observe(pose, self.rng, noise_px=0.7) for _ in range(5)]
        self.check_back(pose, tol_m=0.03, tol_deg=3.0, tags=tags)

    def test_small_offset_not_at_dock(self):
        r = self.check_back((0.0, 0.06, self.teach_pose[2]))
        self.assertFalse(r["at_dock"])
        self.assertLess(r["cmd"][1], 0)                             # 6 cm too far left -> slide right
        self.assertGreaterEqual(abs(r["cmd"][1]), D.V_MIN - 1e-3)   # never a speed too small to move

    def test_inside_tolerance_is_at_dock(self):
        r = self.check_back((0.02, 0.03, self.teach_pose[2] + math.radians(6)))
        self.assertTrue(r["at_dock"])

    def test_no_tag(self):
        self.assertFalse(D.plan([], self.teach)["ok"])

    def test_far_mode_heads_for_the_tag(self):
        tag = observe((-2.2, 0.3, math.radians(-30)))                # turned 30 deg right: tag far to the left
        r = D.plan([tag], self.teach)
        self.assertTrue(r["ok"] and r["far"], r)
        self.assertGreater(r["cmd"][2], 0)                          # turn left first
        self.assertEqual(r["cmd"][0], 0.0)                          # and do not walk yet
        r = D.plan([observe((-2.2, TAG_Y, self.teach_pose[2]))], self.teach)
        self.assertTrue(r["far"])
        self.assertGreater(r["cmd"][0], 0)                          # straight at it: walk

    def test_far_until_half_size_then_near(self):
        self.assertTrue(D.plan([observe((-1.0, 0.0, 0.0))], self.teach)["far"])
        self.assertFalse(D.plan([observe((-0.2, 0.0, 0.0))], self.teach)["far"])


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
