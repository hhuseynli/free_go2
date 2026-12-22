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


def at(dist, y=None, deg=0.0):
    """Pose whose camera is `dist` m from the tag plane, straight in front of it unless y is given."""
    return (WALL_X - D.CAM_X - dist, TAG_Y if y is None else y, math.radians(deg))


class DockPlanTest(unittest.TestCase):
    def setUp(self):
        self.rng = np.random.default_rng(1)

    def test_distance_from_size(self):
        r = D.plan([observe(at(0.60))])
        self.assertAlmostEqual(r["dist"], 0.60, delta=0.01)

    def test_walks_in_with_tag_centred(self):
        r = D.plan([observe(at(1.5))])
        self.assertTrue(r["ok"] and r["far"])
        self.assertGreater(r["cmd"][0], 0.05)                       # walk
        self.assertEqual(r["cmd"][2], 0.0)                          # tag already centred: no turn
        self.assertFalse(r["at_dock"])

    def test_turns_first_when_tag_far_off_centre(self):
        r = D.plan([observe(at(1.5, deg=-30))])                     # turned 30 deg right: tag on the left
        self.assertEqual(r["cmd"][0], 0.0)
        self.assertGreater(r["cmd"][2], 0)
        r = D.plan([observe(at(1.5, deg=8))])                       # slightly off: walk and turn together
        self.assertGreater(r["cmd"][0], 0)
        self.assertLess(r["cmd"][2], 0)

    def test_slows_down_near(self):
        far, near = D.plan([observe(at(1.5))]), D.plan([observe(at(0.40))])
        self.assertLess(near["cmd"][0], far["cmd"][0])
        self.assertGreaterEqual(near["cmd"][0], D.V_MIN - 1e-6)

    def test_stops_at_33_cm_and_is_docked_when_centred(self):
        r = D.plan([observe(at(0.33))])
        self.assertFalse(r["far"])
        self.assertTrue(r["at_dock"] and r["aimed"])
        self.assertEqual(r["cmd"], (0.0, 0.0, 0.0))

    def test_centres_at_33_cm(self):
        r = D.plan([observe(at(0.33, deg=10))])                     # there, but turned: tag on the right
        self.assertGreaterEqual(abs(r["cmd"][2]), D.W_MIN - 1e-6)
        self.assertFalse(r["at_dock"])
        self.assertEqual(r["cmd"][0], 0.0)
        self.assertLess(r["cmd"][2], 0)                             # turn right to centre it

    def test_in_place_band_has_hysteresis(self):
        r = D.plan([observe(at(0.33, deg=3))])                      # tag ~5.7 deg off (camera swings too): in place
        self.assertTrue(D.CENTER_DEG < abs(r["e_b"]) < D.CENTER_OK_DEG, r)
        self.assertTrue(r["at_dock"])
        self.assertFalse(r["aimed"])
        self.assertLess(r["cmd"][2], 0)
        self.assertGreaterEqual(abs(r["cmd"][2]), D.W_MIN - 1e-6)   # never a turn too small to move

    def test_backs_up_when_too_close(self):
        r = D.plan([observe(at(0.25))])
        self.assertLess(r["cmd"][0], 0)
        self.assertFalse(r["at_dock"])

    def test_median_of_noisy_frames(self):
        tags = [observe(at(0.33, deg=1), self.rng, noise_px=1.0) for _ in range(5)]
        self.assertTrue(D.plan(tags)["at_dock"])

    def test_no_tag(self):
        self.assertFalse(D.plan([])["ok"])

    def test_pose_from_corners_kept_for_diagnostics(self):
        v = D.tag_view(observe((0.0, 0.0, 0.0)))
        self.assertAlmostEqual(v[0], WALL_X, delta=0.002)
        self.assertAlmostEqual(v[1], TAG_Y, delta=0.002)
        self.assertAlmostEqual(v[2], 0.0, delta=0.2)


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
