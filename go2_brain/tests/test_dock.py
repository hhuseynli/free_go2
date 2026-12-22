"""Tests for dock.py on synthetic geometry. Run from go2_brain/:  python3 -m unittest tests.test_dock -v"""
import math
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import nav  # noqa: E402
import dock as D  # noqa: E402
import dock_vision  # noqa: E402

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


def observe(pose, rng=None, noise_px=0.0, scaled=True):
    """The dock tag as the front camera would see it from pose (real lens)."""
    h = D.TAG_SIZE_M / 2
    world = {"lt": (WALL_X, TAG_Y + h, TAG_Z + h), "rt": (WALL_X, TAG_Y - h, TAG_Z + h),
             "rb": (WALL_X, TAG_Y - h, TAG_Z - h), "lb": (WALL_X, TAG_Y + h, TAG_Z - h)}
    px, k0 = {}, (D.FOCAL_PX / dock_vision.LENS_F if scaled else 1.0)      # scaled: D.plan() measures distance with FOCAL_PX
    for k, (wx, wy, wz) in world.items():
        bx, by = body([wx, wy], pose)
        X, Y, Z = -by, -wz, bx - D.CAM_X
        u, v = dock_vision.to_pixel(X / Z * k0, Y / Z * k0, IMG_W, IMG_H)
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
        self.assertEqual((r["cmd"][0], r["pulse"]), (D.V_WALK, 0.0))   # walk, without pauses
        self.assertEqual(r["cmd"][2], 0.0)                          # tag already centred: no turn
        self.assertFalse(r["at_dock"])

    def test_turns_first_when_tag_far_off_centre(self):
        r = D.plan([observe(at(1.5, deg=-30))])                     # turned 30 deg right: tag on the left
        self.assertEqual(r["cmd"][0], 0.0)
        self.assertGreater(r["cmd"][2], 0)
        r = D.plan([observe(at(1.5, deg=8))])                       # slightly off: walk and turn together
        self.assertGreater(r["cmd"][0], 0)
        self.assertLess(r["cmd"][2], 0)

    def test_near_walks_steadily(self):
        r = D.plan([observe(at(0.43))])
        self.assertEqual(r["cmd"][0], D.V_PULSE)                    # a speed the robot really walks at
        self.assertEqual(r["pulse"], 0.0)                           # stop-and-go rocked it back every time

    def test_rocking_back_after_the_stop_is_still_in_place(self):
        self.assertTrue(D.plan([observe(at(0.35))])["at_dock"])      # stopped at 0.31, stands at 0.35
        self.assertFalse(D.plan([observe(at(0.375))])["at_dock"])    # as far as the one that did not charge

    def test_stops_at_33_cm_and_is_docked_when_centred(self):
        r = D.plan([observe(at(0.31))])
        self.assertFalse(r["far"])
        self.assertTrue(r["at_dock"] and r["aimed"])
        self.assertEqual(r["cmd"], (0.0, 0.0, 0.0))

    def test_centres_at_33_cm(self):
        r = D.plan([observe(at(0.31, deg=10))])                     # there, but turned: tag on the right
        self.assertEqual(abs(r["cmd"][2]), D.W_TURN)
        self.assertGreater(r["pulse"], 0)
        self.assertFalse(r["at_dock"])
        self.assertEqual(r["cmd"][0], 0.0)
        self.assertLess(r["cmd"][2], 0)                             # turn right to centre it

    def test_in_place_band_has_hysteresis(self):
        rs = [D.plan([observe(at(0.31, deg=g))]) for g in np.arange(0, 14, 0.1)]
        self.assertTrue(all(r["aimed"] for r in rs if abs(r["e_b"]) < 5.9))     # 20:06 run flickered at 3.5
        self.assertGreater(len([r for r in rs if r["at_dock"] and not r["aimed"]]), 5)
        self.assertFalse(any(r["aimed"] and not r["at_dock"] for r in rs))

    def test_backs_up_when_too_close(self):
        r = D.plan([observe(at(0.25))])
        self.assertLess(r["cmd"][0], 0)
        self.assertFalse(r["at_dock"])

    def test_median_of_noisy_frames(self):
        tags = [observe(at(0.31, deg=1), self.rng, noise_px=1.0) for _ in range(5)]
        self.assertTrue(D.plan(tags)["at_dock"])

    def test_no_tag(self):
        self.assertFalse(D.plan([])["ok"])

    def test_pose_from_corners_kept_for_diagnostics(self):
        v = D.tag_view(observe((0.0, 0.0, 0.0), scaled=False))
        self.assertAlmostEqual(v[0], WALL_X, delta=0.002)
        self.assertAlmostEqual(v[1], TAG_Y, delta=0.002)
        self.assertAlmostEqual(v[2], 0.0, delta=0.2)


def P(e_d=0.0, e_l=0.0, e_yaw=0.0):
    """A plan as dock.plan() would return it."""
    at = abs(e_d) < 0.045 and abs(e_yaw) < D.CENTER_OUT_DEG
    aimed = abs(e_d) < 0.03 and abs(e_yaw) < D.CENTER_DEG
    return {"ok": True, "e_d": e_d, "e_l": e_l, "e_yaw": e_yaw, "at_dock": at, "aimed": aimed,
            "cmd": (0.0, 0.0, 0.0) if aimed else (0.08, 0.0, 0.0)}


LOST = {"ok": False, "why": "tag yoxdur"}


class DockFilterTest(unittest.TestCase):
    def obs(self, x):
        y = np.linspace(-0.6, 0.6, 200)
        return nav.Obstacles(None, np.stack([np.full(200, x), y, np.full(200, 0.4)], 1).astype(np.float32))

    def test_wall_behind_the_tag_is_allowed(self):
        for d in (0.36, 0.5, 1.0, 1.5):                             # clear = tag distance - 5 cm, as at the pad
            self.assertEqual(nav.dock_filter((0.25, 0.0, 0.0), self.obs(0.36 + d - 0.05), d)[0][0], 0.25, d)

    def test_something_in_between_stops(self):
        self.assertEqual(nav.dock_filter((0.25, 0.0, 0.0), self.obs(0.36 + 0.5), 1.2)[0], (0.0, 0.0, 0.0))
        self.assertEqual(nav.dock_filter((0.25, 0.0, 0.0), self.obs(0.36 + 0.12), 0.2)[0], (0.0, 0.0, 0.0))

    def test_no_sensors_stops(self):
        self.assertEqual(nav.dock_filter((0.25, 0.0, 0.3), nav.Obstacles(), 1.0)[0], (0.0, 0.0, 0.0))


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
        r.step(0.5, P(e_yaw=9.7), False, False)                      # body sway right after stopping: ignored
        self.assertEqual(r.phase, "settle")
        r.step(5.0, P(e_d=0.2), False, False)                        # still out of place afterwards
        self.assertEqual(r.phase, "approach")

    def drive(self, plan, secs, move=0.0, blocked=False):
        """Steps a run at 20 Hz; e_d shrinks by move m/s while a drive command is out."""
        r, t, out = D.DockRun(0.0, log=lambda m: None), 0.0, []
        while t < secs and r.active():
            cmd = r.step(t, plan, False, False)[0]
            r.blocked = blocked
            out.append(cmd)
            if isinstance(cmd, tuple):
                plan = dict(plan, e_d=plan["e_d"] - move * 0.05)
            t += 0.05
        return r, t, out

    def test_not_moving_stops_soon(self):
        r, t, out = self.drive(P(e_d=0.5), 60)
        self.assertEqual(r.phase, "failed")
        self.assertIn("NOT MOVING", r.result)
        self.assertLess(t, 6.0)

    def test_moving_or_blocked_is_not_a_failure(self):
        self.assertTrue(self.drive(P(e_d=2.0), 8, move=0.2)[0].active())
        self.assertTrue(self.drive(P(e_d=0.5), 8, blocked=True)[0].active())

    def test_pulse_then_wait(self):
        r, t, out = self.drive(dict(P(e_d=0.2), pulse=0.4), 1.5)
        self.assertIn(sum(isinstance(c, tuple) for c in out), (7, 8, 9))    # 0.4 s of motion ...
        self.assertTrue(all(c == "stop" for c in out[9:]))                   # ... then stands and looks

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
