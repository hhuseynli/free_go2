"""Offline: lining up with the pad before stepping on it. Real tag geometry and obstacle filters, simulated robot."""
import math
import unittest
from unittest.mock import Mock

import numpy as np

import dock
import dock_vision
import dock40 as d
import dock_line as dl
import dock_space
import gridnav
import nav

WALL = 2.6          # m, wall with the tag at y = 0, facing the robot (world x = robot forward at yaw 0)
CAM = dock.CAM_X


def see(x, y, yaw, rng=None, px=0.0):
    """Tag as the front camera sees it, None outside the image."""
    h = d.TAG_SIZE_M / 2
    cx, cy = x + CAM * math.cos(yaw), y + CAM * math.sin(yaw)
    c = []
    for wy, wz in ((h, -h), (-h, -h), (-h, h), (h, h)):             # lb rb rt lt
        dx, dy = WALL - cx, wy - cy
        z = dx * math.cos(yaw) + dy * math.sin(yaw)
        if z < 0.15:
            return None
        u, v = dock_vision.to_pixel((dx * math.sin(yaw) - dy * math.cos(yaw)) / z, -wz / z, 1920, 1080)
        c.append([u + (rng.normal(0, px) if px else 0), v + (rng.normal(0, px) if px else 0)])
    if not all(0 <= u < 1920 for u, _ in c):
        return None
    side = float(np.mean([math.dist(c[i], c[(i + 1) % 4]) for i in range(4)])) if hasattr(math, "dist") else \
        float(np.mean([np.hypot(*np.subtract(c[i], c[(i + 1) % 4])) for i in range(4)]))
    return {"corners": c, "img": [1920, 1080], "cx": float(np.mean([q[0] for q in c])), "side": side}


def world(x, y, yaw, extra=()):
    """(obstacles, map) around the robot: flat floor, the wall, optional points."""
    pts = [(WALL, wy, h) for wy in np.arange(-2, 2, .04) for h in (.0, .2)] + list(extra)
    p = np.array(pts, float)
    c, s = math.cos(yaw), math.sin(yaw)
    b = np.c_[c * (p[:, 0] - x) + s * (p[:, 1] - y), -s * (p[:, 0] - x) + c * (p[:, 1] - y), p[:, 2]]
    a, r = np.meshgrid(np.radians(np.arange(-180, 180, 1.)), np.arange(.6, 2.4, .12))
    floor = np.c_[(r * np.cos(a)).ravel(), (r * np.sin(a)).ravel(), np.full(r.size, -.32)]
    n = 120
    occ = np.zeros((n, n), bool)
    ox = oy = -2.0
    for q in pts:
        i, j = int((q[0] - ox) / gridnav.RES), int((q[1] - oy) / gridnav.RES)
        if 0 <= i < n and 0 <= j < n:
            occ[i, j] = True
    return nav.Obstacles(np.vstack((floor, b))), gridnav.LocalView(ox, oy, occ, np.ones_like(occ))


def simulate(x, y, deg, px=0.1, drop=0.1, extra=(), secs=420, rock=0.03, seed=1, no_charge=0):
    """Runs a dock at 10 Hz. Returns the run and what happened.
    px: corner noise; the robot showed 0.1-0.2 deg of angle noise standing 0.9-1.1 m away."""
    rng = np.random.default_rng(seed)
    yaw, tags, run = math.radians(deg), [], d.DockRun(0, log=Mock())
    out = dict(cmds=[], down=None, pad_turn=0.0, downs=0, acts=[])
    was = False
    for i in range(int(secs * 10)):
        t = i * .1
        tag = see(x, y, yaw, rng, px)
        if run.phase == "search" and out["cmds"] and out["cmds"][-1] != "stop":
            tag = None                                  # turning blurs the search pictures, as on the robot
        tags = (tags + [tag])[-3:] if tag and rng.random() > drop else []
        p = d.plan(tags)
        if p["ok"]:
            p["pose"] = (dock.tag_view(tags[-1]) or ())[:3]
        pose = (x, y, yaw, "lidar")
        obs, view = world(x, y, yaw, extra)
        still = not out["cmds"] or out["cmds"][-1] == "stop"
        charge = bool(out["down"]) and t - out["down"][0] > 3 and out["downs"] > no_charge
        cmd, act, _ = run.step(t, p, yaw, charge, still=still,
                               view=view, pose=pose, obs=obs)
        if act:
            out["acts"].append(act)
        if act == "standdown":
            out["down"] = (t, x, y, math.degrees(yaw))
            out["downs"] += 1
        elif act == "standup":
            out["down"] = None
        if isinstance(cmd, tuple) and run.phase != "reposition":
            q = run.filter_p if run.phase == "straight" and run.filter_p else p
            want = cmd
            cmd, _ = nav.dock_filter(cmd, obs, q.get("dist"), side_mapped=True)
            cmd, _ = gridnav.check_cmd(view, pose, cmd, obs.xy)
            if run.phase == "search" and abs(cmd[2]) < .35:
                cmd = "stop"                                 # too weak to turn the robot
            if cmd == "stop" or max(map(abs, cmd)) < 1e-3 or abs(cmd[1]) < .7 * abs(want[1]):
                cmd = "stop"
                out["blocked"] = out.get("blocked", 0) + 1
        out["cmds"].append(cmd)
        if isinstance(cmd, tuple):
            x += (cmd[0] * math.cos(yaw) - cmd[1] * math.sin(yaw)) * .1
            y += (cmd[0] * math.sin(yaw) + cmd[1] * math.cos(yaw)) * .1
            yaw += cmd[2] * .1
            if WALL - x - CAM < .95:
                out["pad_turn"] = max(out["pad_turn"], abs(cmd[2]))
            was = cmd[0] > 0
        elif was:                                       # stopping rocks the body back
            x -= rock * math.cos(yaw)
            y -= rock * math.sin(yaw)
            was = False
        if not run.active():
            break
    out["end"] = (WALL - x - CAM, -y, math.degrees(dl.wrap(yaw)))
    return run, out


class LineTest(unittest.TestCase):
    def test_docks_square_from_many_starts(self):
        for x, y, deg in ((0.3, 0., 0.), (0.2, .6, -15.), (0.2, -.6, 20.), (0.5, .4, -40.), (0.4, -.7, 0.), (0., .2, 30.)):
            run, out = simulate(x, y, deg)
            self.assertEqual(run.phase, "docked", (x, y, deg, run.result, out["end"]))
            dist, l, yaw = out["end"]
            self.assertLess(abs(l - dl.LINE_L), 0.07, (x, y, deg, out["end"]))
            self.assertLess(abs(yaw), 6.0, (x, y, deg, out["end"]))
            self.assertAlmostEqual(dist, d.TARGET_M, delta=0.06)
            self.assertLessEqual(out["pad_turn"], dl.STEER + 1e-6)          # no turning on the pad

    def test_finds_the_tag_when_facing_away(self):
        for deg in (180., 100., -70.):
            run, out = simulate(0.3, .3, deg)
            self.assertEqual(run.phase, "docked", (deg, run.result, out["end"]))

    def test_unconfirmed_glimpse_goes_on_searching(self):
        run = d.DockRun(0, log=Mock())
        one = dict(see(0., 0., 0.))
        run.step(.5, d.plan([one]), 0., False)
        self.assertEqual(run.phase, "lock")
        self.assertEqual(run.step(1., d.plan([]), 0., False)[0], "stop")
        run.step(2.5, d.plan([]), 0., False)
        self.assertEqual(run.phase, "search")
        self.assertEqual(run.step(4., d.plan([]), 0., False)[0], (0., 0., d.TURN))

    def test_old_way_ends_at_an_angle(self):
        with unittest.mock.patch.object(d.DockRun, "SQUARE_UP", False):
            run, out = simulate(0.4, -.7, 0.)
        self.assertGreater(abs(out["end"][2]), 10.0)                         # the reported problem

    def docked(self, out, run):
        self.assertEqual(run.phase, "docked", (run.result, out["end"], [c.args[0] if hasattr(c, "args") else c[0][0] for c in run.log.call_args_list][-12:]))
        self.assertTrue(dl.ok_on_pad(out["end"][1], out["end"][2]), out["end"])

    def test_started_at_the_pad_at_an_angle_backs_up_and_lines_up(self):
        for x, y, deg in ((WALL - CAM - .6, -.25, 20.), (WALL - CAM - .85, .45, -31.), (WALL - CAM - .4, .25, -13.)):
            run, out = simulate(x, y, deg)                                    # 22:12: 51 cm off and 31 deg turned
            self.docked(out, run)
            self.assertLess(min(c[0] for c in out["cmds"] if c != "stop"), -.2)
            self.assertGreater(run.recoveries, 0)

    def test_searches_to_the_right_when_left_is_blocked(self):
        side = [(.10, .33, z) for z in (0., .1)] + [(.05, .34, z) for z in (0., .1)] + [(.15, .34, z) for z in (0., .1)]
        run, out = simulate(0., 0., 75., extra=[(.0, .0, 9.)][:0] + [(-q[1], q[0] + .0, q[2]) for q in side])
        self.docked(out, run)
        self.assertIn((0., 0., -d.TURN), out["cmds"])

    def test_no_charge_stands_up_and_docks_again(self):
        run, out = simulate(0.3, 0., 0., no_charge=1)
        self.docked(out, run)
        self.assertEqual(out["acts"], ["standdown", "standup", "balancestand", "standdown"])

    def test_gives_up_in_the_end(self):
        run, out = simulate(0.3, 0., 0., no_charge=99, secs=600)
        self.assertEqual(run.phase, "failed")
        self.assertLessEqual(run.recoveries, run.RECOVERIES + run.LIE_AGAIN)

    def test_backing_up_stops_for_things_behind(self):
        wall = [(WALL - CAM - 1.25, wy, h) for wy in np.arange(-1., 1., .04) for h in (.0, .2)]
        run, out = simulate(WALL - CAM - .5, -.3, 10., extra=wall, secs=60)
        x = [c for c in out["cmds"] if c != "stop"]
        self.assertGreater(WALL - out["end"][0] - CAM - .39, WALL - CAM - 1.25)      # never into it

    def test_no_room_to_sidestep(self):
        box = [(x, y, 0.) for x in np.arange(.6, 1.6, .04) for y in (-.2, -.16)]
        run, out = simulate(0.4, -.8, 25., extra=box, secs=60)
        self.assertIsNone(out["down"])
        side = [c for c in out["cmds"] if isinstance(c, tuple) and c[1]]
        self.assertLess(len(side) * .1 * dl.SIDE_V, .45)                     # stopped before the box

    def test_sidestep_uses_the_map_when_the_scan_is_thin(self):
        floor = [[1.2, 0., -.32]] * 400                                       # nothing seen to the side
        cmd = (0., -dl.SIDE_V, 0.)
        obs = nav.Obstacles(np.array(floor))
        self.assertEqual(nav.dock_filter(cmd, obs)[0][1], 0.)                 # 21:28 run: blocked
        self.assertEqual(nav.dock_filter(cmd, obs, side_mapped=True)[0], cmd)
        view = gridnav.LocalView(-2., -2., np.zeros((80, 80), bool), np.zeros((80, 80), bool))
        self.assertEqual(gridnav.check_cmd(view, (0., 0., 0.), cmd, obs.xy)[0][1], 0.)   # unknown floor still blocks
        near = nav.Obstacles(np.array(floor + [[.1, -.40, 0.]] * 3))
        self.assertEqual(nav.dock_filter(cmd, near, side_mapped=True)[0], (0., 0., 0.))

    def test_flipping_angle_is_not_trusted(self):
        s = dl.Samples()
        for i in range(30):
            s.add(i * .1, (1.5, .1 + i * 1e-4 + (.3 if i % 2 else 0), 10. if i % 2 else -5.))
        self.assertIsNone(s.result())

    def test_pad_limits_match_what_charged(self):
        for l, yaw, ok in ((.006, 3.7, True), (.055, -1.9, True), (.099, -4.4, True), (.114, -4.7, True), (.16, -7., False), (.04, 12., False)):
            self.assertEqual(dl.ok_on_pad(l, yaw), ok, (l, yaw))

    def test_line_signs(self):
        line = dl.Line((0., 0., 0.), dl.LINE_L + .2, 10.)
        side, turn = line.errors((0., 0., 0.))
        self.assertAlmostEqual(side, .2)
        self.assertAlmostEqual(math.degrees(turn), 10.)
        h = math.radians(10)
        side, turn = line.errors((-.2 * math.sin(h), .2 * math.cos(h), h))   # moved left, turned left
        self.assertAlmostEqual(side, 0.)
        self.assertAlmostEqual(turn, 0.)

    def test_lost_pose_stops(self):
        run = d.DockRun(0, log=Mock())
        run.phase = "sidestep"
        run.line = dl.Line((0., 0., 0.), .5, 0.)
        self.assertEqual(run.step(1., d.plan([]), 0., False)[0], "stop")
        self.assertEqual(run.step(8., d.plan([]), 0., False)[0], "stop")
        run.step(14., d.plan([]), 0., False)
        self.assertEqual(run.phase, "failed")


if __name__ == "__main__":
    unittest.main()
