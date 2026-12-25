"""The real Controller in a simulated office: wander + map -> low battery -> back to the charger -> dock -> charge.

Truth and belief are kept apart, as on the robot: the LiDAR odometry drifts, the camera has the real lens (barrel
distortion), commands below the Go2's dead band do nothing, sidesteps come out at half speed, the pad is slippery and
its edge kicks the robot sideways, charging needs good contact. Numbers come from the recordings of 2026-12-22.

  python3 sim_office.py run  --n 200 --jobs 18 [--seed 0] [--out results.jsonl] [--kind mission|dock]
  python3 sim_office.py one  --seed 17 --kind mission      (prints the log)
  python3 sim_office.py plan maps/some_map.npz x y yaw     (make the floor plan from a map and the charger's place on it)
"""
import argparse
import copy
import json
import math
import os
import random
import shutil
import sys
import tempfile
import threading
import time
from collections import Counter
from types import SimpleNamespace

os.environ.setdefault("OMP_NUM_THREADS", "1")
import cv2

cv2.setNumThreads(1)
import numpy as np

import dock_vision
import gridnav
import sim_robot

HERE = os.path.dirname(os.path.abspath(__file__))
PLAN = os.path.join(HERE, "maps", "office_plan.npz")
READ = 0.37                     # m, what the program reads as distance to the tag where it charges (0.33-0.41 all did)
CAM = 0.30
LENS_F, LENS_K1 = 1178.7, -0.281

EXTRAS = os.environ.get("EXTRAS") == "1"        # dog life, moods, greeting, idle habits switched on


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


# ------------------------------------------------------------------------------------------------ floor plan
def make_plan(src, pad):
    """Walls and furniture from a map the robot made. Where it has walked there is no obstacle."""
    m = gridnav.GridMap()
    m.load(src)
    occ = m.occupied()
    ii, jj = np.nonzero(m.known)
    s = (slice(ii.min() - 2, ii.max() + 3), slice(jj.min() - 2, jj.max() + 3))
    occ, known = occ[s].copy(), m.known[s]
    ox, oy = m.ox + s[0].start * gridnav.RES, m.oy + s[1].start * gridnav.RES
    k, lab, st, _ = cv2.connectedComponentsWithStats(cv2.dilate(occ.astype(np.uint8), np.ones((3, 3), np.uint8)), connectivity=8)
    n = np.bincount(lab[occ], minlength=k)
    occ &= n[lab] >= 3                                                       # single specks are noise
    gx, gy = np.meshgrid(ox + (np.arange(occ.shape[0]) + .5) * gridnav.RES, oy + (np.arange(occ.shape[1]) + .5) * gridnav.RES, indexing="ij")
    tr = np.array(m.trail)
    for x, y in np.vstack((tr, [[pad[0] - d * math.cos(pad[2]), pad[1] - d * math.sin(pad[2])] for d in np.arange(-.3, 1.6, .1)])):
        occ &= np.hypot(gx - x, gy - y) > 0.27
    np.savez_compressed(PLAN, occ=occ, known=known, ox=ox, oy=oy, pad=np.array(pad), trail=tr)


class Plan:
    def __init__(self, path=PLAN):
        d = np.load(path)
        self.occ, self.known, self.ox, self.oy = d["occ"], d["known"], float(d["ox"]), float(d["oy"])
        self.pad, self.trail = tuple(float(v) for v in d["pad"]), d["trail"]
        solid = self.occ | ~self.known
        edge = solid & (cv2.dilate((~solid).astype(np.uint8), np.ones((3, 3), np.uint8)) > 0)
        i, j = np.nonzero(edge)
        q = gridnav.RES / 4
        c = np.stack([self.ox + (i + .5) * gridnav.RES, self.oy + (j + .5) * gridnav.RES], 1)
        self.surface = np.concatenate([c + (a, b) for a in (-q, q) for b in (-q, q)]).astype(np.float32)
        self.dist = cv2.distanceTransform((~solid).astype(np.uint8), cv2.DIST_L2, 5) * gridnav.RES
        # floor the robot can reach from the pad with its body
        ok = (self.dist > 0.30).astype(np.uint8)
        _, lab = cv2.connectedComponents(ok, connectivity=4)
        x, y, a = self.pad
        self.reach = lab == lab[self.cell(x - 1.0 * math.cos(a), y - 1.0 * math.sin(a))]

    def cell(self, x, y):
        return int((x - self.ox) / gridnav.RES), int((y - self.oy) / gridnav.RES)

    def free_spots(self, room):
        i, j = np.nonzero(self.reach & (self.dist > room))
        return np.stack([self.ox + (i + .5) * gridnav.RES, self.oy + (j + .5) * gridnav.RES], 1)


def mirrored(plan):
    """Another office that looks a lot like this one: its mirror image."""
    m = copy.copy(plan)
    m.surface = plan.surface * np.array([1, -1], np.float32)
    m.occ, m.known, m.dist, m.reach = (a[:, ::-1] for a in (plan.occ, plan.known, plan.dist, plan.reach))
    m.oy = -(plan.oy + plan.occ.shape[1] * gridnav.RES)
    x, y, a = plan.pad
    m.pad = (x, -y, wrap(-a))
    return m


# ------------------------------------------------------------------------------------------------ one world
def world_params(seed, kind):
    """What is different this time. Ranges: seen on the robot, plus some margin."""
    g = np.random.default_rng(seed)
    u, one = g.uniform, lambda p: bool(g.random() < p)
    p = dict(
        seed=seed, kind=kind,
        gain_v=u(.70, 1.02), gain_side=u(.5, .68), gain_w=u(.5, 1.05), dead_v=u(.14, .178), dead_w=u(.30, .45),
        tau=u(.2, .4), delay=int(g.integers(1, 4)), veer=math.radians(g.normal(.7, 1.0)), crab=g.normal(-.05, .04),
        gait=u(.01, .04), rock=u(.0, .04),
        drift_w=math.radians(g.normal(0, 1.8)), drift_v=u(0, .06),                      # per minute of moving
        pad_slip=u(.6, 1.0), pad_turn=u(.2, .8), pad_kick=math.radians(u(0, 5)), pad_side=u(0, .06), lie_slide=u(0, .025),
        chg_c=u(.02, .06), chg_side=u(.07, .12), chg_yaw=u(7., 10.), chg_depth=u(.06, .08), chg_delay=u(2, 27),
        lens_f=u(1140, 1300), lens_k=LENS_K1 * u(.9, 1.1), px=u(.05, .24), miss=u(.02, .15), blur=u(.35, .7), cam_yaw=math.radians(g.normal(0, .7)),
        cam_gap=u(3, 9) if one(.12) else 0., lidar_gap=u(1, 3) if one(.10) else 0.,
        ghosts=int(g.integers(0, 40)), people=int(g.choice([0, 0, 1, 2])), chairs=int(g.choice([0, 0, 1, 2, 3])),
        near_pad=one(.25),                                                                # something 45-70 cm beside the way in
        wander=u(60, 200), start_yaw=u(-math.pi, math.pi),
        # measured with sim_replay.py on six real sidesteps: they start late and twist the body away from where it goes
        side_lag=u(.4, .9), side_turn=math.radians(g.normal(3., 2.)))
    # the odometry also turns with the robot standing still: 1.2 deg a minute on 2026-12-22, 7 the day after
    p["drift_b"] = math.radians(g.normal(0, 5.))
    return p


class Office(sim_robot.SimRobot):
    """RobotIO interface over the simulated office."""
    DT = 0.1

    def __init__(self, plan, p):
        self.plan, self.p = plan, p
        self.lock = threading.Lock()
        self.rng = np.random.default_rng(p["seed"] + 1)
        self.scene, self.room, self.legs, self.boxes = "office", None, [], []
        self.pad = plan.pad
        self.tag = CAM + READ * p["lens_f"] / dock_vision.FOCAL_PX      # body centre on the pad -> tag
        self.x, self.y, self.yaw_ = self.pad
        self.cmd, self.cmd_t, self.vel, self.t = (0., 0., 0.), 0., (0., 0., 0.), time.monotonic()
        self.queue, self.side_s = [], 0.
        self.collisions, self._in_contact, self.odo, self.remote, self.actions, self.hits = 0, False, 0., False, [], []
        self.O = (0., 0., 0.)                    # odometry frame against the truth: x_odo = R(O) x + t
        self.pos = "down"                        # down | rising | up
        self.rise_t = 0.
        self.battery, self.lidar_on, self.lidar_t, self.gap_at = 100., True, -99., None
        self.contact_t = None
        self.on_pad = False
        self.walked = 0.
        self.lie_at = None
        x, y, a = self.pad
        c, s = math.cos(a), math.sin(a)
        stand = [(self.tag + .01, l) for l in np.arange(-.09, .091, .02)]              # the stand with the tag
        extra = [(x + u * c - v * s, y + u * s + v * c) for u, v in stand]
        spots = plan.free_spots(.45)
        far = np.hypot(spots[:, 0] - x, spots[:, 1] - y) > 1.9
        self.chairs = []
        for _ in range(p["chairs"]):                                              # not on the map: moved furniture
            q = spots[far][self.rng.integers(far.sum())]
            if plan.dist[plan.cell(*q)] > .75:                                    # leaves a way round it
                self.chairs.append(q)
                extra += [(q[0] + dx, q[1] + dy) for dx in (-.2, .2) for dy in (-.2, .2)]
        if p["near_pad"]:
            side, back = self.rng.choice([-1, 1]) * self.rng.uniform(.47, .7), self.rng.uniform(-.2, 1.4)
            extra += [(x - back * c - (side + e) * s, y - back * s + (side + e) * c) for e in (0., .03 * np.sign(side))]
        ex = np.array(extra, np.float32)
        ex = np.concatenate([ex + (dx, dy) for dx in (-.015, .015) for dy in (-.015, .015)]).astype(np.float32)
        self.fixed_surface = np.concatenate([plan.surface, ex])
        self.people = []
        for _ in range(p["people"]):
            q = spots[self.rng.integers(len(spots))]
            self.people.append(dict(x=q[0], y=q[1], goal=q, wait=self.rng.uniform(0, 5), v=self.rng.uniform(.4, 1.)))
        self.spots = spots
        self.ring = np.stack([.18 * np.cos(np.arange(0, 6.28, .2)), .18 * np.sin(np.arange(0, 6.28, .2))], 1)
        self._add_people()
        self.state = SimpleNamespace(body_height=.08, mode=0, error_code=100, velocity=(0., 0., 0.), yaw_speed=0.,
                                     imu_state=SimpleNamespace(rpy=(0., 0., 0.)))
        self.state_t = self.lidar_pose_t = self._cloud_t = time.monotonic()
        self._scan()

    # --------------------------------------------------------------------- moving things
    def _add_people(self):
        if self.people:
            pp = np.concatenate([self.ring + (q["x"], q["y"]) for q in self.people]).astype(np.float32)
            self.surface = np.concatenate([self.fixed_surface, pp])
        else:
            self.surface = self.fixed_surface

    def _walk_people(self, dt):
        for q in self.people:
            if q.get("until", 0.) > self.t:                                          # stands at the pad and stays
                continue
            d = math.hypot(q["x"] - self.x, q["y"] - self.y)
            if d < .75 and math.hypot(*self.vel[:2]) > .05:                          # the robot comes close: step aside
                nx, ny = q["x"] + (q["x"] - self.x) / d * .5 * dt, q["y"] + (q["y"] - self.y) / d * .5 * dt
                if self.plan.dist[self.plan.cell(nx, ny)] > .2:
                    q["x"], q["y"] = nx, ny
                continue
            if q["wait"] > 0:
                q["wait"] -= dt
                continue
            dx, dy = q["goal"][0] - q["x"], q["goal"][1] - q["y"]
            d = math.hypot(dx, dy)
            if d < .1:
                q["goal"], q["wait"] = self.spots[self.rng.integers(len(self.spots))], self.rng.uniform(1, 25)
                continue
            nx, ny = q["x"] + dx / d * q["v"] * dt, q["y"] + dy / d * q["v"] * dt
            i, j = self.plan.cell(nx, ny)
            away = math.hypot(nx - self.x, ny - self.y)
            if away < .75 and away < math.hypot(q["x"] - self.x, q["y"] - self.y):   # people do not walk into the robot
                q["wait"] = self.rng.uniform(1, 6)
                q["goal"] = self.spots[self.rng.integers(len(self.spots))]
            elif not (0 <= i < self.plan.occ.shape[0] and 0 <= j < self.plan.occ.shape[1]) or self.plan.dist[i, j] < .2:
                q["goal"] = self.spots[self.rng.integers(len(self.spots))]
            else:
                q["x"], q["y"] = nx, ny
        self._add_people()

    def pad_frame(self):
        """(ahead of the docked spot, to its left, turned left) of the body, truth."""
        dx, dy = self.x - self.pad[0], self.y - self.pad[1]
        c, s = math.cos(self.pad[2]), math.sin(self.pad[2])
        return c * dx + s * dy, -s * dx + c * dy, wrap(self.yaw_ - self.pad[2])

    def _update(self):
        now = time.monotonic()
        dt = min(now - self.t, .2)
        if dt <= 0:
            return
        self.t = now
        p, g = self.p, self.rng
        self._walk_people(dt)
        self.queue.append(self.cmd if now - self.cmd_t < 1.0 else (0., 0., 0.))
        cmd = self.queue.pop(0) if len(self.queue) > p["delay"] else (0., 0., 0.)
        if self.pos == "rising" and now > self.rise_t:
            self.pos = "up"
        self.state.body_height = .08 if self.pos == "down" else .1 if self.pos == "sit" else .31 if self.pos == "up" else .2
        if self.pos != "up" or max(abs(cmd[0]), abs(cmd[1])) < p["dead_v"] and abs(cmd[2]) < p["dead_w"]:
            cmd = (0., 0., 0.)
        ahead, left, turn = self.pad_frame()
        on = -.75 < ahead < .4 and abs(left) < .35                               # front feet on the pad
        if on and not self.on_pad and self.pos == "up":                            # stepping over the edge
            self.yaw_ = wrap(self.yaw_ + g.normal(0, p["pad_kick"]))
            self._shift(0., g.normal(0, p["pad_side"] * .5))
        self.on_pad = on
        walking = max(abs(cmd[0]), abs(cmd[1])) > 0 or cmd[2] != 0
        vx, vy, wz = cmd[0] * p["gain_v"], cmd[1] * p["gain_side"], cmd[2] * p["gain_w"]
        self.side_s = self.side_s + dt if abs(cmd[1]) > .05 else 0.
        if self.side_s < p["side_lag"]:
            vy = 0.
        elif abs(cmd[1]) > .05:
            wz -= math.copysign(p["side_turn"], cmd[1]) * abs(cmd[1]) / .25
        if walking:
            f = abs(cmd[0]) / .25
            wz += p["veer"] * f + g.normal(0, .06)
            vy += p["crab"] * cmd[0] + g.normal(0, p["gait"])
            if on:
                vx *= p["pad_slip"] * g.uniform(.7, 1.2)
                vy = vy * p["pad_slip"] + g.normal(0, p["pad_side"])
                wz *= p["pad_turn"]
        a = min(1., dt / p["tau"])
        old = self.vel
        vx, vy, wz = (v + (q - v) * a for v, q in zip(self.vel, (vx, vy, wz)))
        if max(abs(vx), abs(vy)) < .012 and not walking:
            if abs(old[0]) > .012:
                self._shift(-math.copysign(p["rock"], old[0]), 0.)                 # stopping rocks the body back
            vx = vy = 0.
        c, s = math.cos(self.yaw_), math.sin(self.yaw_)
        nx, ny, na = self.x + (vx * c - vy * s) * dt, self.y + (vx * s + vy * c) * dt, wrap(self.yaw_ + wz * dt)
        if self._free(nx, ny, na):
            step = math.hypot(nx - self.x, ny - self.y)
            self.odo += step
            self._drift(step, abs(wrap(na - self.yaw_)), dt)
            self.x, self.y, self.yaw_, self.vel, self._in_contact = nx, ny, na, (vx, vy, wz), False
        else:
            if not self._in_contact:
                person = any(math.hypot(q["x"] - nx, q["y"] - ny) < .65 for q in self.people)
                self.collisions += 1
                self.hits.append(("person" if person else "thing", round(ahead, 2), round(left, 2), round(math.degrees(turn)), tuple(round(v, 2) for v in cmd)))
                self._in_contact = True
            self.vel = (0., 0., 0.)
        self.state.velocity, self.state.yaw_speed = self.vel, self.vel[2] + g.normal(0, .01)
        self.state.imu_state.rpy = (0., 0., self.odom()[2])
        self.state_t = now
        # charging
        if self.pos == "down" and self._contact():
            self.contact_t = self.contact_t if self.contact_t is not None else now
        else:
            self.contact_t = None

    def _shift(self, fwd, left):
        c, s = math.cos(self.yaw_), math.sin(self.yaw_)
        nx, ny = self.x + fwd * c - left * s, self.y + fwd * s + left * c
        if self._free(nx, ny, self.yaw_):
            self.x, self.y = nx, ny

    def _contact(self):
        ahead, left, turn = self.pad_frame()
        p = self.p
        return abs(left + p["chg_c"]) <= p["chg_side"] and abs(math.degrees(turn)) <= p["chg_yaw"] and abs(ahead) <= p["chg_depth"]

    # --------------------------------------------------------------------- what the robot believes
    def _drift(self, step, turned, dt):
        """The odometry frame turns all the time, and slides while the robot moves."""
        a = self.p["drift_b"] * dt / 60.
        c, s, o = math.cos(self.O[2] + a), math.sin(self.O[2] + a), self.odom()
        self.O = (o[0] - (c * self.x - s * self.y), o[1] - (s * self.x + c * self.y), self.O[2] + a)
        if step < 1e-4 and turned < 1e-4:
            return
        o = self.odom()
        w = self.p["drift_w"] * dt / 60. + self.rng.normal(0, 1.) * 2e-5
        d, h = self.p["drift_v"] * dt / 60., self.p["seed"] % 7
        a = self.O[2] + w
        c, s = math.cos(a), math.sin(a)                                   # turn about the robot, not the origin
        self.O = (o[0] - (c * self.x - s * self.y) + d * math.cos(h), o[1] - (s * self.x + c * self.y) + d * math.sin(h), a)

    def odom(self):
        c, s = math.cos(self.O[2]), math.sin(self.O[2])
        return c * self.x - s * self.y + self.O[0], s * self.x + c * self.y + self.O[1], wrap(self.yaw_ + self.O[2])

    def _scan(self):
        now = time.monotonic()
        self._update()
        gap = self.gap_at is not None and self.gap_at <= now < self.gap_at + self.p["lidar_gap"]
        if not self.lidar_on or now < self.lidar_t or gap:
            return None
        pts = self._rays()
        n = self.p["ghosts"]
        if n:                                                               # reflections: short-lived points in the air
            a, r = self.rng.uniform(-2.6, 2.6, n) + self.yaw_, self.rng.uniform(.5, 4., n)
            k = self.rng.random(n) < .1
            pts = np.concatenate([pts, np.column_stack([self.x + r * np.cos(a), self.y + r * np.sin(a), self.rng.uniform(-.2, .3, n)])[k].astype(np.float32)])
        c, s = math.cos(self.O[2]), math.sin(self.O[2])
        w = np.column_stack([c * pts[:, 0] - s * pts[:, 1] + self.O[0], s * pts[:, 0] + c * pts[:, 1] + self.O[1], pts[:, 2]]).astype(np.float32)
        self._last_scan = (w, self.odom() + ("lidar",))
        self._cloud_t = self.lidar_pose_t = now
        return self._last_scan

    def _rays(self):
        """One LiDAR frame in true coordinates: nearer things hide what is behind, blind 30 deg either side of the back."""
        g, nb = self.rng, 720
        c, s = math.cos(self.yaw_), math.sin(self.yaw_)
        lx, ly = self.x + gridnav.LIDAR_X * c, self.y + gridnav.LIDAR_X * s
        d = self.surface - np.array([lx, ly], np.float32)
        r2 = d[:, 0] ** 2 + d[:, 1] ** 2
        k = np.nonzero(r2 < 25.)[0]
        d, r = d[k], np.sqrt(r2[k])
        ang = np.arctan2(d[:, 1], d[:, 0])
        b = ((ang + math.pi) * (nb / (2 * math.pi))).astype(int) % nb
        o = np.argsort(-r)
        rmin = np.full(nb, 99., np.float32)
        rmin[b[o]] = r[o]                                                   # the nearest is written last
        k = np.nonzero((r <= rmin[b] + .05) & (np.abs((ang - self.yaw_ + math.pi) % (2 * math.pi) - math.pi) < math.radians(150)))[0]
        k = np.concatenate([k[g.random(len(k)) < sim_robot.LIDAR_KEEP] for _ in range(3)])
        w = np.column_stack([d[k, 0] + lx, d[k, 1] + ly, g.choice(np.array([-.2, 0., .2]), len(k))]) + g.normal(0, sim_robot.LIDAR_NOISE, (len(k), 3))
        nf = 1000
        fa, fr = self.yaw_ + g.uniform(-math.radians(150), math.radians(150), nf), g.uniform(.35, 4.5, nf)
        q = fr < rmin[((fa + math.pi) % (2 * math.pi) * (nb / (2 * math.pi))).astype(int) % nb]
        fl = np.column_stack([lx + fr * np.cos(fa), ly + fr * np.sin(fa), sim_robot.GROUND_Z + g.normal(0, .01, nf)])[q]
        no = 1 + int(len(w) * sim_robot.LIDAR_OUTLIERS)
        oa, orr = self.yaw_ + g.uniform(-2.5, 2.5, no), g.uniform(.4, 4., no)
        return np.concatenate([w, fl, np.column_stack([lx + orr * np.cos(oa), ly + orr * np.sin(oa), g.uniform(-.2, .3, no)])]).astype(np.float32)

    def take_clouds(self):
        s = self._scan()
        return [s] if s is not None else []

    def lidar_points_base(self, max_age=.6, latest_only=False):
        if time.monotonic() - self._cloud_t > max_age:
            return None
        return super().lidar_points_base()

    def depth_points(self):
        """RealSense: only the panels beside the tag, which the LiDAR does not show (body x, y, height over the floor)."""
        x, y, a = self.pad
        q = np.array([(self.tag - .04, s * (.235 + .01 * k)) for s in (-1, 1) for k in (0, 0, 1, 1)])
        q = q + self.rng.normal(0, .006, q.shape)
        wx, wy = x + q[:, 0] * math.cos(a) - q[:, 1] * math.sin(a) - self.x, y + q[:, 0] * math.sin(a) + q[:, 1] * math.cos(a) - self.y
        c, s = math.cos(self.yaw_), math.sin(self.yaw_)
        bx, by = c * wx + s * wy, -s * wx + c * wy
        k = (bx > .5) & (bx < 2.5) & (np.abs(by) < .7 * bx)
        return np.column_stack([bx, by, np.full(len(bx), .3)])[k].astype(np.float32)

    def pose(self):
        return self.odom() + ("lidar",) if time.monotonic() - self.lidar_pose_t < 1. else None

    def yaw(self):
        self._update()
        return self.odom()[2]

    def velocity(self):
        return tuple(v + self.rng.normal(0, .01) for v in self.vel)

    def age(self, t):
        return time.monotonic() - t if t else 1e9

    def charging(self):
        return self.contact_t is not None and time.monotonic() - self.contact_t >= self.p["chg_delay"]

    def action(self, name):
        self.actions.append(name)
        now = time.monotonic()
        self.state.error_code = 1013 if name in ("hello", "stretch") or name == "balancestand" and now - getattr(self, "halt_t", 0.) > .3 else 100      # right after a stop he does not take it
        if name == "standdown":
            self.pos = "down"
            self._shift(self.rng.normal(0, self.p["lie_slide"]), self.rng.normal(0, self.p["lie_slide"]))
            self.lie_at = self.pad_frame()
        elif name == "sitdown":
            self.pos = "sit"
        elif name in ("recovery", "situp"):
            self.pos, self.rise_t = "rising", now + 2.
        return 0

    def body(self, roll, pitch, yaw):
        """The real one says yes as well, but leans only in the balancing stand (1013)."""
        self.poses_lost = getattr(self, "poses_lost", 0) + (self.state.error_code != 1013 and any((roll, pitch, yaw)))
        return 0

    def move(self, *a):
        self.state.error_code = 100
        return super().move(*a)

    def stop(self):
        self.state.error_code, self.halt_t = 100, time.monotonic()
        return super().stop()

    def lidar(self, on):
        self.lidar_on = on
        self.lidar_t = time.monotonic() + (3. if on else 0.)


class Eyes:
    """The depth camera with its person detector: who is in view and not behind a wall; now and then somebody raises a hand."""

    def __init__(self, r):
        self.r, self.seek = r, False

    def set_seek(self, on):
        self.seek = on

    def watch(self, seconds=3.):
        pass

    def _sees(self, x, y):
        r, n = self.r, 25
        for k in range(1, n):
            i, j = r.plan.cell(r.x + (x - r.x) * k / n, r.y + (y - r.y) * k / n)
            if not (0 <= i < r.plan.occ.shape[0] and 0 <= j < r.plan.occ.shape[1]) or r.plan.occ[i, j]:
                return False
        return True

    def latest(self):
        r, seen = self.r, []
        for k, q in enumerate(r.people if self.seek and EXTRAS else []):
            d, a = math.hypot(q["x"] - r.x, q["y"] - r.y), wrap(math.atan2(q["y"] - r.y, q["x"] - r.x) - r.yaw_)
            if .4 < d < 5. and abs(a) < math.radians(33) and self._sees(q["x"], q["y"]):
                seen.append((a, d - .3, int((time.monotonic() // 8 + 3 * k) % 5 == 0)))
        return {"pts": r.depth_points(), "people": 0, "persons": seen, "near": min(seen, key=lambda q: q[1])[:2] if seen else None, "colours": None}, .05


class Front:
    """dock.DockSensors: the tag through the real lens, ~8 pictures/s."""

    def __init__(self, r):
        self.r, self.on, self.recent, self.t, self.misses = r, False, [], 0., 0
        p = r.p
        self.K = np.array([[p["lens_f"], 0, 960.], [0, p["lens_f"], 540.], [0, 0, 1]])
        self.D = np.array([p["lens_k"], 0, 0, 0, 0.])
        self.gap_at, self.bad = None, (0., 0.)
        self.e = np.zeros((4, 2))

    def set_enabled(self, on):
        self.on = on

    def tag(self):
        r, p, g = self.r, self.r.p, self.r.rng
        a = r.yaw_ + p["cam_yaw"]
        cx, cy = r.x + CAM * math.cos(r.yaw_), r.y + CAM * math.sin(r.yaw_)
        px, py, pa = r.pad
        ts, tc = math.sin(pa), math.cos(pa)
        tx, ty = px + r.tag * tc, py + r.tag * ts
        d = math.hypot(tx - cx, ty - cy)
        view = wrap(math.atan2(ty - cy, tx - cx) - pa)
        if d > 3.2 or abs(view) > math.radians(65):
            return None
        if r.t < self.bad[0] and g.random() < self.bad[1]:                  # something stands before it, or glare
            return None
        q = r.surface - np.array([cx, cy], np.float32)                      # something between the camera and the tag?
        ux, uy = (tx - cx) / d, (ty - cy) / d
        f, l = q[:, 0] * ux + q[:, 1] * uy, -q[:, 0] * uy + q[:, 1] * ux
        if ((f > .1) & (f < d - .15) & (np.abs(l) < .03)).any():
            return None
        v = math.hypot(*r.vel[:2])
        if g.random() < p["miss"] + (p["blur"] if abs(r.vel[2]) > .22 else 0.) + max(0., d - 2.2) * .5:
            return None
        h, w, pts = dock_vision.TAG_SIZE_M / 2, math.sin(6 * r.t) * .02 * min(1., v / .15), []
        for o, z in ((h, -h), (-h, -h), (-h, h), (h, h)):                   # lb rb rt lt
            dx, dy, dz = tx - o * ts - cx, ty + o * tc - cy, z - .024
            zc = dx * math.cos(a) + dy * math.sin(a)
            if zc < .12:
                return None
            xc = dx * math.sin(a) - dy * math.cos(a)
            pts.append([xc + w * -dz, -dz + w * xc, zc])                    # body roll while walking
        c = cv2.projectPoints(np.array(pts), np.zeros(3), np.zeros(3), self.K, self.D)[0].reshape(4, 2)
        self.e = .8 * self.e + .6 * g.normal(0, p["px"], (4, 2))            # errors that last over a few pictures
        c = c + self.e + g.normal(0, .1 + 1.2 * min(1., v / .15), (4, 2)) * (1. if v > .03 else .3)
        if not ((c[:, 0] > 4) & (c[:, 0] < 1915) & (c[:, 1] > 4) & (c[:, 1] < 1075)).all():
            return None
        side = float(np.mean([np.hypot(*(c[i] - c[(i + 1) % 4])) for i in range(4)]))
        if side < 22:
            return None
        return {"corners": c.tolist(), "img": [1920, 1080], "cx": float(c[:, 0].mean()), "side": side}

    def latest(self, now=None, after=0.):
        now = time.monotonic()
        if not self.on:
            return [], "No fresh front frame"
        if self.gap_at is not None and self.gap_at <= now < self.gap_at + self.r.p["cam_gap"]:
            return [], "Front camera error"
        if now - self.t > .11:
            self.t, t = now, self.tag()
            self.misses = 0 if t else self.misses + 1
            self.recent = [] if self.misses > 1 else [(ts, q) for ts, q in self.recent if now - ts < .31]
            if t:
                self.recent.append((now, t))
        return [t for ts, t in self.recent if ts > after], ""


# ------------------------------------------------------------------------------------------------ one run
class Clock:
    t = 1000.

    def __call__(self):
        return self.t


def again(r, ctl, say):
    """The program starts once more on robot r, with the files on disk."""
    import wander
    new = wander.Controller(SimpleNamespace(**dict(vars(ctl.args), sim=False, fresh_map=False)), r)
    new.map_saved_t = 1e18
    front = new.dock_sens = Front(r)
    new.cam = Eyes(r)
    new.lidar_sw = SimpleNamespace(set=r.lidar)
    new._update_status = lambda *a, **k: None
    new._in_background = lambda job: job()
    new.log = new.pad.log = say
    return new, front


def restart(plan, p, r, ctl, clock, say, kind):
    """The robot is switched off somewhere and wakes up with odometry that starts from another point."""
    import wander
    keep = tempfile.mkdtemp()
    try:
        wander.MAP_DIR, wander.MAP_FILE = keep, os.path.join(keep, "last.npz")
        ctl.pad.path = os.path.join(keep, "dock.json")
        ctl._save_map()
        ctl.pad._save()
        g = np.random.default_rng(p["seed"] + 11)
        plan2 = mirrored(plan) if kind == "restart_other" else plan
        r2 = Office(plan2, dict(p, seed=p["seed"] + 500000))                # people and moved chairs are elsewhere now
        how = "charger" if g.random() < .4 and kind != "restart_wrong" else "somewhere"
        if how == "somewhere":
            s = plan2.free_spots(.47)
            for _ in range(200):
                q, a = s[g.integers(len(s))], g.uniform(-math.pi, math.pi)
                if r2._free(q[0], q[1], a):
                    r2.x, r2.y, r2.yaw_ = float(q[0]), float(q[1]), a
                    break
            r2.pos = "up"
        a = -r2.yaw_ + g.normal(0, .02)                                    # odometry: 0, 0, 0 where it woke up
        c, s_ = math.cos(a), math.sin(a)
        r2.O = (-(c * r2.x - s_ * r2.y), -(s_ * r2.x + c * r2.y), a)
        r2.battery = 60
        new, front = again(r2, ctl, say)
        watch_joins(new)
        old_pad = ctl.pad.pose
        say("RESTART (%s), %.0f m2 on the old map" % (how, ctl.grid.known.sum() * gridnav.RES ** 2))
        if how == "charger":                                               # charging for a moment, then off the pad by remote
            r2.p = dict(r2.p, chg_delay=0.)
            for k in range(420):
                clock.t += .1
                if k == 150:
                    r2.action("recovery")
                if 180 <= k < 400:
                    r2.remote = r2.pad_frame()[0] > -1.2
                    if r2.remote:
                        sim_robot.SimRobot.move(r2, -.3, 0., 0.)
                    else:
                        r2.stop()
                new.step(clock.t)
            r2.remote, r2.p = False, dict(r2.p, chg_delay=p["chg_delay"])
        for _ in range(10):
            clock.t += .1
            new.step(clock.t)
        if kind == "restart_wrong" and new.finder is not None:            # as if two rooms looked alike: a wrong place is taken
            import mapfind
            s = ctl.grid.trail[int(g.integers(len(ctl.grid.trail)))]
            new.finder.result = mapfind.between(new.pose[:3], (s[0], s[1], g.uniform(-math.pi, math.pi)))
        new.before = new.finder.grid if new.finder is not None else None         # the map from before the restart
        return r2, new, front, dict(how=how, t=clock.t, old_m2=round(float(ctl.grid.known.sum() * gridnav.RES ** 2), 1), old_pad=old_pad, files=sorted(os.listdir(keep)))
    finally:
        shutil.rmtree(keep, ignore_errors=True)


TROUBLE = ("tag blocked", "glare", "person", "door", "moved", "moved, lost", "restart")


def trouble(p, plan):
    """What goes wrong on the way home: one to three things, [(name, seconds after the start, how long)]."""
    g = np.random.default_rng(p["seed"] + 21)
    names = g.choice(len(TROUBLE), int(g.choice([1, 2, 3], p=[.5, .3, .2])), replace=False)
    long = {"tag blocked": (30, 600), "glare": (60, 900), "person": (60, 900), "door": (60, 900)}
    return [(TROUBLE[k], float(g.uniform(0, 70)), float(g.uniform(*long.get(TROUBLE[k], (0, 1))))) for k in names]


def upset(name, secs, plan, p, r, ctl, clock, say):
    """Does it. -> what undoes it, or None."""
    g = np.random.default_rng(p["seed"] + TROUBLE.index(name) + 31)
    f, now = ctl.dock_sens, clock.t
    say("TROUBLE: %s%s" % (name, " for %.0f s" % secs if secs > 1 else ""))
    if name == "tag blocked":
        f.bad = (now + secs, 1.)
    elif name == "glare":
        f.bad = (now + secs, .85)
    elif name == "person":
        x, y, a = plan.pad
        back, left = g.uniform(-.1, .7), g.uniform(-.25, .25)
        x, y = x - back * math.cos(a) - left * math.sin(a), y - back * math.sin(a) + left * math.cos(a)
        if math.hypot(x - r.x, y - r.y) > .8:
            r.people.append(dict(x=x, y=y, goal=(x, y), wait=0., v=.6, until=now + secs))
    elif name == "door":                                                # the narrowest place it has been through is shut
        t = [q for q in plan.trail if .3 < plan.dist[plan.cell(*q)] < .48 and math.hypot(q[0] - r.x, q[1] - r.y) > .9
             and math.hypot(q[0] - plan.pad[0], q[1] - plan.pad[1]) > 1.6]
        if t:
            q = t[int(g.integers(len(t)))]
            old = r.fixed_surface
            d = np.arange(-.5, .51, .04)
            w = np.array([(q[0] + a, q[1] + b) for a in d for b in d if .42 < math.hypot(a, b) < .5], np.float32)
            r.fixed_surface = np.concatenate([old, w])

            def undo():
                r.fixed_surface = old
            return undo
    elif name.startswith("moved"):                                      # carried to another place
        o = r.odom()
        s = plan.free_spots(.47)
        for _ in range(300):
            q, a = s[g.integers(len(s))], g.uniform(-math.pi, math.pi)
            if r._free(q[0], q[1], a) and math.hypot(q[0] - r.x, q[1] - r.y) > 1.:
                r.x, r.y, r.yaw_, r.vel = float(q[0]), float(q[1]), a, (0., 0., 0.)
                break
        if name == "moved, lost":                                       # its odometry did not notice
            a = o[2] - r.yaw_
            c, s_ = math.cos(a), math.sin(a)
            r.O = (o[0] - (c * r.x - s_ * r.y), o[1] - (s_ * r.x + c * r.y), a)


def watch_joins(ctl):
    """Remembers which map was taken back last. After it got lost that can be its own map of this office: no mistake."""
    find, ctl.took, ctl.before = ctl._find_map, None, None

    def look(pose, now):
        f = ctl.finder
        find(pose, now)
        if f is not None and ctl.finder is None:
            ctl.took = f.grid
    ctl._find_map = look


def judge(r, ctl, info, now):
    """Did it take the old map back, and how wrong is the charger on it?"""
    out = dict(found=ctl.finder is None, look_s=round(now - info["t"], 1), looks=ctl.finder.tries if ctl.finder is not None else None)
    if out["found"] and ctl.pad.pose is not None and ctl.pose is not None:
        import mapfind
        T = mapfind.between((r.x, r.y, r.yaw_), ctl.pose[:3])                # truth -> what the robot believes
        q = mapfind.apply(T, r.pad)
        out["pad_off"] = round(math.hypot(q[0] - ctl.pad.pose[0], q[1] - ctl.pad.pose[1]), 2)
        out["pad_turn"] = round(math.degrees(wrap(q[2] - ctl.pad.pose[2])), 1)
    out["before"] = out["found"] and (ctl.took is None or ctl.before is None or ctl.took is ctl.before)     # not sure: the old one
    return out


def play(seed, kind="mission", verbose=False, over=None):
    import wander
    import homing
    clock, info = Clock(), None
    real, time.monotonic = time.monotonic, clock
    start_thread, threading.Thread.start = threading.Thread.start, lambda self: None
    random.seed(seed)
    np.random.seed(seed % 2 ** 32)
    try:
        p = world_params(seed, kind)
        p.update(over or {})
        plan = Plan()
        r = Office(plan, p)
        args = SimpleNamespace(sim=True, auto=False, speed=.3, manual_speed=.5, max_speed=.8, fresh_map=True, dry_run=False,
                               resume_after=3, need_panel=False, no_pauses=False, rate=10., no_camera=True,
                               **dict.fromkeys(("life", "moods", "greet", "idle_habits"), EXTRAS))
        ctl = wander.Controller(args, r)
        args.sim = False
        ctl.map_saved_t = 1e18
        front = ctl.dock_sens = Front(r)
        ctl.cam = Eyes(r)
        ctl.lidar_sw = SimpleNamespace(set=r.lidar)
        ctl._update_status = lambda *a, **k: None
        log = []

        def say(m):
            log.append((round(clock.t - 1000, 1), m))
            if verbose:
                a, l, w = r.pad_frame()
                print("%6.1f  %-78s | %+.2f %+.2f %+4.0f  drift %+.0f" % (clock.t - 1000, m, a, l, math.degrees(w), math.degrees(r.O[2])))
        ctl.log = ctl.pad.log = say
        ctl._in_background = lambda job: job()

        def go(secs, until=None, each=None):
            end = clock.t + secs
            while clock.t < end:
                clock.t += .1
                if each:
                    each()
                ctl.step(clock.t)
                if until and until():
                    return True
            return False
        # it lies on the pad, charged; someone stands it up and walks it backwards off the pad with the remote
        r.p = dict(p, chg_delay=0.)
        go(4.5)
        r.p = p
        r.action("recovery")
        go(3)
        r.remote = True
        go(30, until=lambda: r.pad_frame()[0] < -1.2, each=lambda: sim_robot.SimRobot.move(r, -.3, 0., 0.))
        r.stop()
        go(.6)
        r.remote = False
        r.battery = 60
        r.collisions, r.hits = 0, []
        t0 = clock.t
        if kind == "dock":                                                  # placed somewhere near, "Start auto dock"
            s = plan.free_spots(.47)
            d = np.array([(math.cos(plan.pad[2]) * (x - plan.pad[0]) + math.sin(plan.pad[2]) * (y - plan.pad[1]),
                           -math.sin(plan.pad[2]) * (x - plan.pad[0]) + math.cos(plan.pad[2]) * (y - plan.pad[1])) for x, y in s])
            s = s[(d[:, 0] > -2.4) & (d[:, 0] < -.35) & (np.abs(d[:, 1]) < 1.2)]
            s = [q for q in s if r._free(q[0], q[1], p["start_yaw"])]
            r.x, r.y = (float(v) for v in s[r.rng.integers(len(s))])
            r.yaw_ = p["start_yaw"]
            r.O = (0., 0., 0.)
            go(4)
            t0 = clock.t
            front.gap_at = r.gap_at = clock.t + r.rng.uniform(2, 40)
            for _ in range(20):
                err = ctl._start_dock()
                if err is None:
                    break
                go(.5)
            ctl.dock_alone = True
        else:
            ctl.auto = True
            go(p["wander"])
            if kind.startswith("restart"):                                  # switched off, on again: new odometry numbers
                r, ctl, front, info = restart(plan, p, r, ctl, clock, say, kind)
                ctl.auto = True
                found = lambda: ctl.finder is None or kind == "restart_other"
                go(420, until=lambda: found() and clock.t - info["t"] > (420 if kind == "restart_other" else 5))
                info.update(judge(r, ctl, info, clock.t))
                if kind == "restart_other" or not info["found"]:
                    a, l, w = r.pad_frame()
                    return dict(seed=seed, kind=kind, ok=not info["before"] if kind == "restart_other" else False,
                                why="FOUND a map of another office" if info["before"] and kind == "restart_other" else "" if kind == "restart_other" else "old map not found",
                                secs=round(clock.t - info["t"], 1), collisions=r.collisions, hits=r.hits[:4], restart=info, recover=[], end=[a, l, w],
                                p={k: round(float(v), 4) for k, v in p.items() if k != "kind"})
                r.collisions, r.hits = 0, []
            r.battery = 24
            t0 = clock.t
            front.gap_at = clock.t + r.rng.uniform(20, 70)
            r.gap_at = clock.t + r.rng.uniform(0, 70)
        start = [round(v, 2) for v in r.pad_frame()]
        wandered = r.odo

        def over_():
            dr, h = ctl.dockrun, ctl.home
            if dr is not None and dr.phase == "docked":
                return True
            if kind in ("restart_wrong", "nasty") and ctl.auto:
                return False
            if h is not None and h.phase == "failed" and not (dr is not None and dr.active()):
                return clock.t - t0 > 15 and not ctl.auto
            return False
        limit = 900
        if kind == "guard":                                                 # a mission, and someone stands at the pad
            g = np.random.default_rng(seed + 7)
            hold, back, left = g.uniform(120, 1200), g.uniform(-.1, .7), g.uniform(-.25, .25)
            x, y, a_ = plan.pad
            x, y = x - back * math.cos(a_) - left * math.sin(a_), y - back * math.sin(a_) + left * math.cos(a_)
            if math.hypot(x - r.x, y - r.y) > 1.2:
                p["guard"] = hold
                r.people.append(dict(x=x, y=y, goal=(x, y), wait=0., v=.6, until=clock.t + hold))
            limit = 2700
        limit = 2700 if kind == "restart_wrong" else limit
        if kind == "nasty":
            limit, keep = 2700, tempfile.mkdtemp()
            wander.MAP_DIR, wander.MAP_FILE = keep, os.path.join(keep, "last.npz")
            ctl.pad.path = os.path.join(keep, "dock.json")
            ctl.pad._save()
            todo, undo, saved = trouble(p, plan), [], [-99.]
            p["trouble"] = [n for n, _, _ in todo]

            def life():
                nonlocal ctl, front
                if clock.t - saved[0] > 30 and not ctl.map_pending:
                    saved[0] = clock.t
                    ctl._save_map()
                for e in [e for e in undo if e[0] <= clock.t]:
                    e[1]()
                    undo.remove(e)
                if r.pos != "up" or ctl.dockrun is not None and ctl.dockrun.phase in ("lie", "docked"):
                    return
                for e in [e for e in todo if e[1] <= clock.t - t0]:
                    todo.remove(e)
                    if e[0] == "restart":
                        say("TROUBLE: restart")
                        bad, gap = front.bad, front.gap_at
                        ctl, front = again(r, ctl, say)
                        front.bad, front.gap_at = bad, gap
                        ctl.auto = True
                    else:
                        u = upset(e[0], e[2], plan, p, r, ctl, clock, say)
                        if u:
                            undo.append((clock.t + e[2], u))
        try:
            ended = go(limit, until=over_, each=life if kind == "nasty" else None)
        finally:
            if kind == "nasty":
                shutil.rmtree(keep, ignore_errors=True)
        dr, h = ctl.dockrun, ctl.home
        ok = dr is not None and dr.phase == "docked" and r._contact()
        why = "" if ok else (h.result if h is not None and h.phase == "failed" else dr.result if dr is not None and dr.result else
                             "timeout in " + (h.phase if h is not None else "-") + "/" + (dr.phase if dr is not None else "-"))
        rec = [m for _, m in log if "trying again (" in m or "another spot" in m or "wandering a bit" in m or "starting over" in m]
        a, l, w = r.pad_frame()
        known = ctl.grid.known.sum() * gridnav.RES ** 2
        return dict(seed=seed, kind=kind, ok=ok, why=why, secs=round(clock.t - t0, 1), collisions=r.collisions, hits=r.hits[:4],
                    restart=info, start=start, did=dict(Counter(r.actions)), met=sum("Meeting somebody" in m for _, m in log), wandered=round(wandered, 1), known=round(float(known), 1), lost=round(math.degrees(wrap(r.O[2] + ctl.lock_map.fix[2])), 1) if hasattr(ctl, "lock_map") else None, drift=round(math.degrees(r.O[2]), 1), ended=ended,
                    end=[round(a, 3), round(l, 3), round(math.degrees(w), 1)], lies=r.actions.count("standdown"),
                    recover=[m.split("] ")[-1].split(" - ")[0] for m in rec], trouble=p.get("trouble"), p={k: round(float(v), 4) for k, v in p.items() if k not in ("kind", "trouble")})
    finally:
        time.monotonic, threading.Thread.start = real, start_thread


def _job(a):
    t = time.time()
    try:
        d = play(*a)
    except Exception as e:                                                   # noqa: BLE001
        import traceback
        d = dict(seed=a[0], kind=a[1], ok=False, why="CRASH " + repr(e), secs=0, collisions=0, recover=[], tb=traceback.format_exc()[-900:], p={})
    d["cpu"] = round(time.time() - t, 1)
    return d


def main():
    a = argparse.ArgumentParser()
    a.add_argument("what", choices=("run", "one", "plan"))
    a.add_argument("rest", nargs="*")
    a.add_argument("--n", type=int, default=100)
    a.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 4) - 6))
    a.add_argument("--seed", type=int, default=0)
    a.add_argument("--kind", default="mission")
    a.add_argument("--out", default="")
    a = a.parse_args()
    if a.what == "plan":
        return make_plan(a.rest[0], tuple(map(float, a.rest[1:4])))
    if a.what == "one":
        d = play(a.seed, a.kind, True)
        return print(json.dumps(d))
    from multiprocessing import Pool
    todo = [(s, k) for s in range(a.seed, a.seed + a.n) for k in a.kind.split(",")]
    out, res = open(a.out, "a") if a.out else None, []
    with Pool(a.jobs, maxtasksperchild=20) as pool:
        for d in pool.imap_unordered(_job, todo):
            res.append(d)
            if out:
                out.write(json.dumps(d) + "\n")
                out.flush()
    report(res)


def report(res):
    for k in sorted({d["kind"] for d in res}):
        q = [d for d in res if d["kind"] == k]
        good = [d for d in q if d["ok"]]
        secs = sorted(d["secs"] for d in good) or [0]
        print("%s: %d runs, charged %d (%.1f%%), with a touch %d, time median %.0f s, 95%% %.0f s, first try %d" % (
            k, len(q), len(good), 100. * len(good) / len(q), sum(d["collisions"] > 0 for d in q),
            secs[len(secs) // 2], secs[int(.95 * (len(secs) - 1))], sum(not d["recover"] for d in good)))
        print("   gave up:", dict(Counter(d["why"][:60] for d in q if not d["ok"]).most_common(12)))
        print("   recoveries:", dict(Counter(m[:50] for d in q for m in d["recover"]).most_common(14)))


if __name__ == "__main__":
    main()
