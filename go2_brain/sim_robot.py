"""
Simple simulation for tests without a robot: a room + things in it, a noisy point cloud like the Go2 L1 LiDAR's
(±30° blind behind, only part of the points in each frame), delayed speed response, collisions with a rectangular body.
Same interface as RobotIO: move/stop/action/remote_active/yaw/velocity/lidar_points_base.

Scenes (SimRobot(scene=...) or wander.py --sim-scene):
  room  - 8x6 m room, boxes, chair legs
  tight - 7x5 m: partition with a 0.75 m door, 0.9 m corridor, 0.6-0.8 m passages between furniture
  deadend - 7x5 m: two dead ends (pockets) 0.82 m wide and 2 m deep - it cannot turn inside, it has to back out

The Go2's built-in obstacle avoidance (BUILTIN_AVOID) is imitated: with an obstacle closer than 0.30 m ahead the
robot ignores forward commands (on the real robot this made it "creep forward without moving").
"""
import math
import threading
import time

import numpy as np

from gridnav import FOOTPRINT, LIDAR_X, fp_contains

SCENES = {
    "room": dict(
        room=(-4.0, 4.0, -3.0, 3.0),
        boxes=[(1.0, 1.6, -0.6, 0.3), (-2.6, -1.8, 1.0, 2.2), (2.2, 2.6, 1.4, 3.0), (-1.0, -0.4, -3.0, -2.0)],
        legs=[(-1.5, -0.5), (-1.0, -0.6), (-1.5, 0.0), (-1.0, 0.05), (3.0, -1.5), (3.4, -1.9),
              (0.0, 1.8), (0.5, 2.1), (-3.2, -1.4), (-2.8, -2.2)],
        start=(0.0, 0.0, 0.0)),
    "tight": dict(
        room=(-3.5, 3.5, -2.5, 2.5),
        boxes=[
            # partition x=0, door y 0.6..1.35 (0.75 m)
            (-0.05, 0.05, -2.5, 0.6), (-0.05, 0.05, 1.35, 2.5),
            # 0.9 m corridor in the left room (between a long cupboard and the wall)
            (-3.5, -1.2, -1.6, -1.3),
            # furniture in the right room: passages of 0.8 m and 0.65 m between it
            (0.9, 1.6, -0.8, 0.2), (2.4, 3.0, -0.8, 0.2), (1.6, 2.4, 1.0, 1.4),
            (2.25, 3.5, -2.5, -1.85),
        ],
        legs=[(-2.2, 0.4), (-1.6, 0.4), (-2.2, 1.0), (-1.6, 1.0), (1.2, 1.9), (0.7, -1.7)],
        start=(-2.5, -0.5, 0.0)),
    "deadend": dict(
        room=(-3.5, 3.5, -2.5, 2.5),
        boxes=[
            # dead end on the right: x 0.5..2.5, 0.82 m wide inside (y -0.41..0.41), closed at the end
            (0.5, 2.5, 0.41, 0.46), (0.5, 2.5, -0.46, -0.41), (2.5, 2.55, -0.46, 0.46),
            # dead end on the left: up to the wall, 0.82 m wide inside (y 1.25..2.07)
            (-3.5, -1.5, 1.2, 1.25), (-3.5, -1.5, 2.07, 2.12),
            (-1.0, 0.0, -2.0, -1.4),
        ],
        legs=[(-2.5, -1.0), (2.8, 1.5)],
        start=(-1.0, 0.0, 0.0)),
}
BUILTIN_AVOID = None    # m, the Go2's own obstacle avoidance (e.g. 0.30): does not go forward with an obstacle closer than this ahead.
                        # On the real robot wander.py switches it off -> default None
LIDAR_KEEP = 0.3        # the L1 scan does not repeat: each frame brings only part of the points
LIDAR_NOISE = 0.02      # m
LIDAR_OUTLIERS = 0.004  # noise: this share of the points are random "ghost" points in the air
BODY_HALF_LEN, BODY_HALF_W = 0.35, 0.165  # only for old statistics; collisions use gridnav.FOOTPRINT
DEAD_V, DEAD_W = 0.12, 0.35  # weaker commands do nothing, as on the real Go2 (measured 2026-12-22)
VEL_TAU = 0.3           # s: the Go2 reaches a commanded speed with ~0.3 s of delay
GROUND_Z = -0.32        # floor relative to the LiDAR/body centre


def _wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _rect_pts(x0, x1, y0, y1, step=0.03):
    xs, ys = np.arange(x0, x1 + 1e-6, step), np.arange(y0, y1 + 1e-6, step)
    edges = [np.stack([xs, np.full_like(xs, y0)], 1), np.stack([xs, np.full_like(xs, y1)], 1),
             np.stack([np.full_like(ys, x0), ys], 1), np.stack([np.full_like(ys, x1), ys], 1)]
    return np.concatenate(edges)


class SimRobot:
    battery = 100
    battery_ma = -2000

    def charging(self):
        return False

    cloud_frame = "sim"
    state = None

    def __init__(self, scene="room"):
        sc = SCENES[scene]
        self.scene = scene
        self.room, self.legs = sc["room"], sc["legs"]
        self.boxes = sc["boxes"]
        self.lock = threading.Lock()
        self.x, self.y, self.yaw_ = sc["start"]
        self.cmd, self.cmd_t = (0.0, 0.0, 0.0), 0.0
        self.vel = (0.0, 0.0, 0.0)
        self.t = time.monotonic()
        self.collisions = 0
        self._in_contact = False
        self.odo = 0.0
        self.remote = False
        self.actions = []
        rects = [self.room] + self.boxes + [(x - 0.03, x + 0.03, y - 0.03, y + 0.03) for x, y in self.legs]
        self.surface = np.concatenate([_rect_pts(*b) for b in rects]).astype(np.float32)   # for collisions
        self.rng = np.random.default_rng()
        zs = (-0.2, 0.0, 0.2)
        self.world = np.concatenate([np.column_stack([self.surface, np.full(len(self.surface), z)])
                                     for z in zs]).astype(np.float32)
        rng = np.random.default_rng(0)
        r, a = rng.uniform(0.45, 2.5, 4000), rng.uniform(-math.radians(150), math.radians(150), 4000)
        self.floor = np.column_stack([r * np.cos(a), r * np.sin(a), GROUND_Z + rng.normal(0, 0.01, 4000)]
                                     ).astype(np.float32)

    def visitor(self):
        """Somebody walks about in the room: what the camera would say about it (only for the picture in the app)."""
        t = time.monotonic() * .25
        with self.lock:
            dx, dy, a = 2.4 * math.cos(t) + .3 - self.x, 1.9 * math.sin(t) * math.cos(t) + .5 - self.y, self.yaw_
        f, l = math.cos(a) * dx + math.sin(a) * dy, -math.sin(a) * dx + math.cos(a) * dy
        return {"t": round(time.time() * 6) / 6, "seen": [(math.atan2(l, f), f - .3, math.sin(3 * t) > .6)] if f > .8 and abs(l) < .6 * f and f < 5 else []}

    # ---------------------------------------------------------------- physics
    def _free(self, x, y, yaw):
        """Does the rectangular body touch no surface?"""
        d = self.surface - np.array([x, y], np.float32)
        c, s = math.cos(yaw), math.sin(yaw)
        bx, by = c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]
        return not bool(fp_contains(bx, by).any())

    def _front_gap(self):
        """From the front edge of the body to the nearest surface straight ahead (called under the lock)."""
        d = self.surface - np.array([self.x, self.y], np.float32)
        c, s = math.cos(self.yaw_), math.sin(self.yaw_)
        bx, by = c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]
        sel = (bx > BODY_HALF_LEN) & (np.abs(by) < BODY_HALF_W + 0.05)
        return float((bx[sel] - BODY_HALF_LEN).min()) if sel.any() else 9.0

    def clearance_now(self):
        """Distance from the edge of the body to the nearest surface (for statistics)."""
        with self.lock:
            d = self.surface - np.array([self.x, self.y], np.float32)
            c, s = math.cos(self.yaw_), math.sin(self.yaw_)
        bx, by = c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]
        best = 9.0
        for x0, x1, hw in FOOTPRINT:
            dx = np.maximum(np.maximum(x0 - bx, bx - x1), 0)
            dy = np.maximum(np.abs(by) - hw, 0)
            best = min(best, float(np.hypot(dx, dy).min()))
        return best

    def _update(self):
        now = time.monotonic()
        with self.lock:
            dt = min(max(now - self.t, 0.0), 0.2)
            self.t = now
            if dt == 0.0:
                return
            cmd = self.cmd if now - self.cmd_t < 1.0 else (0.0, 0.0, 0.0)
            if max(abs(cmd[0]), abs(cmd[1])) < DEAD_V and abs(cmd[2]) < DEAD_W:
                cmd = (0.0, 0.0, 0.0)
            if BUILTIN_AVOID is not None and cmd[0] > 0 and self._front_gap() < BUILTIN_AVOID:
                cmd = (0.0, cmd[1], cmd[2])          # the Go2 itself refuses to go forward
            a = min(1.0, dt / VEL_TAU)
            vx, vy, wz = (v + (c - v) * a for v, c in zip(self.vel, cmd))
            nyaw = (self.yaw_ + wz * dt + math.pi) % (2 * math.pi) - math.pi
            c, s = math.cos(self.yaw_), math.sin(self.yaw_)
            nx = self.x + (vx * c - vy * s) * dt
            ny = self.y + (vx * s + vy * c) * dt
            if self._free(nx, ny, nyaw):
                self.odo += math.hypot(nx - self.x, ny - self.y)
                self.x, self.y, self.yaw_ = nx, ny, nyaw
                self.vel = (vx, vy, wz)
                self._in_contact = False
            else:
                if not self._in_contact:
                    self.collisions += 1
                    self.last_hit = (round(self.x, 2), round(self.y, 2), round(math.degrees(self.yaw_)), cmd)
                    self._in_contact = True
                self.vel = (0.0, 0.0, 0.0)

    # ---------------------------------------------------------------- RobotIO interface
    def _scan(self):
        """One LiDAR frame in the world frame: walls hide what is behind them, ±30° blind behind, noise and ghost points."""
        self._update()
        with self.lock:
            x, y, yaw = self.x, self.y, self.yaw_
        c, s = math.cos(yaw), math.sin(yaw)
        lx, ly = x + LIDAR_X * c, y + LIDAR_X * s
        nb = 720
        sx, sy = self.surface[:, 0] - lx, self.surface[:, 1] - ly
        sr = np.hypot(sx, sy)
        sb = ((np.arctan2(sy, sx) + math.pi) / (2 * math.pi) * nb).astype(int) % nb
        rmin = np.full(nb, 99.0)
        np.minimum.at(rmin, sb, sr)
        w = self.world[self.rng.random(len(self.world)) < LIDAR_KEEP]
        wx, wy = w[:, 0] - lx, w[:, 1] - ly
        wr = np.hypot(wx, wy)
        wa = np.arctan2(wy, wx)
        wb = ((wa + math.pi) / (2 * math.pi) * nb).astype(int) % nb
        vis = (wr <= rmin[wb] + 0.05) & (wr < 5.0) & (np.abs(_wrap(wa - yaw)) < math.radians(150))
        w = w[vis] + self.rng.normal(0, LIDAR_NOISE, (int(vis.sum()), 3)).astype(np.float32)
        # floor: in the visible sector, up to the first obstacle
        nf = 1500
        fa = yaw + self.rng.uniform(-math.radians(150), math.radians(150), nf)
        fr = self.rng.uniform(0.35, 4.5, nf)
        fb = ((fa + math.pi) % (2 * math.pi) / (2 * math.pi) * nb).astype(int) % nb
        keep = fr < rmin[fb]
        fl = np.column_stack([lx + fr * np.cos(fa), ly + fr * np.sin(fa),
                              GROUND_Z + self.rng.normal(0, 0.01, nf)])[keep]
        # ghost points (noise)
        no = int(len(w) * LIDAR_OUTLIERS) + 1
        oa = yaw + self.rng.uniform(-2.5, 2.5, no)
        orr = self.rng.uniform(0.4, 4.0, no)
        ob = np.column_stack([lx + orr * np.cos(oa), ly + orr * np.sin(oa), self.rng.uniform(-0.2, 0.3, no)])
        pts = np.concatenate([w, fl, ob]).astype(np.float32)
        self._last_scan = (pts, (x, y, yaw, "sim"))
        return self._last_scan

    def take_clouds(self):
        """Frames since the last call: [(world points, (x, y, yaw, source))]."""
        return [self._scan()]

    def lidar_points_base(self, max_age=0.6):
        pts, (x, y, yaw, _) = self._last_scan if getattr(self, "_last_scan", None) else self._scan()
        d = pts.copy()
        d[:, 0] -= x
        d[:, 1] -= y
        c, s = math.cos(yaw), math.sin(yaw)
        return np.column_stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1], d[:, 2]]).astype(np.float32)

    def remote_active(self):
        return self.remote

    def yaw(self):
        self._update()
        return self.yaw_

    def velocity(self):
        return self.vel

    def pose(self):
        with self.lock:
            return self.x, self.y, self.yaw_, "sim"

    def move(self, vx, vy, wz):
        self._update()
        with self.lock:
            self.cmd, self.cmd_t = (float(vx), float(vy), float(wz)), time.monotonic()
        return 0

    def stop(self):
        self._update()
        with self.lock:
            self.cmd, self.cmd_t = (0.0, 0.0, 0.0), time.monotonic()
        return 0

    def action(self, name):
        self.actions.append(name)
        return 0

    def motion_mode(self):
        return "sim"

    def debug(self):
        with self.lock:
            return {"x": round(self.x, 2), "y": round(self.y, 2), "yaw": round(math.degrees(self.yaw_)),
                    "yaw_rad": round(self.yaw_, 3), "collisions": self.collisions, "odo": round(self.odo, 1),
                    "room": self.room, "boxes": self.boxes, "legs": self.legs,
                    "body": [BODY_HALF_LEN, BODY_HALF_W]}
