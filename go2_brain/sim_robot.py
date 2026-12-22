"""
Robotsuz sınaq üçün sadə simulyasiya: otaq + əşyalar, Go2 L1 LiDAR-ına bənzər küylü nöqtə buludu
(arxa ±30° kor zona, hər kadrda nöqtələrin bir hissəsi), sürət cavabında gecikmə, düzbucaqlı gövdə ilə toqquşma.
RobotIO ilə eyni interfeys: move/stop/action/remote_active/yaw/velocity/lidar_points_base.

Səhnələr (SimRobot(scene=...) və ya wander.py --sim-scene):
  room  - 8x6 m otaq, qutular, stul ayaqları
  tight - 7x5 m: 0.75 m qapılı arakəsmə, 0.9 m dəhliz, mebel arasında 0.6-0.8 m keçidlər
  deadend - 7x5 m: iki 0.82 m enli, 2 m dərin dalan (cib) - içində yerində dönmək olmur, geri çıxmaq lazımdır

Go2-nin daxili maneədən qaçması (BUILTIN_AVOID) təqlid olunur: qabaqda 0.30 m-dən yaxın maneə varsa robot irəli
əmrə məhəl qoymur (real robotda bu "irəli sürünürəm, amma yerimdən tərpənmirəm" vəziyyəti yaradırdı).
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
            # arakəsmə x=0, qapı y 0.6..1.35 (0.75 m)
            (-0.05, 0.05, -2.5, 0.6), (-0.05, 0.05, 1.35, 2.5),
            # sol otaqda 0.9 m dəhliz (uzun şkaf ilə divar arası)
            (-3.5, -1.2, -1.6, -1.3),
            # sağ otaqda mebel: aralarında 0.8 m və 0.65 m keçidlər
            (0.9, 1.6, -0.8, 0.2), (2.4, 3.0, -0.8, 0.2), (1.6, 2.4, 1.0, 1.4),
            (2.25, 3.5, -2.5, -1.85),
        ],
        legs=[(-2.2, 0.4), (-1.6, 0.4), (-2.2, 1.0), (-1.6, 1.0), (1.2, 1.9), (0.7, -1.7)],
        start=(-2.5, -0.5, 0.0)),
    "deadend": dict(
        room=(-3.5, 3.5, -2.5, 2.5),
        boxes=[
            # sağda dalan: x 0.5..2.5, daxili en 0.82 m (y -0.41..0.41), sonu bağlı
            (0.5, 2.5, 0.41, 0.46), (0.5, 2.5, -0.46, -0.41), (2.5, 2.55, -0.46, 0.46),
            # solda dalan: otaq divarına qədər, daxili en 0.82 m (y 1.25..2.07)
            (-3.5, -1.5, 1.2, 1.25), (-3.5, -1.5, 2.07, 2.12),
            (-1.0, 0.0, -2.0, -1.4),
        ],
        legs=[(-2.5, -1.0), (2.8, 1.5)],
        start=(-1.0, 0.0, 0.0)),
}
BUILTIN_AVOID = None    # m, Go2-nin öz maneə qaçması (məs. 0.30): qabaqda bundan yaxın maneə varsa irəli getmir.
                        # Real robotda wander.py onu söndürür -> default None
LIDAR_KEEP = 0.3        # L1 təkrarlanmayan skan: hər kadrda nöqtələrin yalnız bir hissəsi gəlir
LIDAR_NOISE = 0.02      # m
LIDAR_OUTLIERS = 0.004  # küy: nöqtələrin bu payı havada təsadüfi "xəyali" nöqtələrdir
BODY_HALF_LEN, BODY_HALF_W = 0.35, 0.165  # yalnız köhnə statistika üçün; toqquşma gridnav.FOOTPRINT ilədir
DEAD_V, DEAD_W = 0.12, 0.35  # weaker commands do nothing, as on the real Go2 (measured 2026-12-22)
VEL_TAU = 0.3           # s: Go2 sürət əmrinə ~0.3 s gecikmə ilə çatır
GROUND_Z = -0.32        # LiDAR/gövdə mərkəzinə görə döşəmə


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
        self.surface = np.concatenate([_rect_pts(*b) for b in rects]).astype(np.float32)   # toqquşma üçün
        self.rng = np.random.default_rng()
        zs = (-0.2, 0.0, 0.2)
        self.world = np.concatenate([np.column_stack([self.surface, np.full(len(self.surface), z)])
                                     for z in zs]).astype(np.float32)
        rng = np.random.default_rng(0)
        r, a = rng.uniform(0.45, 2.5, 4000), rng.uniform(-math.radians(150), math.radians(150), 4000)
        self.floor = np.column_stack([r * np.cos(a), r * np.sin(a), GROUND_Z + rng.normal(0, 0.01, 4000)]
                                     ).astype(np.float32)

    # ---------------------------------------------------------------- fizika
    def _free(self, x, y, yaw):
        """Düzbucaqlı gövdə heç bir səthə toxunmur?"""
        d = self.surface - np.array([x, y], np.float32)
        c, s = math.cos(yaw), math.sin(yaw)
        bx, by = c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]
        return not bool(fp_contains(bx, by).any())

    def _front_gap(self):
        """Gövdənin qabaq kənarından düz qabaqdakı ən yaxın səthə qədər (lock altında çağırılır)."""
        d = self.surface - np.array([self.x, self.y], np.float32)
        c, s = math.cos(self.yaw_), math.sin(self.yaw_)
        bx, by = c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1]
        sel = (bx > BODY_HALF_LEN) & (np.abs(by) < BODY_HALF_W + 0.05)
        return float((bx[sel] - BODY_HALF_LEN).min()) if sel.any() else 9.0

    def clearance_now(self):
        """Gövdə kənarından ən yaxın səthə məsafə (statistika üçün)."""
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
                cmd = (0.0, cmd[1], cmd[2])          # Go2 özü irəli getməkdən imtina edir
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

    # ---------------------------------------------------------------- RobotIO interfeysi
    def _scan(self):
        """Bir LiDAR kadrı dünya çərçivəsində: divarlar arxasını gizlədir, arxa ±30° kor, küy və xəyali nöqtələr."""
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
        # döşəmə: görünən sektorda, ilk maneəyə qədər
        nf = 1500
        fa = yaw + self.rng.uniform(-math.radians(150), math.radians(150), nf)
        fr = self.rng.uniform(0.35, 4.5, nf)
        fb = ((fa + math.pi) % (2 * math.pi) / (2 * math.pi) * nb).astype(int) % nb
        keep = fr < rmin[fb]
        fl = np.column_stack([lx + fr * np.cos(fa), ly + fr * np.sin(fa),
                              GROUND_Z + self.rng.normal(0, 0.01, nf)])[keep]
        # xəyali nöqtələr (küy)
        no = int(len(w) * LIDAR_OUTLIERS) + 1
        oa = yaw + self.rng.uniform(-2.5, 2.5, no)
        orr = self.rng.uniform(0.4, 4.0, no)
        ob = np.column_stack([lx + orr * np.cos(oa), ly + orr * np.sin(oa), self.rng.uniform(-0.2, 0.3, no)])
        pts = np.concatenate([w, fl, ob]).astype(np.float32)
        self._last_scan = (pts, (x, y, yaw, "sim"))
        return self._last_scan

    def take_clouds(self):
        """Son çağırışdan bəri gələn kadrlar: [(dünya nöqtələri, (x, y, yaw, mənbə))]."""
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
