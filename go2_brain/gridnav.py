"""
gridnav - navigation on an occupancy grid, with the REAL body shape of the Go2.

  GridMap      lasting map in the odometry (world) frame, 5 cm cells.
               LiDAR noise is filtered: a cell becomes an "obstacle" only when several points/frames confirm it, and
               it is cleared only when the LiDAR sees behind it (a ray passes through) -> edges do not flicker.
               Obstacles in the blind zone behind are remembered; where the robot's body is gets marked "free".
               Saved to disk (maps/last.npz) and used again the next time it starts in the same place.
  FOOTPRINT    body shape from above: body+head, front legs, rear legs. Measured on a standing Go2
               (thigh 0.72 rad, calf -1.52 rad): the rear knees stick out ~0.36 m BEHIND the centre (~16 cm above the floor),
               the body between the legs is narrow (±0.10 m).
  GridWanderer random wandering: picks a goal on the map that is reachable, little visited and has ROOM TO TURN AROUND;
               plans a path that stays as far from obstacles as it can (navigation function, Dijkstra); DWA follows
               that path - enters corners from the open side in a wide arc, not straight. Goals are never set in a narrow
               pocket without room to turn, so the robot does not enter dead ends. Reversing is a last resort (heavy penalty).
  check_cmd    last safety check (wandering and joystick): a command is reduced/cut when the body shape would hit
               an obstacle within 0.8 s; raw LiDAR points that are very close (a person) - emergency stop.

Coordinates: world - odometry (X, Y), body - X forward, Y left. Python 3.8 / numpy 1.17 / scipy 1.3 / cv2 4.1.
"""
import collections
import math
import os
import random
import time

import cv2
import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

RES = 0.05
OBS_MIN_H, OBS_MAX_H = 0.10, 0.75     # points at this height above the floor are obstacles
LIDAR_X = 0.28                         # the L1 is in the head, ~0.28 m ahead of the body centre

# (x0, x1, half width) - rectangles in body coordinates; together they are the robot's shape from above
FOOTPRINT = (
    (-0.24, 0.33, 0.10),     # body + head (LiDAR)
    (0.00, 0.28, 0.165),     # front legs: knee (+0.05) .. thigh motor, with the swing of a step
    (-0.39, -0.11, 0.165),   # rear legs: knees sticking out behind (-0.36) .. step
)
R_CIRC = max(math.hypot(x, hw) for x0, x1, hw in FOOTPRINT for x in (x0, x1))   # radius for turning on the spot ~0.42
HALF_W = max(hw for _, _, hw in FOOTPRINT)                                         # 0.165
R_PASS = HALF_W + 0.03     # a path may pass through this much width (centre to obstacle)
R_TURN = R_CIRC + 0.03     # room to turn on the spot at the goal
R_PREF = 0.65              # the path tries to stay this far from obstacles


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def fp_contains(bx, by, pad=0.0):
    m = np.zeros(np.shape(bx), bool)
    for x0, x1, hw in FOOTPRINT:
        m |= (bx > x0 - pad) & (bx < x1 + pad) & (np.abs(by) < hw + pad)
    return m


def fp_samples(spacing=0.05, pad=0.0):
    """Points covering the body area (edges included)."""
    out = []
    for x0, x1, hw in FOOTPRINT:
        xa, xb, h = x0 - pad, x1 + pad, hw + pad
        nx = int(math.ceil((xb - xa) / spacing)) + 1
        ny = int(math.ceil(2 * h / spacing)) + 1
        X, Y = np.meshgrid(np.linspace(xa, xb, nx), np.linspace(-h, h, ny))
        out.append(np.stack([X.ravel(), Y.ravel()], 1))
    p = np.concatenate(out)
    _, i = np.unique(np.round(p / 0.01).astype(np.int32), axis=0, return_index=True)
    return p[np.sort(i)].astype(np.float32)


def fp_outline():
    """Body outline (polygon) for the panel, in body coordinates."""
    s = 0.005
    xs, ys = np.arange(-0.45, 0.40, s), np.arange(-0.22, 0.22, s)
    X, Y = np.meshgrid(xs, ys, indexing="ij")
    m = fp_contains(X, Y).astype(np.uint8)
    res = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    cnt = max(res[-2], key=cv2.contourArea)[:, 0, :]          # (col=iy, row=ix)
    return [[round(float(xs[r]), 3), round(float(ys[c]), 3)] for c, r in cnt]


FP_PTS = fp_samples(0.05)        # for marking the body on the map
# Whole box around the legs. Between front and back legs the body is narrower: specks there are never seen again
# (LiDAR blind spot) and blocked every move, though nothing solid can stand between the legs.
_hx, _hy = np.meshgrid(np.arange(-0.39, 0.331, 0.04), np.linspace(-HALF_W, HALF_W, 9))
FP_BOX = np.stack([_hx.ravel(), _hy.ravel()], 1).astype(np.float32)
# Sparse (8 cm) points are enough for planning: the check uses a distance field (d < margin + 2.5 cm),
# the gaps between points are at most ~4 cm. A dense 4 cm set for the last check (check_cmd, margin 0).
FP_PLAN = fp_samples(0.08)
FP_FINE = fp_samples(0.04)
FP_OUTLINE = fp_outline()


def _first_per_bin(b, r, nb, largest=False):
    """Smallest (or largest) r per bin - much faster than np.minimum.at."""
    out = np.full(nb, -1.0 if largest else np.inf, np.float32)
    if len(b) == 0:
        return out
    o = np.lexsort((-r if largest else r, b))
    bs = b[o]
    first = np.ones(len(bs), bool)
    first[1:] = bs[1:] != bs[:-1]
    out[bs[first]] = r[o][first]
    return out


def _shift(a, sx, sy):
    out = np.zeros_like(a)
    n0, n1 = a.shape
    xs, xd = (slice(sx, n0), slice(0, n0 - sx)) if sx >= 0 else (slice(0, n0 + sx), slice(-sx, n0))
    ys, yd = (slice(sy, n1), slice(0, n1 - sy)) if sy >= 0 else (slice(0, n1 + sy), slice(-sy, n1))
    out[xd, yd] = a[xs, ys]
    return out


# =============================================================================
class GridMap:
    OCC_T = 2.0        # this much "evidence" - an obstacle (one noise point = 1)
    EV_MAX = 8.0
    DECAY = 0.7        # evidence drops by this much in a frame that sees the cell free (gone in ~0.4 s)
    MAX_RANGE = 5.0
    NB = 720           # polar bins (0.5°)
    VISIT = 4          # visit map: 4 cells = 20 cm

    def __init__(self, size_m=40.0):
        self.n = int(round(size_m / RES)) // self.VISIT * self.VISIT
        self.clear()

    def clear(self):
        n = self.n
        self.ev = np.zeros((n, n), np.float32)
        self.known = np.zeros((n, n), bool)
        self.visit = np.zeros((n // self.VISIT, n // self.VISIT), np.float32)
        self.ox = self.oy = None
        self.ground_z = None
        self.ground_tilt = (0.0, 0.0)
        self.src = None
        self.version = 0
        self.virtual = []          # [(x, y, end time)] - obstacles the LiDAR does not see (glass etc.)
        self.zones, self.zone_key, self.zone_at = [], None, None      # [(closed outline, margin m)]: cars (cars.py). Only ever more obstacles
        self.pose = None
        self.trail = []

    # ---------------------------------------------------------------- coordinates
    def cell(self, x, y):
        return int(math.floor((x - self.ox) / RES)), int(math.floor((y - self.oy) / RES))

    def _keep_inside(self, x, y):
        if self.ox is None:
            self.ox = x - self.n * RES / 2
            self.oy = y - self.n * RES / 2
            return
        m = int(7.0 / RES)
        ix, iy = self.cell(x, y)
        if m <= ix < self.n - m and m <= iy < self.n - m:
            return
        q = self.VISIT
        sx = (ix - self.n // 2) // q * q
        sy = (iy - self.n // 2) // q * q
        self.ev = _shift(self.ev, sx, sy)
        self.known = _shift(self.known, sx, sy)
        self.visit = _shift(self.visit, sx // q, sy // q)
        self.ox += sx * RES
        self.oy += sy * RES

    # ---------------------------------------------------------------- update
    def update(self, pts, pose, now=None):
        """pts: (N,3) LiDAR points in the world frame; pose: (x, y, yaw[, source]) at the time of the frame."""
        x, y, yaw = pose[0], pose[1], pose[2]
        src = pose[3] if len(pose) > 3 else None
        if src != self.src:
            if self.src is not None:
                self.clear()
            self.src = src
        if self.pose is not None and math.hypot(x - self.pose[0], y - self.pose[1]) > 1.0:
            self.trail = []                  # the odometry jumped
        self._keep_inside(x, y)
        self.pose = (x, y, yaw)
        if pts is not None and len(pts):
            self._integrate(np.asarray(pts, np.float32), x, y, yaw)
        self._mark_body(x, y, yaw)
        self.version += 1

    def _integrate(self, pts, x, y, yaw):
        if len(pts) > 40000:
            pts = pts[np.random.choice(len(pts), 40000, replace=False)]
        dx, dy = pts[:, 0] - x, pts[:, 1] - y
        r = np.hypot(dx, dy)
        self._fit_ground(pts[:, 2], dx, dy, r)
        if self.ground_z is None:
            return
        a, b = self.ground_tilt
        h = pts[:, 2] - (self.ground_z + a * dx + b * dy)
        c, s = math.cos(yaw), math.sin(yaw)
        bx, by = c * dx + s * dy, -s * dx + c * dy
        lx, ly = x + LIDAR_X * c, y + LIDAR_X * s
        pr = np.hypot(pts[:, 0] - lx, pts[:, 1] - ly).astype(np.float32)
        inr = (r < self.MAX_RANGE) & ~fp_contains(bx, by, 0.05)       # its own body (legs) is not an obstacle
        # Floor right below the LiDAR: the ray points steeply down, a range error becomes a height error
        # (in real frames the floor 5-12 cm ahead of the nose "rises" up to 14 cm) -> the limit is higher close by
        obs = inr & (h > OBS_MIN_H + 0.006 / np.maximum(pr, 0.02)) & (h < OBS_MAX_H)
        ret = inr & (h < OBS_MAX_H)                                     # the floor too: the ray is free up to there

        # --- polar visibility: nearest obstacle and farthest return per 0.5° (from the LiDAR's position)
        pa = np.arctan2(pts[:, 1] - ly, pts[:, 0] - lx)
        pb = (((pa + math.pi) / (2 * math.pi)) * self.NB).astype(np.int32) % self.NB
        r_obs = _first_per_bin(pb[obs], pr[obs], self.NB)
        r_ret = _first_per_bin(pb[ret], pr[ret], self.NB, largest=True)
        r_obs_w = r_obs.copy()
        for k in (-2, -1, 1, 2):                                        # neighbouring rays too (thin obstacles)
            r_obs_w = np.minimum(r_obs_w, np.roll(r_obs, k))
        free_r = np.minimum(r_obs_w - 0.08, r_ret * 0.9)

        # --- evidence drops in cells seen free
        R = int(self.MAX_RANGE / RES)
        ix, iy = self.cell(lx, ly)
        i0, i1 = max(ix - R, 0), min(ix + R, self.n)
        j0, j1 = max(iy - R, 0), min(iy + R, self.n)
        gx = self.ox + (np.arange(i0, i1, dtype=np.float32) + 0.5) * RES - lx
        gy = self.oy + (np.arange(j0, j1, dtype=np.float32) + 0.5) * RES - ly
        ca = np.arctan2(gy[None, :], gx[:, None])
        cr = np.hypot(gx[:, None], gy[None, :])
        cb = (((ca + math.pi) / (2 * math.pi)) * self.NB).astype(np.int32) % self.NB
        fm = cr < free_r[cb]
        sub = self.ev[i0:i1, j0:j1]
        sub[fm] *= self.DECAY
        self.known[i0:i1, j0:j1] |= fm

        # --- obstacle points: evidence grows
        if obs.any():
            ox_ = ((pts[obs, 0] - self.ox) / RES).astype(np.int32)
            oy_ = ((pts[obs, 1] - self.oy) / RES).astype(np.int32)
            ok = (ox_ >= 0) & (ox_ < self.n) & (oy_ >= 0) & (oy_ < self.n)
            u, cnt = np.unique(ox_[ok] * self.n + oy_[ok], return_counts=True)
            evf = self.ev.reshape(-1)
            # a single point (may be noise) is little evidence; 2+ points in one cell in the same frame - a real surface
            add = np.where(cnt >= 2, np.minimum(cnt, 4), 0.4).astype(np.float32)
            evf[u] = np.minimum(evf[u] + add, self.EV_MAX)
            self.known.reshape(-1)[u] = True

    def _fit_ground(self, z, dx, dy, r):
        """Floor height: the lowest points (10th percentile) of each 25 cm area -> their median, smoothed over time.
        - Close by, points of the L1 also fall BELOW the floor (noise): a simple "lowest 5%" put the floor ~3 cm too
          low, and floor noise far away crossed the 10 cm limit and looked like obstacles (ray-like streaks).
        - The floor is really flat (<1°); one frame (0.07 s) sees only part of the surroundings, and a tilt computed
          from it "wobbled" by ±3° - so no tilt is computed, only the height."""
        sel = (r > 0.3) & (r < 3.0)
        if sel.sum() < 300:
            return
        zz, ax, ay = z[sel], dx[sel], dy[sel]
        ci = np.floor(ax / 0.25).astype(np.int64) * 100000 + np.floor(ay / 0.25).astype(np.int64)
        o = np.lexsort((zz, ci))
        cs = ci[o]
        starts = np.flatnonzero(np.r_[True, cs[1:] != cs[:-1]])
        cnt = np.diff(np.r_[starts, len(cs)])
        good = cnt >= 12
        if good.sum() < 4:
            return
        lows = zz[o[starts[good] + (cnt[good] * 0.1).astype(int)]]
        if self.ground_z is not None:                       # top of a box etc. - areas far above the previous floor
            near = lows[np.abs(lows - self.ground_z) < 0.10]
            lows = near if len(near) >= 4 else lows
        g = float(np.median(lows))
        if self.ground_z is None or abs(g - self.ground_z) > 0.25:
            self.ground_z = g
        else:
            self.ground_z = 0.9 * self.ground_z + 0.1 * g

    def _mark_body(self, x, y, yaw):
        c, s = math.cos(yaw), math.sin(yaw)
        wx = x + c * FP_BOX[:, 0] - s * FP_BOX[:, 1]
        wy = y + s * FP_BOX[:, 0] + c * FP_BOX[:, 1]
        ix = ((wx - self.ox) / RES).astype(np.int32)
        iy = ((wy - self.oy) / RES).astype(np.int32)
        ok = (ix >= 0) & (ix < self.n) & (iy >= 0) & (iy < self.n)
        self.ev[ix[ok], iy[ok]] = 0.0
        self.known[ix[ok], iy[ok]] = True
        vx, vy = self.cell(x, y)
        self.visit[vx // self.VISIT, vy // self.VISIT] += 0.1
        if not self.trail or math.hypot(x - self.trail[-1][0], y - self.trail[-1][1]) > 0.1:
            self.trail = (self.trail + [(x, y)])[-3000:]

    def add_virtual(self, pts_world, now, ttl=40.0):
        """An obstacle the LiDAR does not see but that stops the robot (glass, low things): added for a while."""
        self.virtual = [v for v in self.virtual if v[2] > now] + [(float(a), float(b), now + ttl) for a, b in pts_world]

    def occupied(self):
        return self.ev >= self.OCC_T

    def zone_mask(self):
        """Cells inside the zones, or None."""
        if not self.zones or self.ox is None:
            return None
        at = (self.zone_key, self.ox, self.oy)
        if self.zone_at is None or self.zone_at[0] != at:
            m = np.zeros((self.n, self.n), np.uint8)
            for line, wide in self.zones:
                q = np.asarray(line, float)
                q = np.round(np.stack(((q[:, 1] - self.oy) / RES - .5, (q[:, 0] - self.ox) / RES - .5), 1)).astype(np.int32)      # (column, row)
                cv2.fillPoly(m, [q], 1)
                cv2.polylines(m, [q], True, 1, 2 * int(math.ceil(wide / RES)) + 1)
            self.zone_at = at, m > 0
        return self.zone_at[1]

    def blocked(self):
        """Obstacles and zones: for everything that plans a way or looks for room. The map itself stays as the LiDAR made it."""
        m = self.zone_mask()
        return self.occupied() if m is None else self.occupied() | m

    AIR_RISE = 1.2
    air, air_free = 0.0, None        # m more to keep from everything; (x, y, radius) where that does not hold: at the charger

    def thinner(self, dist, x0, y0, step=RES):
        """Distances to obstacles (cell 0, 0 begins at x0, y0) less the air he has to keep."""
        if not self.air:
            return dist
        air = np.float32(self.air)
        if self.air_free is not None:
            x, y, r = self.air_free
            i, j = np.ogrid[:dist.shape[0], :dist.shape[1]]
            far = np.hypot(x0 + (i + .5) * step - x, y0 + (j + .5) * step - y) - r
            air = air * np.clip(far / self.AIR_RISE, 0, 1).astype(np.float32)       # little by little: at a sharp edge he stood too close all at once, and could not move
        return dist - air

    # ---------------------------------------------------------------- local view
    def local(self, x, y, now, half=3.5, zones=True):
        ix, iy = self.cell(x, y)
        h = int(half / RES)
        i0, j0 = max(ix - h, 0), max(iy - h, 0)
        i1, j1 = min(ix + h, self.n), min(iy + h, self.n)
        occ = self.ev[i0:i1, j0:j1] >= self.OCC_T
        self.virtual = [v for v in self.virtual if v[2] > now]
        if self.virtual:
            occ = occ.copy()
            for vx, vy, *_ in self.virtual:
                a, b = int((vx - self.ox) / RES) - i0, int((vy - self.oy) / RES) - j0
                if 0 <= a < occ.shape[0] and 0 <= b < occ.shape[1]:
                    occ[a, b] = True
        m = self.zone_mask() if zones else None
        if m is not None:
            occ = occ | m[i0:i1, j0:j1]
        v = LocalView(self.ox + i0 * RES, self.oy + j0 * RES, occ, self.known[i0:i1, j0:j1].copy())
        v.dist, v.air = self.thinner(v.dist, v.ox, v.oy), self.air
        return v

    # ---------------------------------------------------------------- saving / picture
    fix = (0.0, 0.0, 0.0)      # MapLock: odometry -> map, kept with the map

    def save(self, path):
        if self.ox is None:
            return
        tmp = path + ".tmp.npz"
        np.savez_compressed(tmp, ev=self.ev.astype(np.float16), known=self.known, visit=self.visit.astype(np.float16),
                            meta=np.array([self.ox, self.oy, self.ground_z or 0.0, RES]),
                            src=np.array([str(self.src)]), fix=np.array(self.fix), trail=np.array(self.trail[-3000:], np.float32).reshape(-1, 2))
        os.replace(tmp, path)

    def load(self, path):
        z = np.load(path)
        if z["ev"].shape != self.ev.shape or abs(float(z["meta"][3]) - RES) > 1e-6:
            raise ValueError("map size does not match")
        self.ev = z["ev"].astype(np.float32)
        self.known = z["known"].astype(bool)
        self.visit = z["visit"].astype(np.float32)
        self.ox, self.oy = float(z["meta"][0]), float(z["meta"][1])
        self.ground_z = float(z["meta"][2]) or None
        self.src = str(z["src"][0])
        self.fix = tuple(float(v) for v in z["fix"]) if "fix" in z.files else (0.0, 0.0, 0.0)
        self.trail = [tuple(p) for p in z["trail"].tolist()]
        self.version += 1

    def match_score(self, pts, pose):
        """Does the loaded map fit this place? Share of the present obstacle points that fall on obstacles of the map."""
        if self.ground_z is None or pts is None or len(pts) < 200:
            return None
        a, b = self.ground_tilt
        h = pts[:, 2] - (self.ground_z + a * (pts[:, 0] - pose[0]) + b * (pts[:, 1] - pose[1]))
        d = np.hypot(pts[:, 0] - pose[0], pts[:, 1] - pose[1])
        p = pts[(h > OBS_MIN_H) & (h < OBS_MAX_H) & (d > 0.6) & (d < 4.0)]
        if len(p) < 100:
            return None
        occ = cv2.dilate(self.occupied().astype(np.uint8), np.ones((3, 3), np.uint8))
        ix = ((p[:, 0] - self.ox) / RES).astype(np.int32)
        iy = ((p[:, 1] - self.oy) / RES).astype(np.int32)
        ok = (ix >= 0) & (ix < self.n) & (iy >= 0) & (iy < self.n)
        if ok.sum() < 100:
            return 0.0
        return float(occ[ix[ok], iy[ok]].mean())

    def render(self, path=None, goal=None, max_px=900, charger=None):
        """PNG picture of the whole known map: free - grey, obstacle - white, where it walked - bluish, path, goal, robot."""
        if self.ox is None or not self.known.any():
            img = np.full((120, 240, 3), 30, np.uint8)
            cv2.putText(img, "map is empty", (40, 65), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (160, 160, 160), 1)
            return cv2.imencode(".png", img)[1].tobytes()
        ks = np.where(self.known.any(1))[0]
        js = np.where(self.known.any(0))[0]
        pad = 10
        i0, i1 = max(ks[0] - pad, 0), min(ks[-1] + pad + 1, self.n)
        j0, j1 = max(js[0] - pad, 0), min(js[-1] + pad + 1, self.n)
        kn = self.known[i0:i1, j0:j1]
        oc = self.ev[i0:i1, j0:j1] >= self.OCC_T
        vis = np.kron(self.visit, np.ones((self.VISIT, self.VISIT), np.float32))[i0:i1, j0:j1]
        img = np.zeros(kn.shape + (3,), np.uint8)
        img[:] = (38, 33, 30)                                      # BGR: unknown
        img[kn] = (78, 70, 64)                                     # free
        v = np.clip(vis / 3.0, 0, 1)[..., None] * kn[..., None]
        img = (img * (1 - 0.45 * v) + np.array([200, 120, 40]) * 0.45 * v).astype(np.uint8)
        img[oc] = (235, 235, 235)                                  # obstacle
        # picture: X to the right, Y up -> (row = -Y, column = X)
        img = np.ascontiguousarray(np.transpose(img, (1, 0, 2))[::-1])
        H, W = img.shape[:2]
        k = max(1, min(4, max_px // max(H, W)))
        img = cv2.resize(img, (W * k, H * k), interpolation=cv2.INTER_NEAREST)

        def P(x, y):
            return (int(((x - self.ox) / RES - i0) * k), int((H - ((y - self.oy) / RES - j0)) * k))
        if len(self.trail) > 1:
            cv2.polylines(img, [np.array([P(a, b) for a, b in self.trail[-1500:]], np.int32)], False, (200, 160, 60), 1)
        if path is not None and len(path) > 1:
            cv2.polylines(img, [np.array([P(a, b) for a, b in path], np.int32)], False, (238, 211, 34), 2)
        if charger is not None:                                        # charger: green box, line towards the tag
            x, y, a = charger
            c, s = math.cos(a), math.sin(a)
            box = np.array([P(x + c * u - s * v, y + s * u + c * v)
                            for u, v in ((-.4, -.25), (.4, -.25), (.4, .25), (-.4, .25))], np.int32)
            cv2.polylines(img, [box], True, (94, 197, 34), max(2, k))
            cv2.line(img, P(x, y), P(x + .4 * c, y + .4 * s), (94, 197, 34), max(2, k))
            cv2.putText(img, "charger", (int(box[:, 0].min()), max(12, int(box[:, 1].min()) - 5)),
                        cv2.FONT_HERSHEY_SIMPLEX, 0.45, (94, 197, 34), 1, cv2.LINE_AA)
        if goal is not None:
            cv2.circle(img, P(*goal), max(4, 2 * k), (94, 197, 34), -1)
        if self.pose is not None:
            x, y, yaw = self.pose
            c, s = math.cos(yaw), math.sin(yaw)
            poly = np.array([P(x + c * a - s * b, y + s * a + c * b) for a, b in FP_OUTLINE], np.int32)
            cv2.fillPoly(img, [poly], (0, 196, 245))
            cv2.line(img, P(x, y), P(x + 0.5 * c, y + 0.5 * s), (0, 0, 0), 2)
        return cv2.imencode(".png", img)[1].tobytes()


# =============================================================================
class MapLock:
    """Takes the drift out of the LiDAR odometry: on 2026-12-22 it turned 29 deg in 25 minutes, the walls smeared and
    closed the doorways. Every half second of walking the LiDAR picture is laid over a reference map that hardly moves
    and the difference is corrected in small steps. fix = (x, y, yaw): odometry -> map."""
    EVERY_S, HOLD_S = 0.5, 10.0
    MIN_PTS, GOOD, GAIN = 120, 0.45, 0.02
    FOLLOW = 0.02              # of the difference, every HOLD_S
    # While he turns the LiDAR picture runs ahead of him, and the map followed: on 2026-12-28 by 29 deg in one turn, his own heading
    # was right to 2 deg (seen against the code on the charger). So no comparing and no new walls for the reference then. And drift is
    # slow, 7 deg a minute was the most: a correction that wants more than SLACK at once and LEAK after that follows a wrong wall.
    TURNING, TURN_WAIT = 0.3, 0.4                  # rad/s over the last second; s after it
    SPIN = 0.6                                     # rad/s: so fast nothing is drawn. From 0.3 on he learned nothing in a third of all the time, not even that somebody left the doorway
    SLACK, LEAK = math.radians(5.0), math.radians(10.0) / 60
    # The place had no such limit: on 2026-12-28 he stood playing for five minutes and slid 1 m over the map, the walls "fitting" all the time
    SLACK_M, LEAK_M, LEAK_WAY = 0.20, 0.06 / 60, 0.05      # m at once; m a second; m for every metre walked
    STILL = 0.015              # rad/s, averaged over 1 s: the gyro of the standing robot shows 0.006, for a moment up to 0.03

    def __init__(self, grid, log=print):
        self.grid, self.log = grid, log
        self.quiet()
        self.reset()

    def reset(self):
        self.fix = (0.0, 0.0, 0.0)
        self.t = self.snap_t = -1e9
        self.old = self.ref = self.ref_known = None   # old: (map origin, closeness to a wall, known) around the robot
        self.seen, self.org = 0, None
        self.at = None
        self.score = None
        self.level = self.mine = 0.0                  # heading correction that is believed; the last one made here
        self.level_t = None
        self.raw_at = None
        self.slid, self.way, self.slid_t = (0.0, 0.0), 0.0, None      # shifts made here and not yet believed; metres since the last look
        self.said = 0.0                               # the drift rate stays: another map, but the same odometry

    def pose(self, p):
        if p is None:
            return None
        a, b, w = self.fix
        c, s = math.cos(w), math.sin(w)
        return (c * p[0] - s * p[1] + a, s * p[0] + c * p[1] + b, wrap(p[2] + w)) + tuple(p[3:])

    def quiet(self):
        """Forgets the drift rate: another odometry, another start."""
        self.last, self.second, self.stood, self.rate = None, collections.deque(), (0.0, 0.0), None
        self.turn_t = self.spin_t = -1e9                 # when he last turned / turned fast

    def stand(self, raw, vel, now):
        """Every step, before the picture is used. raw: odometry, vel: what the legs and the gyro say. The LiDAR odometry turns
        by itself, on 2026-12-23 steadily 7 deg a minute with the robot standing still. While it stands, all of that is
        drift and is taken out at once; the rate learned there is taken out while it walks as well."""
        last, self.last = self.last, (raw[2], now)
        if last is None or vel is None or not 0.0 < now - last[1] < 1.0:
            self.second.clear()
            return
        dt, d = now - last[1], wrap(raw[2] - last[0])
        q = self.second
        q.append((now, dt, d, abs(vel[2]), max(abs(vel[0]), abs(vel[1]))))
        while now - q[0][0] > 1.0:
            q.popleft()
        n, t = len(q), sum(k[1] for k in q)
        if t > 0.3 and abs(sum(k[2] for k in q)) / t > self.TURNING:
            self.turn_t = now
            if abs(sum(k[2] for k in q)) / t > self.SPIN:
                self.spin_t = now
        if (t > 0.9 and max(k[4] for k in q) < 0.03 and sum(k[3] for k in q) / n < self.STILL
                and abs(sum(k[2] for k in q)) / t < self.STILL):
            m = q[n // 2]                         # half a second ago: neither the end of the last step nor the start of the next
            t, turned = self.stood = self.stood[0] + m[1], self.stood[1] + m[2]    # many short stops add up
            if t > 5.0:
                self.rate = turned / t
            if t > 60.0:
                self.stood = 30.0, turned * 30.0 / t
        elif self.rate is None:
            return
        else:
            d = self.rate * dt
        x, y, _ = self.pose(raw[:3])                                    # the place stays, only the heading is put right
        w = wrap(self.fix[2] - d)
        c, s = math.cos(w), math.sin(w)
        self.fix = x - (c * raw[0] - s * raw[1]), y - (s * raw[0] + c * raw[1]), w

    def turning(self, now):
        """The LiDAR picture is crooked now: it says nothing about where he is."""
        return now - self.turn_t < self.TURN_WAIT

    def spinning(self, now):
        """So crooked that its walls must not go into the map. A map only just begun: better those than none."""
        return now - self.spin_t < self.TURN_WAIT and self.old is not None

    def points(self, pts):
        a, b, w = self.fix
        if (a, b, w) == (0.0, 0.0, 0.0):
            return pts
        c, s = math.cos(w), math.sin(w)
        out = np.array(pts, np.float32)
        out[:, 0], out[:, 1] = c * pts[:, 0] - s * pts[:, 1] + a, s * pts[:, 0] + c * pts[:, 1] + b
        return out

    def _snapshot(self, x, y):
        """Brings the reference up to date around the robot. A wall it already has moves only slowly (minutes), or the
        reference would drift along with the map; walls and ground it has never seen are taken at once."""
        g, h = self.grid, int(6.0 / RES)
        if self.ref is None or g.version < self.seen:                       # first time, or the map was cleared
            self.ref, self.ref_known = np.zeros((g.n, g.n), np.float32), np.zeros((g.n, g.n), bool)
        elif (g.ox, g.oy) != self.org:                                      # the map window moved
            sx, sy = int(round((g.ox - self.org[0]) / RES)), int(round((g.oy - self.org[1]) / RES))
            self.ref, self.ref_known = _shift(self.ref, sx, sy), _shift(self.ref_known, sx, sy)
        self.seen, self.org = g.version, (g.ox, g.oy)
        i, j = g.cell(x, y)
        i0, j0 = max(i - h, 0), max(j - h, 0)
        w = slice(i0, i + h), slice(j0, j + h)
        occ, known, ref = g.ev[w] >= g.OCC_T, g.known[w], self.ref[w]
        old = ref >= 0.5
        far = cv2.distanceTransform((~old).astype(np.uint8), cv2.DIST_L2, 5) * RES > 0.30 if old.any() else np.ones_like(old)
        ref += np.where(known, self.FOLLOW * (occ - ref), 0.0).astype(np.float32)
        ref[occ & far] = 1.0
        self.ref_known[w] |= known
        occ = ref >= 0.5
        if occ.sum() < 50:
            return None
        d = cv2.distanceTransform((~occ).astype(np.uint8), cv2.DIST_L2, 5).astype(np.float32) * RES
        return g.ox + i0 * RES, g.oy + j0 * RES, np.exp(-np.minimum(d / 0.07, 3.0) ** 2), self.ref_known[w].copy()

    def _believed(self, dw, now):
        """How much of a heading correction dw is allowed, 0-1. What others changed (stand, another map) counts as true."""
        w = self.fix[2]
        self.level += wrap(w - self.mine)
        self.mine = w
        off, t = wrap(w - self.level), self.LEAK * (now - self.level_t if self.level_t is not None else 0.0)
        self.level, self.level_t = wrap(self.level + max(-t, min(t, off))), now
        off = wrap(w - self.level)
        if abs(off + dw) <= max(self.SLACK, abs(off)):
            return 1.0
        return max(0.0, self.SLACK - math.copysign(off, off * dw)) / abs(dw)

    def _raw(self, x, y, yaw):
        """The odometry's own numbers for a corrected pose."""
        a, b, w = self.fix
        c, s = math.cos(w), math.sin(w)
        return c * (x - a) + s * (y - b), -s * (x - a) + c * (y - b), wrap(yaw - w)

    def _allowed(self, dx, dy, now):
        """The part of a shift (dx, dy) that may be made: drift is slow, a wall he slides along is not."""
        free = self.LEAK_M * (now - self.slid_t if self.slid_t is not None else 0.0) + self.LEAK_WAY * self.way
        self.slid_t, self.way = now, 0.0
        n = math.hypot(*self.slid)
        keep = max(0.0, n - free) / n if n > 0 else 0.0
        a, b = self.slid[0] * keep, self.slid[1] * keep
        u, v = a + dx, b + dy
        n, top = math.hypot(u, v), max(self.SLACK_M, math.hypot(a, b))
        if n > top:
            u, v = u * top / n, v * top / n
        self.slid = u, v
        return u - a, v - b

    def update(self, pts, pose, now, hold=False):
        """pts, pose already corrected. Changes fix; the caller applies it from the next picture on."""
        g = self.grid
        if g.ground_z is None or g.ox is None:
            return
        x, y, yaw = pose[:3]
        if self.turning(now) and self.old is not None:
            return
        if now - self.snap_t > self.HOLD_S:
            self.old, self.snap_t = self._snapshot(x, y), now
        if hold or self.old is None or now - self.t < self.EVERY_S:
            return
        if self.at is not None and math.hypot(x - self.at[0], y - self.at[1]) < 0.05 and abs(wrap(yaw - self.at[2])) < 0.03:
            return                             # tried 2026-12-28: odometry steps only. The heading then stayed behind the drift, he got lost in turns
        self.t, self.at = now, (x, y, yaw)
        raw = self._raw(x, y, yaw)             # metres really walked, not those of the corrections
        if self.raw_at is not None:
            self.way += min(math.hypot(raw[0] - self.raw_at[0], raw[1] - self.raw_at[1]), 1.0)
        self.raw_at = raw
        h, r = pts[:, 2] - g.ground_z, np.hypot(pts[:, 0] - x, pts[:, 1] - y)
        p = pts[(h > 0.15) & (h < OBS_MAX_H) & (r > 0.5) & (r < 4.5), :2]
        if len(p) < self.MIN_PTS:
            return
        if len(p) > 350:
            p = p[np.random.choice(len(p), 350, replace=False)]
        ox, oy, near, known = self.old
        q = (p - (x, y)).astype(np.float32)

        def score(ws, ds):
            c, s = np.cos(ws)[:, None], np.sin(ws)[:, None]
            px, py = x + c * q[:, 0] - s * q[:, 1], y + s * q[:, 0] + c * q[:, 1]          # (W, N)
            out = np.zeros((len(ws), len(ds), len(ds)), np.float32)
            for a, dx in enumerate(ds):
                i = np.clip(((px + dx - ox) / RES).astype(int), 0, near.shape[0] - 1)
                for b, dy in enumerate(ds):
                    j = np.clip(((py + dy - oy) / RES).astype(int), 0, near.shape[1] - 1)
                    out[:, a, b] = near[i, j].mean(1)
            return out
        i = np.clip(((p[:, 0] - ox) / RES).astype(int), 0, near.shape[0] - 1)
        j = np.clip(((p[:, 1] - oy) / RES).astype(int), 0, near.shape[1] - 1)
        if known[i, j].mean() < 0.6:                                 # mostly new ground: nothing to compare with
            return
        ws, ds = np.radians(np.arange(-3, 3.1, 0.75)), np.arange(-0.10, 0.11, 0.05)
        S = score(ws, ds)
        base = float(S[len(ws) // 2, 2, 2])
        k = np.unravel_index(int(S.argmax()), S.shape)
        w0, x0, y0 = ws[k[0]], ds[k[1]], ds[k[2]]
        ws2, ds2 = w0 + np.radians((-0.4, -0.2, 0.0, 0.2, 0.4)), np.array((-0.025, 0.0, 0.025))
        best = (float(S[k]), w0, x0, y0)
        c, s = np.cos(ws2)[:, None], np.sin(ws2)[:, None]
        px, py = x + c * q[:, 0] - s * q[:, 1], y + s * q[:, 0] + c * q[:, 1]
        for dx in ds2 + x0:
            i = np.clip(((px + dx - ox) / RES).astype(int), 0, near.shape[0] - 1)
            for dy in ds2 + y0:
                v = near[i, np.clip(((py + dy - oy) / RES).astype(int), 0, near.shape[1] - 1)].mean(1)
                m = int(v.argmax())
                if v[m] > best[0]:
                    best = (float(v[m]), ws2[m], dx, dy)
        self.score = round(best[0], 2)
        if best[0] < self.GOOD or best[0] < base + self.GAIN:
            return
        k = self._believed(0.5 * best[1], now)
        dw = 0.5 * best[1] * k
        dx, dy = self._allowed(0.5 * best[2] * k, 0.5 * best[3] * k, now)
        c, s = math.cos(dw), math.sin(dw)                               # turn about the robot, then shift
        a, b, w = self.fix
        self.fix = (x + dx + c * (a - x) - s * (b - y), y + dy + s * (a - x) + c * (b - y), wrap(w + dw))
        self.mine = self.fix[2]
        if abs(wrap(self.fix[2] - self.said)) > math.radians(5):
            self.said = self.fix[2]
            self.log("Map: %.0f deg of drift taken out so far" % math.degrees(self.fix[2]))


# =============================================================================
class LocalView:
    """Cut-out of the map around the robot + distance to obstacles (for planning)."""
    air = 0.0                    # already taken off the distances

    def __init__(self, ox, oy, occ, known):
        self.ox, self.oy, self.occ, self.known = ox, oy, occ, known
        self.n0, self.n1 = occ.shape
        if occ.any():
            self.dist = cv2.distanceTransform((~occ).astype(np.uint8), cv2.DIST_L2, 5).astype(np.float32) * RES
        else:
            self.dist = np.full(occ.shape, 10.0, np.float32)

    def idx(self, wx, wy):
        ix = np.floor((wx - self.ox) / RES).astype(np.int32)
        iy = np.floor((wy - self.oy) / RES).astype(np.int32)
        inside = (ix >= 0) & (ix < self.n0) & (iy >= 0) & (iy < self.n1)
        return np.clip(ix, 0, self.n0 - 1), np.clip(iy, 0, self.n1 - 1), inside

    def dist_at(self, wx, wy):
        ix, iy, inside = self.idx(wx, wy)
        return np.where(inside, self.dist[ix, iy], 10.0)

    def known_at(self, wx, wy):
        ix, iy, inside = self.idx(wx, wy)
        return np.where(inside, self.known[ix, iy], False)

    def ray(self, x, y, angles, max_r=4.0, step=0.025):
        """Distance from the centre to the first obstacle cell for every angle."""
        rs = np.arange(step, max_r + 1e-6, step, dtype=np.float32)
        wx = x + np.cos(angles)[:, None] * rs[None]
        wy = y + np.sin(angles)[:, None] * rs[None]
        ix, iy, inside = self.idx(wx, wy)
        hit = inside & self.occ[ix, iy]
        first = np.where(hit.any(1), hit.argmax(1), len(rs) - 1)
        return rs[first]


def footprint_collides(view, xs, ys, ths, margin, pts=FP_PTS, unknown_blocks=False):
    """xs/ys/ths (...,) poses -> (...) bool: does the body touch an obstacle (within margin)?
    Body points that are already too close to an obstacle count only when they get even CLOSER (so it can get out)."""
    c, s = np.cos(ths)[..., None], np.sin(ths)[..., None]
    wx = xs[..., None] + c * pts[:, 0] - s * pts[:, 1]
    wy = ys[..., None] + s * pts[:, 0] + c * pts[:, 1]
    d = view.dist_at(wx, wy)
    thr = margin + RES / 2
    bad = d < thr
    if unknown_blocks:
        bad |= ~view.known_at(wx, wy)
    return bad, d


# =============================================================================
class GridWanderer:
    DT = 0.2
    ACCEL = 0.6
    MARGIN = 0.03        # least margin from the body to an obstacle when planning
    TURN_FREE = 1.0      # s
    GOAL_MIN, GOAL_MAX = 1.2, 3.2
    REV_V = 0.12
    MIN_V, MIN_W = 0.18, 0.45     # the Go2 stands still on anything weaker (0.28 rad/s: 20 s without turning, -0.15 m/s: 22 s)

    def __init__(self, grid):
        self.grid = grid
        self.msg = ""
        self.crumbs = []          # [(x, y, yaw)] where it walked, to back out the same way
        self.reset()

    def reset(self):
        self.esc = None           # getting out of a tight place
        self.felt, self.no_way = None, {}      # [x, y, yaw, since, last, way] of the current push; way -> until
        self.sent = (0.0, 0.0, 0.0)
        self.been = []            # [(t, x, y, yaw)] last seconds
        self.still_t = 0.0
        self.goal = None
        self.fixed = None         # goal given from outside (homing.py) instead of a random one
        self.goal_t = 0.0
        self.field = None         # way left to the goal (navigation function), in the local view
        self.field_view = None
        self.field_t = 0.0
        self.path = []
        self.last_w = 0.0
        self.spin_dir = 0
        self.spin_until = 0.0
        self.stuck_acc = 0.0
        self.turn_acc = 0.0       # s: turning was asked for, but it does not turn
        self.no_turn = (0, 0.0)   # (direction, until)
        self.free_t = 0.0
        self.last_v = 0.0
        self.last_t = None
        self.arc = []
        self.rev_t = 0.0
        self.fail_goals = []
        self.no_goal_t = 0.0
        self.backing = False
        self._turn_chk_t = 0.0

    # ---------------------------------------------------------------- navigation function
    @staticmethod
    def _costs(view):
        d = view.dist
        trav = d >= R_PASS
        pen = np.clip((R_PREF - d) / (R_PREF - R_PASS), 0.0, 1.0) ** 2
        cost = 1.0 + 4.0 * pen + 0.5 * (~view.known)
        return trav, cost.astype(np.float32)

    @staticmethod
    def _dijkstra(trav, cost, src_cells):
        n0, n1 = trav.shape
        idx = np.arange(n0 * n1).reshape(n0, n1)
        rows, cols, ws = [], [], []
        for di, dj, L in ((1, 0, 1.0), (0, 1, 1.0), (1, 1, 1.4142), (1, -1, 1.4142)):
            a0, a1 = max(0, -di), n0 - max(0, di)
            b0, b1 = max(0, -dj), n1 - max(0, dj)
            ta, tb = trav[a0:a1, b0:b1], trav[a0 + di:a1 + di, b0 + dj:b1 + dj]
            ok = ta & tb
            rows.append(idx[a0:a1, b0:b1][ok])
            cols.append(idx[a0 + di:a1 + di, b0 + dj:b1 + dj][ok])
            ws.append((L * RES * 0.5 * (cost[a0:a1, b0:b1] + cost[a0 + di:a1 + di, b0 + dj:b1 + dj]))[ok])
        G = coo_matrix((np.concatenate(ws), (np.concatenate(rows), np.concatenate(cols))), shape=(n0 * n1, n0 * n1)).tocsr()
        D = dijkstra(G, directed=False, indices=[i * n1 + j for i, j in src_cells], min_only=True) \
            if _DIJ_MIN_ONLY else dijkstra(G, directed=False, indices=[i * n1 + j for i, j in src_cells]).min(0)
        return D.reshape(n0, n1).astype(np.float32)

    def _robot_trav(self, view, trav, x, y, yaw):
        """The cells the robot stands on are always passable (so it finds a way out even from a narrow place)."""
        c, s = math.cos(yaw), math.sin(yaw)
        ix, iy, ins = view.idx(x + c * FP_PTS[:, 0] - s * FP_PTS[:, 1], y + s * FP_PTS[:, 0] + c * FP_PTS[:, 1])
        trav = trav.copy()
        trav[ix[ins], iy[ins]] = True
        rx, ry, _ = view.idx(np.array([x]), np.array([y]))
        trav[rx[0], ry[0]] = True
        return trav, (int(rx[0]), int(ry[0]))

    def _pick_goal(self, view, x, y, yaw, now):
        trav, cost = self._costs(view)
        trav, rc = self._robot_trav(view, trav, x, y, yaw)
        D = self._dijkstra(trav, cost, [rc])
        st = 3
        sl = (slice(st // 2, None, st), slice(st // 2, None, st))
        ii, jj = np.meshgrid(np.arange(view.n0)[sl[0]], np.arange(view.n1)[sl[1]], indexing="ij")
        wx = view.ox + (ii + 0.5) * RES
        wy = view.oy + (jj + 0.5) * RES
        e = np.hypot(wx - x, wy - y)
        dd, kn, Dg = view.dist[sl], view.known[sl], D[sl]
        g = self.grid
        vi = g.visit[np.clip(((wx - g.ox) / RES).astype(int) // g.VISIT, 0, g.visit.shape[0] - 1),
                     np.clip(((wy - g.oy) / RES).astype(int) // g.VISIT, 0, g.visit.shape[1] - 1)]
        # Narrow pockets (dead ends) can be goals too - the robot goes in, then backs out smoothly (see _backout)
        for need, lo in ((R_PASS + 0.05, self.GOAL_MIN), (R_PASS + 0.05, 0.7), (R_PASS + 0.03, 0.5)):
            cand = (dd >= need) & kn & np.isfinite(Dg) & (e >= lo) & (e <= self.GOAL_MAX) & (Dg < 3.0 * e + 1.0)
            for fx, fy in self.fail_goals:
                cand &= np.hypot(wx - fx, wy - fy) > 0.8
            if cand.any():
                break
        else:
            return False
        fwd = np.cos(np.arctan2(wy - y, wx - x) - yaw)
        score = (1.0 * np.exp(-vi / 2.0) + 0.35 * fwd + 0.3 * np.minimum(dd, 1.2) / 1.2 + 0.3 * e / self.GOAL_MAX
                 + 0.6 * np.random.random(dd.shape))
        score[~cand] = -1e9
        k = np.unravel_index(int(np.argmax(score)), score.shape)
        self.goal = (float(wx[k]), float(wy[k]))
        self.goal_t = now
        self.field = None
        return True

    def _update_field(self, view, x, y, yaw, now):
        gx, gy = self.goal
        trav, cost = self._costs(view)
        trav, _ = self._robot_trav(view, trav, x, y, yaw)
        gi, gj, ins = view.idx(np.array([gx]), np.array([gy]))
        if not ins[0]:
            return False
        trav[gi[0], gj[0]] = True
        self.field = self._dijkstra(trav, cost, [(int(gi[0]), int(gj[0]))])
        self.field_view = view
        self.field_t = now
        return True

    def _path(self, view, x, y, n=160):
        """From the robot to the goal: steepest descent of the navigation function."""
        F = self.field
        ix, iy, ins = view.idx(np.array([x]), np.array([y]))
        if not ins[0] or not np.isfinite(F[ix[0], iy[0]]):
            return []
        i, j = int(ix[0]), int(iy[0])
        out = [(x, y)]
        for _ in range(n):
            best, bi, bj = F[i, j], i, j
            for di in (-1, 0, 1):
                for dj in (-1, 0, 1):
                    a, b = i + di, j + dj
                    if 0 <= a < view.n0 and 0 <= b < view.n1 and F[a, b] < best:
                        best, bi, bj = F[a, b], a, b
            if (bi, bj) == (i, j):
                break
            i, j = bi, bj
            out.append((view.ox + (i + 0.5) * RES, view.oy + (j + 0.5) * RES))
        return out

    # ---------------------------------------------------------------- main step
    # ------------------------------------------------------------------ getting out of tight places
    SLIDE_V, BACK_V = 0.25, 0.22
    STILL_S, CIRCLES_S = 1.5, 14.0

    TRY_S, SKIP_S = 2.5, 20.0          # a push that moves nothing this long without a break is left out for that long
    PUSH_V, PUSH_W = 0.2, 0.45         # weaker ones prove nothing: the Go2 itself ignores them (dead band)
    WAYS = ((0.0, 0.25, 0.0), (0.0, -0.25, 0.0), (-0.22, 0.0, 0.0), (0.22, 0.0, 0.0), (0.0, 0.0, 0.5), (0.0, 0.0, -0.5),
            (-0.22, 0.12, 0.0), (-0.22, -0.12, 0.0), (0.22, 0.12, 0.0), (0.22, -0.12, 0.0))

    def step(self, view, pose, speed, now, vel=None):
        """_walk(), but it notices when a command does nothing. Something thin right beside the body (a chair leg) is not
        on the map: whatever lies under the robot's own outline is wiped there. So it feels it instead."""
        out = self._walk(view, pose, speed, now, vel)
        x, y, yaw = pose[:3]
        way = lambda c: tuple(int(abs(v) > lim) * (1 if v > 0 else -1) for v, lim in zip(c, (0.05, 0.05, 0.1)))
        self.no_way = {k: t for k, t in self.no_way.items() if t > now}
        s = self.sent                                                   # what really went out last time, after the safety check
        k = way(s) if max(abs(s[0]), abs(s[1])) >= self.PUSH_V or abs(s[2]) >= self.PUSH_W else None
        f = self.felt
        if (f is None or k is None or k != f[5] or now - f[4] > 0.5 or math.hypot(x - f[0], y - f[1]) > 0.05
                or abs(wrap(yaw - f[2])) > 0.10):
            self.felt = [x, y, yaw, now, now, k]
        else:
            f[4] = now
            if now - f[3] > self.TRY_S:
                self.no_way[k], self.felt = now + self.SKIP_S, None
        k = way(out)
        if any(k) and k in self.no_way:
            for cmd in self.WAYS:
                if way(cmd) not in self.no_way and all(abs(a - b) < 1e-6 for a, b in zip(check_cmd(view, pose, cmd)[0], cmd)):
                    out = cmd
                    self.msg = "it does not move - trying another way"
                    self.last_v, self.last_w = out[0], out[2]
                    break
        self.sent = out                                                 # wander.py corrects it if the safety check changed it
        return out

    def _walk(self, view, pose, speed, now, vel=None):
        """The planner, plus a way out when it is stuck: slide off the wall, then back out the way it came in.
        (Corridor of 75 cm: too narrow to turn round, and beside a wall every arc touches it.)"""
        x, y, yaw = pose[:3]
        if self.last_t is None or now - self.last_t > 1.0:              # just started, or it paused
            self.still_t, self.been = now, []
        if not self.crumbs or math.hypot(x - self.crumbs[-1][0], y - self.crumbs[-1][1]) > 0.08:
            if self.crumbs and math.hypot(x - self.crumbs[-1][0], y - self.crumbs[-1][1]) > 0.8:
                self.crumbs = []                                    # carried, or the odometry jumped
            if self.esc is None:
                self.crumbs = (self.crumbs + [(x, y, yaw)])[-400:]
        self.been = [q for q in self.been if now - q[0] < self.CIRCLES_S] + [(now, x, y, yaw)]
        if self.esc is not None:
            out = self._escape(view, pose, now, vel)
            if out is not None:
                self.last_v, self.last_w, self.last_t = out[0], out[2], now
                return out
        out = self._plan(view, pose, speed, now, vel)
        if any(out):
            self.still_t = now
        if out[0] > 0.1 and view.dist_at(np.array(x), np.array(y)) < 0.36:      # narrow: slower, and in the middle
            out = (max(self.MIN_V, min(out[0], 0.22)), 0.0, out[2])
            side = self._slide_way(view, pose)
            if side and all(abs(a - b) < 1e-6 for a, b in zip(check_cmd(view, pose, (out[0], side * 0.12, out[2]))[0], (out[0], side * 0.12, out[2]))):
                out = (out[0], side * 0.12, out[2])
        q = self.been
        room = float(view.dist_at(np.array(x), np.array(y)))
        circles = (len(q) > 60 and now - q[0][0] > self.CIRCLES_S - 1.0 and room < R_TURN + 0.05
                   and max(math.hypot(p[1] - x, p[2] - y) for p in q) < 0.6)
        if now - self.still_t > self.STILL_S or circles:
            self.still_t, self.been = now, []
            self.esc = dict(kind="slide", t=now, start=(x, y), moved=now, last=(x, y), slides=0, n=len(self.crumbs))
            self.goal = None
            out = self._escape(view, pose, now, vel) or (0.0, 0.0, 0.0)
        return out

    def _slide_way(self, view, pose):
        """Side (+1 left, -1 right) with clearly more room beside the body, 0 if it is in the middle."""
        c, s = math.cos(pose[2]), math.sin(pose[2])
        gap = []
        for side in (1, -1):
            for d in np.arange(0.03, 0.31, 0.03):
                l = side * (HALF_W + d)
                bx = np.arange(-0.36, 0.33, 0.06)
                if view.dist_at(pose[0] + c * bx - s * l, pose[1] + s * bx + c * l).min() < RES * 0.75:
                    break
            gap.append(d)
        return 0 if abs(gap[0] - gap[1]) < 0.07 else 1 if gap[0] > gap[1] else -1

    def _escape(self, view, pose, now, vel):
        """-> command, or None when it is out."""
        e, (x, y, yaw) = self.esc, pose[:3]
        if math.hypot(x - e["last"][0], y - e["last"][1]) > 0.04:
            e["last"], e["moved"] = (x, y), now
        room = float(view.dist_at(np.array(x), np.array(y)))
        done = math.hypot(x - e["start"][0], y - e["start"][1])
        if now - e["t"] > 45.0 or (room >= R_TURN + 0.07 and (done > 0.25 or e["kind"] == "slide")):
            self.esc, self.been, self.field = None, [], None
            return None
        side = self._slide_way(view, pose)
        if e["kind"] == "slide":
            cmd = (0.0, side * self.SLIDE_V, 0.0)
            if side and e["slides"] < 25 and any(check_cmd(view, pose, cmd)[0]):
                e["slides"] += 1
                self.msg = "too close to the wall - moving over"
                return cmd
            e["kind"], e["moved"] = "back", now
        if now - e["moved"] > 3.0:                              # does not get out that way: the other way for a while
            e["kind"], e["moved"], e["slides"] = ("ahead" if e["kind"] == "back" else "slide"), now, 0
        sign = 1.0 if e["kind"] == "ahead" else -1.0
        turn = 0.0
        if sign < 0:                                                   # back along its own footsteps
            while len(self.crumbs) > 1 and ((self.crumbs[-1][0] - x) * math.cos(yaw) + (self.crumbs[-1][1] - y) * math.sin(yaw) > -0.30):
                if math.hypot(self.crumbs[-1][0] - x, self.crumbs[-1][1] - y) > 1.2:
                    break
                self.crumbs.pop()
            if self.crumbs:
                bx, by, ba = self.crumbs[-1]
                if math.hypot(bx - x, by - y) < 1.2:
                    along = wrap(math.atan2(y - by, x - bx) - yaw)       # nose away from where it has to go
                    turn = 0.6 * along + 0.4 * wrap(ba - yaw) if abs(wrap(ba - yaw)) < 1.0 else along
        v = sign * self.BACK_V
        for w in (float(np.clip(1.2 * turn, -0.4, 0.4)), 0.0, 0.25, -0.25):
            for vy in (side * 0.12, 0.0, 0.12, -0.12):
                got = check_cmd(view, pose, (v, vy, w))[0]
                if abs(got[0]) > 0.9 * self.BACK_V:
                    self.msg = "no room to turn - " + ("backing out" if sign < 0 else "going on")
                    return v, vy, w
        self.msg = "stuck - trying every way out"
        for cmd in ((0.0, 0.25, 0.0), (0.0, -0.25, 0.0), (0.0, 0.0, 0.5), (0.0, 0.0, -0.5)):
            if all(abs(a - b) < 1e-6 for a, b in zip(check_cmd(view, pose, cmd)[0], cmd)):
                return cmd
        return 0.0, 0.0, 0.0

    def _plan(self, view, pose, speed, now, vel=None):
        x, y, yaw = pose[0], pose[1], pose[2]
        dt = 0.1 if self.last_t is None else min(max(now - self.last_t, 0.0), 0.5)
        self.last_t = now

        # stuck: told to go forward, the robot does not move (an obstacle the LiDAR does not see) -> put a temporary obstacle ahead
        if vel is not None and self.last_v > 0.05 and abs(vel[0]) < 0.03:
            self.stuck_acc += dt
        else:
            self.stuck_acc = max(0.0, self.stuck_acc - dt)
        if self.stuck_acc > 2.0:
            self.stuck_acc = 0.0
            c, s = math.cos(yaw), math.sin(yaw)
            vp = [(x + c * a - s * b, y + s * a + c * b) for a in (0.38, 0.42) for b in np.arange(-0.15, 0.16, 0.05)]
            self.grid.add_virtual(vp, now)
            if self.goal is not None:
                self.fail_goals = (self.fail_goals + [self.goal])[-5:]
            self.goal = None
            self.msg = "unseen obstacle ahead - taking another way"

        # the same for turning on the spot (the safety check may have cut it): try something else for a while
        if vel is not None and abs(self.last_v) < 0.02 and abs(self.last_w) > 0.05 and abs(vel[2]) < 0.08:
            self.turn_acc += dt
        else:
            self.turn_acc = 0.0
        if self.turn_acc > 1.5:
            self.turn_acc, self.spin_until = 0.0, 0.0
            self.no_turn = (int(np.sign(self.last_w)), now + 4.0)

        # goal
        if self.fixed is not None:
            if self.goal is None or math.hypot(self.goal[0] - self.fixed[0], self.goal[1] - self.fixed[1]) > 0.3:
                self.goal, self.goal_t, self.field = self.fixed, now, None
        elif self.goal is not None:
            # close to the goal (path < 0.9 m) the next one is chosen - the robot goes on smoothly without stopping
            if self._here(view, x, y) < 0.9 or now - self.goal_t > 30.0:
                self.goal = None
        if self.goal is None and self.fixed is None:
            if now - self.no_goal_t > 1.0 or self.no_goal_t == 0.0:
                if not self._pick_goal(view, x, y, yaw, now):
                    self.no_goal_t = now
        if self.goal is not None and (self.field is None or now - self.field_t > 0.5):
            if not self._update_field(view, x, y, yaw, now):
                self.goal = None
        F = self.field if self.goal is not None else None
        if F is not None and self.field_view is not view:
            # the field was computed in an older view - coordinates have not shifted (same map), only match the indices
            fv = self.field_view
            di, dj = int(round((fv.ox - view.ox) / RES)), int(round((fv.oy - view.oy) / RES))
            F = _shift_into(F, di, dj, view.occ.shape)
        if F is not None:
            self.path = self._path(view, x, y) if F is self.field else self._path_on(F, view, x, y)
            ix, iy, ins = view.idx(np.array([x]), np.array([y]))
            here = float(F[ix[0], iy[0]]) if ins[0] else np.inf
            if not np.isfinite(here):
                self.fail_goals = (self.fail_goals + [self.goal])[-5:]
                self.goal, F = None, None
        else:
            self.path = []

        # --- DWA candidates
        wz_max = 0.5 + 0.7 * speed
        vs = speed * np.array([0.0, 0.25, 0.5, 0.75, 1.0], np.float32)
        ws = np.linspace(-wz_max, wz_max, 13).astype(np.float32)
        V, W = [a.ravel() for a in np.meshgrid(vs, ws)]
        rv, rw = np.meshgrid(np.array([-0.08, -0.18, -0.22], np.float32), np.linspace(-0.6, 0.6, 7).astype(np.float32))
        V = np.concatenate([V, rv.ravel()])
        W = np.concatenate([W, rw.ravel()])
        horizon = max(2.0, 1.2 / max(speed, 0.1))
        T = int(round(horizon / self.DT))
        t = np.arange(1, T + 1, dtype=np.float32) * self.DT
        th = W[:, None] * t[None]
        small = np.abs(W) < 1e-3
        Ws = np.where(small, 1.0, W)[:, None]
        bx = np.where(small[:, None], V[:, None] * t[None], V[:, None] / Ws * np.sin(th))
        by = np.where(small[:, None], 0.0, V[:, None] / Ws * (1.0 - np.cos(th)))
        c, s = math.cos(yaw), math.sin(yaw)
        X, Y, TH = x + c * bx - s * by, y + s * bx + c * by, yaw + th

        bad, d = footprint_collides(view, X, Y, TH, self.MARGIN, pts=FP_PLAN)
        # body points that are too close right now: only getting even closer is forbidden
        _, d0 = footprint_collides(view, np.array(x), np.array(y), np.array(yaw), self.MARGIN, pts=FP_PLAN)
        bad &= (d0 >= self.MARGIN + RES / 2)[None, None, :] | (d < d0[None, None, :] - 0.01)
        rev = V < 0
        if rev.any():                     # backwards: the LiDAR does not see behind - only known places (seen/walked)
            ub, _ = footprint_collides(view, X[rev], Y[rev], TH[rev], self.MARGIN, pts=FP_PLAN, unknown_blocks=True)
            bad[rev] |= ub & ~(d0 < self.MARGIN + RES / 2)[None, None, :]
        coll = bad.any(-1)                                                    # (C,T)
        first = np.where(coll.any(1), coll.argmax(1), T)
        ttc = np.where(first < T, first * self.DT, np.inf)
        mask = np.arange(T)[None] < first[:, None]
        dmin = np.where(mask, d.min(-1), 9.0).min(1)
        travel = np.abs(V) * np.minimum(ttc, horizon)
        brake = V * V / (2 * self.ACCEL) + 0.1
        fwd = V > 0.02
        ok = np.where(fwd, (ttc == np.inf) | (travel >= brake + 0.1),
                      np.where(rev, ttc == np.inf, ttc >= self.TURN_FREE))
        ok &= ~((np.abs(V) < min(self.MIN_V, 0.9 * speed)) & (np.abs(W) < self.MIN_W))
        if now < self.no_turn[1]:
            ok &= ~((np.abs(V) < 0.02) & (np.sign(W) == self.no_turn[0]))
        if self.spin_dir and now < self.spin_until:
            same = ok & ((V > 0.02) | (np.sign(W) == self.spin_dir) | rev)
            if same.any():
                ok = same

        # --- score: mostly by the state after 1 s (scoring by the end of a long arc sent the robot into
        #     big circles away from the goal and made turning on the spot needlessly slow)
        ar = np.arange(len(V))
        last = np.minimum(first, T) - 1
        k1 = np.minimum(int(round(1.0 / self.DT)) - 1, last)

        def at(k):
            kk = np.maximum(k, 0)
            return (np.where(k < 0, x, X[ar, kk]), np.where(k < 0, y, Y[ar, kk]), np.where(k < 0, yaw, TH[ar, kk]))
        ex, ey, eth = at(last)
        x1, y1, th1 = at(k1)
        back = False
        if F is not None:
            def Fat(px, py):
                ix, iy, ins = view.idx(px, py)
                Fv = np.where(ins, F[ix, iy], np.inf)
                return np.where(np.isfinite(Fv), Fv, here + 1.0)
            prog1 = np.clip((here - Fat(x1, y1)) / max(speed * 1.0, 0.1), -1.0, 1.0)
            progH = np.clip((here - Fat(ex, ey)) / max(speed * horizon, 0.1), -1.0, 1.0)
            prog = 0.65 * prog1 + 0.35 * progH
            la = self._lookahead(0.8)
            face = th1 + np.where(rev, math.pi, 0.0)            # when reversing it "looks" backwards
            hd = np.abs(_wrap_arr(np.arctan2(la[1] - y1, la[0] - x1) - face))
            head = 1.0 - hd / math.pi
            back = self._backout(view, x, y, yaw, la, now)
            self.msg = "going to the goal ({:.1f} m)".format(here)
        else:
            prog = np.zeros(len(V), np.float32)
            # no goal: turn one way on the spot to look around
            head = np.where(np.abs(V) < 0.02, (np.sign(W) == (self.spin_dir or 1)) * 1.0, 0.0)
            self.msg = "exploring - looking for a goal"
        if back:
            # out of a dead end: no room for a full turn, the goal is behind -> reverse smoothly to where it can turn
            # if it can turn in a forward arc that is better; reversing is chosen only when forward is impossible or bad
            ok &= rev | (V > 0.02)
            rev_pen = np.where(rev, 0.35, 0.0)
        else:
            rev_pen = np.where(rev, 1.5, 0.0)
            prog = np.where(rev, np.minimum(prog, 0.0), prog)   # normally reversing does not count as "progress"
            head = np.where(rev, 0.0, head)
        flip = (np.abs(W) > 0.3) & (abs(self.last_w) > 0.3) & (np.sign(W) != np.sign(self.last_w))
        score = (1.2 * prog + 0.5 * head + 0.3 * np.minimum(dmin, 0.4) / 0.4
                 + 0.1 * np.abs(V) / max(speed, 0.1) - 0.05 * np.abs(W) / wz_max - 0.4 * flip - rev_pen)
        score[~ok] = -1e9
        if not ok.any() and now - self.free_t > 2.0:
            # tight place (doorway): nothing is free for the whole look-ahead. Creep the way that stays free longest;
            # check_cmd still stops it before it touches anything.
            slow = (np.abs(V) <= 0.26) & ((np.abs(V) >= self.MIN_V) | (np.abs(W) >= self.MIN_W)) & (ttc >= 1.0)
            if slow.any():
                ok = slow
                score = np.where(slow, np.minimum(ttc, horizon) + 0.5 * prog + np.minimum(dmin, 0.2) - 0.2 * rev, -1e9)
        elif ok.any():
            self.free_t = now
        if not ok.any():
            self.msg = "stuck - no way out (use the remote)"
            self.last_v, self.arc = 0.0, []
            return 0.0, 0.0, 0.0
        i = int(np.argmax(score))
        if abs(V[i]) < 0.02 and abs(W[i]) > 0.05 and F is not None and float(d0.min()) > 0.15:
            # (not close to a wall: the robot keeps turning for ~0.3 s after the command, the rear knees hit the wall)
            # turning on the spot: slowing down in proportion drags it out - the fastest turn allowed, but without overshooting
            err = abs(wrap(math.atan2(la[1] - y, la[0] - x) - yaw))
            cap = min(max(1.0 * err, 0.5), 0.8)   # ~0.3 s delay: turning too fast overshoots the goal
            alt = ok & (np.abs(V) < 0.02) & (np.sign(W) == np.sign(W[i])) & (np.abs(W) <= cap + 1e-3)
            if alt.any():
                i = int(np.argmax(np.where(alt, np.abs(W), -1.0)))
        v, w = float(V[i]), float(W[i])
        if v < 0:
            self.msg = "dead end - backing out to where I can turn" if back else "no room to turn - backing up a little"
        if abs(v) < 0.02 and abs(w) > 0.05:
            if np.sign(w) != self.spin_dir:
                self.spin_dir = int(np.sign(w))
            self.spin_until = now + 3.0
            if F is not None:
                self.msg = "turning to the goal"
        self.last_w, self.last_v = w, v
        self.arc = [(float(a), float(b)) for a, b in zip(X[i, :max(last[i], 0) + 1:2], Y[i, :max(last[i], 0) + 1:2])]
        return v, 0.0, w

    def _turn_free(self, view, x, y, yaw, direction, angle):
        """Can it turn 'angle' radians towards 'direction' on the spot (with the body shape and a margin)?"""
        n = max(2, int(math.ceil(abs(angle) / 0.15)))
        ths = yaw + direction * np.linspace(0.15, abs(angle), n).astype(np.float32)
        bad, d = footprint_collides(view, np.full(n, x, np.float32), np.full(n, y, np.float32), ths, self.MARGIN, pts=FP_PLAN)
        _, d0 = footprint_collides(view, np.array(x), np.array(y), np.array(yaw), self.MARGIN, pts=FP_PLAN)
        bad &= (d0 >= self.MARGIN + RES / 2)[None, :] | (d < d0[None, :] - 0.01)
        return not bad.any()

    def _backout(self, view, x, y, yaw, la, now):
        """The goal is behind and it cannot turn far enough either way -> backing-out mode.
        The mode lasts until there is room to turn (checked every step)."""
        if la is None:
            return False
        err = wrap(math.atan2(la[1] - y, la[0] - x) - yaw)
        if abs(err) < 1.4:
            self.backing = False
            return False
        if now - self._turn_chk_t < 0.3:              # expensive check - once per 0.3 s
            return self.backing
        self._turn_chk_t = now
        sd = 1.0 if err > 0 else -1.0
        can = self._turn_free(view, x, y, yaw, sd, abs(err)) or \
            self._turn_free(view, x, y, yaw, -sd, 2 * math.pi - abs(err))
        self.backing = not can
        return self.backing

    def _here(self, view, x, y):
        if self.field is None or self.field_view is None:
            return np.inf if self.goal is None else math.hypot(self.goal[0] - x, self.goal[1] - y)
        fv = self.field_view
        ix, iy, ins = fv.idx(np.array([x]), np.array([y]))
        return float(self.field[ix[0], iy[0]]) if ins[0] else np.inf

    def _lookahead(self, dist):
        p = self.path
        if not p:
            return self.goal
        acc = 0.0
        for a, b in zip(p, p[1:]):
            acc += math.hypot(b[0] - a[0], b[1] - a[1])
            if acc >= dist:
                return b
        return p[-1]

    def _path_on(self, F, view, x, y):
        f0, self.field = self.field, F
        try:
            return self._path(view, x, y)
        finally:
            self.field = f0

    def debug(self):
        return {"goal": None if self.goal is None else [round(self.goal[0], 2), round(self.goal[1], 2)],
                "path": len(self.path), "stuck": round(self.stuck_acc, 1), "back": self.backing, "virtual": len(self.grid.virtual)}


def _wrap_arr(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


def _shift_into(F, di, dj, shape):
    """Moves an old local field (with another origin) to the indices of the new local view."""
    out = np.full(shape, np.inf, np.float32)
    n0, n1 = F.shape
    i0, j0 = max(di, 0), max(dj, 0)
    i1, j1 = min(di + n0, shape[0]), min(dj + n1, shape[1])
    if i1 > i0 and j1 > j0:
        out[i0:i1, j0:j1] = F[i0 - di:i1 - di, j0 - dj:j1 - dj]
    return out


try:                                         # scipy >= 1.3: min_only (the nearest of many sources)
    dijkstra(coo_matrix((1, 1)).tocsr(), indices=[0], min_only=True)
    _DIJ_MIN_ONLY = True
except TypeError:
    _DIJ_MIN_ONLY = False


# =============================================================================
def check_cmd(view, pose, cmd, raw_xy=None, horizon=0.8, margin=0.0, unknown_back=True):
    """Last check: does the command (vx, vy, wz) hit an obstacle on the map within 'horizon' s, by the body shape?
    If so it is slowed down (which also shortens the checked path); if needed only the turn is kept.
    raw_xy: raw obstacle points of this frame (body frame) - close obstacles not on the map yet (a person)."""
    vx, vy, wz = cmd
    notes = []
    if abs(vx) + abs(vy) + abs(wz) < 1e-3:
        return (0.0, 0.0, 0.0), notes
    x, y, yaw = pose[0], pose[1], pose[2]
    n = max(2, int(round(horizon / 0.1)))
    t = np.arange(1, n + 1, dtype=np.float32) * 0.1
    _, d0 = footprint_collides(view, np.array(x), np.array(y), np.array(yaw), margin, pts=FP_FINE)
    near0 = d0 < margin + RES / 2

    def free(ax, ay, aw):
        th = yaw + aw * t
        # integral of a constant command (in small steps)
        c, s = np.cos(yaw + aw * (t - 0.05)), np.sin(yaw + aw * (t - 0.05))
        px = x + np.cumsum((ax * c - ay * s) * 0.1)
        py = y + np.cumsum((ax * s + ay * c) * 0.1)
        bad, d = footprint_collides(view, px, py, th, margin, pts=FP_FINE,
                                    unknown_blocks=unknown_back and (ax < -0.01 or abs(ay) > 0.01))
        bad &= ~near0[None, :] | (d < d0[None, :] - 0.01)
        return not bad.any()

    out = None
    for k in (1.0, 0.7, 0.45, 0.25):
        if free(vx * k, vy * k, wz * k):
            out = (vx * k, vy * k, wz * k)
            if k < 1.0:
                notes.append("obstacle close - slowed down")
            break
    if out is None:
        if abs(wz) > 0.05 and free(0.0, 0.0, wz):
            out = (0.0, 0.0, wz)
            notes.append("no way ahead - only turning")
        else:
            out = (0.0, 0.0, 0.0)
            notes.append("obstacle - stopped")
    # raw points: >=4 points 3-12 cm around the body in the direction of motion -> stop in that direction
    if raw_xy is not None and len(raw_xy) and (abs(out[0]) > 0.01 or abs(out[1]) > 0.01):
        bx, by = raw_xy[:, 0], raw_xy[:, 1]
        band = fp_contains(bx, by, 0.25) & ~fp_contains(bx, by, 0.02)
        if band.any():
            px, py = bx[band], by[band]
            # only what the body would run into: a wall alongside is no reason to stop (it froze the robot in corridors)
            hit = np.zeros(len(px), bool)
            for k in (0.2, 0.4, 0.6):                       # where the body will be, turning included
                c, s = math.cos(out[2] * k), math.sin(out[2] * k)
                qx, qy = px - out[0] * k, py - out[1] * k
                hit |= fp_contains(c * qx + s * qy, -s * qx + c * qy, 0.025)
            if int(hit.sum()) >= 3:
                out = (0.0, 0.0, 0.0)
                notes.append("obstacle very close - emergency stop")
    return out, notes
