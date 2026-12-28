"""Cars for the simulator: a hall with a few of them, what the LiDAR shows of them (little), and what the front camera and its model say.

How often the model misses a car, by how much of it is in the picture, is measured on free pictures (COCO val2017, YOLO26m, 2026-12-25). A car missed from
one place is mostly missed again from there, so 70 of 100 misses last as long as he does not move on.
Not in here: mirrors on the walls, cars on posters, people in front of a car, cars on a turntable."""
import math
import time

import cv2
import numpy as np

import cars
import gridnav
from sight import FRONT_H, FRONT_X

RES = gridnav.RES
MISS = ((0., .45), (.15, .31), (.33, .14), (.5, .09), (.8, .04), (1., .03))         # share of the car in the picture -> not seen at all
LESS = ((0., .15), (.33, .06), (.8, .02))                                             # seen, but not sure (.25 to .5)
WRONG = .003                                                                         # looks with a car that is none


class Auto:
    """One car, truth. x, y middle, a heading, l length, w width."""

    def __init__(self, g, x, y, a, kind=None):
        self.kind = kind or ("car" if g.random() < .8 else "truck")
        self.x, self.y, self.a = float(x), float(y), float(a)
        self.l, self.w, self.h = (g.uniform(3.6, 5.1), g.uniform(1.65, 2.0), g.uniform(1.35, 1.75)) if self.kind == "car" else (g.uniform(4.6, 5.6), g.uniform(1.85, 2.1), g.uniform(1.7, 2.0))
        self.dark = bool(g.random() < .4)
        # seen from above: a rectangle with round corners
        r, n = .30, 6
        k = np.linspace(0, math.pi / 2, n)
        c = [(self.l / 2 - r + r * math.cos(t), self.w / 2 - r + r * math.sin(t)) for t in k]
        ring = np.array(c + [(-u, v) for u, v in c[::-1]] + [(-u, -v) for u, v in c] + [(u, -v) for u, v in c[::-1]])
        ring = np.vstack((ring, ring[:1]))
        s = np.r_[0, np.cumsum(np.hypot(*np.diff(ring, axis=0).T))]
        t = np.arange(0, s[-1], .025)
        self.ring = np.stack((np.interp(t, s, ring[:, 0]), np.interp(t, s, ring[:, 1])), 1)
        u, v = np.abs(self.ring[:, 0]), np.abs(self.ring[:, 1])
        keep = np.where(u > self.l / 2 - .75, .12, .20 if self.dark else .75)                  # low bumpers; doors, dark or light
        patch = (t // .20).astype(int)
        self.shows = g.random(patch.max() + 1)[patch] < keep
        axle = (np.abs(u - (self.l / 2 - .85)) < .28) & (v > self.w / 2 - .05)                 # wheels: he sees those best
        self.shows |= axle & (g.random(len(u)) < .7)
        # for the camera: (along, across, height)
        P = [(u, v, z) for u, v in self.ring[::4] for z in (.22, .65)]
        P += [(su * (self.l / 2 - .85) + d, sv * (self.w / 2 - .08), z) for su in (-1, 1) for sv in (-1, 1) for d, z in ((0, 0.), (-.3, .3), (.3, .3))]
        P += [(u, sv * (self.w / 2 - .28), self.h) for u in np.linspace(-.3 * self.l, .12 * self.l, 6) for sv in (-1, 1)]
        self.body = np.array(P)

    UNDER = .10                  # m: the LiDAR sees the sill and the lower edge of the bumper, doors and bumper stick out over that (the owner, 2026-12-28)

    def low(self):
        """What the LiDAR shows, in the car's own numbers. The whole ring can be touched."""
        P = self.ring[self.shows]
        return np.sign(P) * np.maximum(np.abs(P) - self.UNDER, 0.)

    def world(self, P):
        c, s = math.cos(self.a), math.sin(self.a)
        return np.stack((self.x + c * P[:, 0] - s * P[:, 1], self.y + s * P[:, 0] + c * P[:, 1]), 1)

    def rect(self, more=0.):
        return np.array([[self.x, self.y, self.a, self.l + 2 * more, self.w + 2 * more]])


def hall(g, n, block_pad=False):
    """-> (what sim_office.Plan needs, [Auto])"""
    W, H = g.uniform(12., 16.), g.uniform(9., 12.)
    nx, ny = int(W / RES) + 8, int(H / RES) + 8
    occ, known = np.zeros((nx, ny), bool), np.ones((nx, ny), bool)
    occ[:4], occ[-4:], occ[:, :4], occ[:, -4:] = True, True, True, True
    ox = oy = -4 * RES
    pad = (W - .75, H * g.uniform(.3, .7), 0.)                                # against the wall on the right
    for _ in range(int(g.integers(1, 4))):                                     # desks and pillars along the walls
        a, b, x = g.uniform(.4, 1.6), g.uniform(.4, .8), g.uniform(0, W - 3.5)
        y = 0. if g.random() < .5 else H - b
        occ[int((x - ox) / RES):int((x + a - ox) / RES), int((y - oy) / RES):int((y + b - oy) / RES)] = True
    autos = []
    for _ in range(400):
        if len(autos) >= n:
            break
        c = Auto(g, g.uniform(1.5, W - 1.5), g.uniform(1.5, H - 1.5), g.choice([0., math.pi / 2, math.pi, -math.pi / 2]) + g.normal(0, .25))
        P = c.world(c.ring)
        if P[:, 0].min() < .3 or P[:, 0].max() > W - .3 or P[:, 1].min() < .3 or P[:, 1].max() > H - .3:
            continue
        i, j = ((P[:, 0] - ox) / RES).astype(int), ((P[:, 1] - oy) / RES).astype(int)
        if cv2.distanceTransform((~occ).astype(np.uint8), cv2.DIST_L2, 5)[i, j].min() * RES < .25:
            continue
        back, side = pad[0] - P[:, 0], np.abs(P[:, 1] - pad[1])
        if ((back < 4.2) & (side < 2.1)).any() or any(cars._depth(c.rect(), o.world(o.ring)).min() < 1.1 or cars._depth(o.rect(), P).min() < 1.1 for o in autos):
            continue
        autos.append(c)
    return dict(occ=occ, known=known, ox=ox, oy=oy, pad=pad, trail=np.zeros((1, 2))), autos


def cells(plan, autos, more=0.):
    """Floor under the cars."""
    gx, gy = np.meshgrid(plan.ox + (np.arange(plan.occ.shape[0]) + .5) * RES, plan.oy + (np.arange(plan.occ.shape[1]) + .5) * RES, indexing="ij")
    P, m = np.stack((gx.ravel(), gy.ravel()), 1), np.zeros(gx.size, bool)
    for c in autos:
        m |= cars._depth(c.rect(more), P)[0] < 0
    return m.reshape(gx.shape)


class Eye:
    """In place of spotter.Spotter: a look every second, half a second late, through the real lens."""
    EVERY, LATE = 1.0, .5

    def __init__(self, r, pose):
        self.r, self.pose, self.g = r, pose, np.random.default_rng(r.p["seed"] + 77)
        self.ok, self.cars, self.car_look, self.t, self.wait, self.stuck, self.dead = True, False, None, -1e9, [], {}, False
        self.last = None
        self.tilt = math.radians(self.g.normal(0, .5))                          # what his sense of up is off by

    def watch(self, seconds=3.):
        pass

    def step(self):
        now, r = time.monotonic(), self.r
        if self.dead or not self.cars:
            return
        if now - self.t >= self.EVERY and r.pos == "up":
            self.t, p = now, self.pose()
            if p is not None:
                self.wait.append((now + self.LATE, self.look(now, p)))
        while self.wait and self.wait[0][0] <= now:
            self.car_look = self.wait.pop(0)[1]

    def look(self, now, p):
        r, g, w, h = self.r, self.g, 1920, 1080
        out = []
        moving = max(abs(v) for v in r.vel) > .05
        up = math.radians(g.normal(0, 1. if moving else .3)) + self.tilt
        for k, c in enumerate(r.autos):
            q = self.box(c, up, r.autos)
            if q is None:
                continue
            box, share = q
            key = (k, round(r.x / .6), round(r.y / .6), round(r.yaw_ / .4))
            u = self.stuck.setdefault(key, g.random()) if g.random() < .7 else g.random()
            miss = float(np.interp(share, *zip(*MISS)))
            if u < miss:
                continue
            s = g.uniform(.26, .49) if u < miss + float(np.interp(share, *zip(*LESS))) else min(.97, g.normal(.80, .1) if share > .4 else g.normal(.70, .12))
            bw, bh = box[2] - box[0], box[3] - box[1]
            e = g.normal(0, .015, 4) * (bw, bh, bw, bh) + g.normal(0, 3, 4)
            box = [b if b <= 0 or b >= lim else min(max(b + d, 0.), lim) for b, d, lim in zip(box, e, (w, h, w, h))]
            out.append((c.kind if g.random() < .9 else "car", tuple(box), float(s)))
        if g.random() < WRONG:
            x, y, a = g.uniform(100, 1500), g.uniform(300, 600), g.uniform(150, 600)
            out.append(("car", (x, y, x + a, y + .5 * a), float(g.uniform(.25, .55))))
        return cars.look(out, w, h, 0., FRONT_H, now, p)

    def box(self, c, up, others):
        """-> (box in the picture, share of the car that is in it), or None when he does not see it."""
        r = self.r
        a = r.yaw_ + r.p["cam_yaw"]
        cx, cy = r.x + FRONT_X * math.cos(r.yaw_), r.y + FRONT_X * math.sin(r.yaw_)
        W = c.world(c.body)
        dx, dy, z = W[:, 0] - cx, W[:, 1] - cy, c.body[:, 2] - FRONT_H
        f, l = dx * math.cos(a) + dy * math.sin(a), dy * math.cos(a) - dx * math.sin(a)
        zc, yc = f * math.cos(up) + z * math.sin(up), f * math.sin(up) - z * math.cos(up)
        ok = zc > .08
        if not ok.any() or np.hypot(dx, dy).min() > 9.:
            return None
        t = np.linspace(0, 1, 26)[1:-1]                                      # what stands in between: walls, other cars
        k = np.nonzero(ok)[0]
        X, Y = cx + dx[k, None] * t, cy + dy[k, None] * t
        i, j = ((X - r.plan.ox) / RES).astype(int).clip(0, r.plan.walls.shape[0] - 1), ((Y - r.plan.oy) / RES).astype(int).clip(0, r.plan.walls.shape[1] - 1)
        hid = r.plan.walls[i, j][:, :-1].any(1)
        P = np.stack((X.ravel(), Y.ravel()), 1)
        for o in others:
            if o is not c and math.hypot(o.x - cx, o.y - cy) < math.hypot(c.x - cx, c.y - cy):
                hid |= (cars._depth(o.rect(-.1), P)[0].reshape(X.shape) < 0).any(1)
        ok[k[hid]] = False
        if ok.sum() < 6:
            return None
        rr = np.hypot(l / np.maximum(zc, .08), yc / np.maximum(zc, .08))
        x, y = -l / np.maximum(zc, .08), yc / np.maximum(zc, .08)
        b = np.minimum(rr, 1.05)                                              # beyond that the lens formula turns back
        s = b / np.maximum(rr, 1e-6) * (1 + r.p["lens_k"] * b * b)
        u, v = 960 + r.p["lens_f"] * x * s, 540 + r.p["lens_f"] * y * s
        seen = ok & (u > 0) & (u < 1920) & (v > 0) & (v < 1080)
        if seen.sum() < 4:
            return None
        m = ok & (v > -900) & (v < 1980)
        x0, x1 = (0. if (u[m] <= 0).any() else u[seen].min()), (1920. if (u[m] >= 1920).any() else u[seen].max())
        y0, y1 = (0. if (v[ok] <= 0).any() else v[seen].min()), (1080. if (v[ok] >= 1080).any() else v[seen].max())
        if (x1 - x0) * (y1 - y0) < .004 * 1920 * 1080:
            return None
        front = np.abs(np.arctan2(l, f)) < math.pi / 2
        return (x0, y0, x1, y1), float(seen.sum()) / max(int((ok | (front & ~ok)).sum()), 1)
