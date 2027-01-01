"""Careful manoeuvres through tight, bent gaps, where driving in arcs does not work.

plan() searches over place AND heading with the exact body shape: forward, back, sideways and turning on the spot.
Follow walks that plan. Computes only: wander.py sends the motion through check_cmd like everything else.
Run plan() while the robot stands (0.1-0.2 s on a PC)."""
import math

import cv2
import numpy as np
from scipy.sparse import csr_matrix
from scipy.sparse.csgraph import dijkstra

from gridnav import FOOTPRINT, RES, check_cmd, wrap
from nav import ROBOT_HALF_LEN as HALF_L, ROBOT_HALF_W as HALF_W

NT = 24                                      # headings, 15 deg apart
MARGINS = (0.07, 0.05, 0.035)                # m of air around the body, the widest that works; check_cmd stops at 0.025
OUT_M = 0.0                                  # m outside HALF_L, HALF_W, which are 1-3 cm more than he is: where he touches something
DIRS = [(i, j) for i in (-1, 0, 1) for j in (-1, 0, 1) if i or j]


def _masks(margin):
    c = int(math.ceil(0.5 / RES))
    k = (np.arange(2 * c + 1) - c) * RES
    X, Y = np.meshgrid(k, k, indexing="ij")
    out = []
    for t in range(NT):
        a = 2 * math.pi * t / NT
        bx, by = math.cos(a) * X + math.sin(a) * Y, -math.sin(a) * X + math.cos(a) * Y
        m = np.zeros(X.shape, bool)
        for x0, x1, hw in FOOTPRINT:
            m |= (bx >= x0 - margin) & (bx <= x1 + margin) & (np.abs(by) <= hw + margin)
        out.append(m.astype(np.uint8))        # not mirrored: cv2.dilate looks at src(x + x')
    return out


_cache = {}


def _free(occ, margin):
    """(nx, ny, NT) bool: the body at this place and heading touches nothing."""
    if margin not in _cache:
        _cache[margin] = _masks(margin)
    o = occ.astype(np.uint8)
    return np.stack([cv2.dilate(o, m, borderType=cv2.BORDER_CONSTANT, borderValue=0) == 0 for m in _cache[margin]], 2)


def plan(view, pose, goal, half=1.7, margins=MARGINS):
    """pose (x, y, yaw), goal (x, y), any heading. -> [(x, y, yaw), ...] or []."""
    i0, j0 = int((pose[0] - half - view.ox) / RES), int((pose[1] - half - view.oy) / RES)
    n = int(2 * half / RES)
    i0, j0 = max(i0, 0), max(j0, 0)
    occ, known = view.occ[i0:i0 + n, j0:j0 + n], view.known[i0:i0 + n, j0:j0 + n]
    nx, ny = occ.shape
    if min(nx, ny) < 10:
        return []
    ox, oy = view.ox + i0 * RES, view.oy + j0 * RES
    seen = cv2.dilate(known.astype(np.uint8), np.ones((3, 3), np.uint8)) > 0
    si, sj = int((pose[0] - ox) / RES), int((pose[1] - oy) / RES)
    st = int(round(pose[2] / (2 * math.pi / NT))) % NT
    gi, gj = int((goal[0] - ox) / RES), int((goal[1] - oy) / RES)
    ii, jj, tt = np.ogrid[:nx, :ny, :NT]
    turn = np.abs((tt - st + NT // 2) % NT - NT // 2)
    here = ((ii - si) ** 2 + (jj - sj) ** 2 <= 4) & (turn <= 1)              # it stands here, so it can start here
    at_goal = ((ii - gi) ** 2 + (jj - gj) ** 2 <= 9)[:, :, 0]
    air = getattr(view, "air", 0.0)
    wide = _free(occ, 0.08 + air)
    for margin in margins:
        F = (_free(occ, margin + air) & seen[:, :, None]) | here
        if not (F & at_goal[:, :, None]).any():
            continue
        num = np.arange(nx * ny * NT).reshape(nx, ny, NT)
        price = np.where(wide, 1.0, 2.5)
        head = 2 * math.pi * np.arange(NT) / NT
        A, B, C = [], [], []

        def edges(a, b, ok, cost):
            A.append(a[ok])
            B.append(b[ok])
            C.append(cost[ok])
        for di, dj in DIRS:
            a = (slice(max(-di, 0), nx - max(di, 0)), slice(max(-dj, 0), ny - max(dj, 0)))
            b = (slice(max(di, 0), nx - max(-di, 0)), slice(max(dj, 0), ny - max(-dj, 0)))
            off = math.atan2(dj, di) - head
            cost = RES * math.hypot(di, dj) * (1 + 1.2 * np.abs(np.sin(off)) + 0.6 * (np.cos(off) < -0.3))      # sideways and back are slow
            edges(num[a], num[b], F[a] & F[b], cost * price[b])
        for d in (1, -1):
            edges(num, np.roll(num, -d, 2), F & np.roll(F, -d, 2), 0.09 * np.roll(price, -d, 2))
        A, B, C = map(np.concatenate, (A, B, C))
        g = csr_matrix((C, (A, B)), shape=(num.size, num.size))
        dist, prev = dijkstra(g, indices=int(num[si, sj, st]), return_predecessors=True)
        ends = num[F & at_goal[:, :, None]]
        k = int(ends[np.argmin(dist[ends])])
        if not np.isfinite(dist[k]):
            continue
        path = []
        while k >= 0:
            i, j, t = np.unravel_index(k, num.shape)
            path.append((ox + (i + .5) * RES, oy + (j + .5) * RES, wrap(head[t])))
            k = int(prev[k])
        return path[::-1]
    return []


class Follow:
    """Walks a plan. step() -> (vx, vy, wz), "done", "stuck" or "touch" (only with air).
    Of the motions the Go2 can do and the last safety check lets through, the one that ends nearest to the plan."""
    STALL_S = 7.0
    AIMS = [(3.0, 1, 0.35), (1.2, 2, 0.35), (0.0, 4, 0.5)]    # no progress for s -> steps ahead to aim at, s to look ahead
    WAYS = ([(v, 0.0, w) for v in (0.2, -0.2) for w in (-0.4, 0.0, 0.4)] + [(0.0, v, 0.0) for v in (0.25, -0.25)]
            + [(0.0, 0.0, w) for w in (0.5, -0.5)])       # the Go2 ignores weaker ones

    PUSH_S = 1.6             # with air: sent, but not moved for so long means that he touches something

    def __init__(self, path, now, air=0.0):
        """air: m that the last check keeps free around the body. 0: all that fits, for the way to the charger."""
        self.path, self.k, self.t, self.air = path, 0, now, air
        self.at, self.at_t = None, now
        self.last, self.look = None, 0.5         # look: wander.py's last check looks ahead just as far

    def step(self, view, pose, now, sent=None):
        """sent: what really went to the legs last (the last check may have stopped it)."""
        if self.air:
            if self.last is None or sent is not None and not any(sent) or self.at is None or math.hypot(pose[0] - self.at[0], pose[1] - self.at[1]) > 0.02 or abs(wrap(pose[2] - self.at[2])) > 0.05:
                self.at, self.at_t = tuple(pose[:3]), now
            elif now - self.at_t > self.PUSH_S:
                return "touch"
        P = self.path
        cost = [self._off(p, pose) for p in P[self.k:self.k + 9]]
        k = self.k + int(np.argmin(cost))
        if k > self.k:
            self.k, self.t = k, now
        if self.k >= len(P) - 3:
            return "done"
        if now - self.t > self.STALL_S or min(cost) > 0.35:
            return "stuck"
        ahead, self.look = next(a[1:] for a in self.AIMS if now - self.t >= a[0])      # stuck at a corner: small moves
        q, best, T = P[min(self.k + ahead, len(P) - 1)], None, self.look
        for w in self.WAYS:
            a = pose[2] + w[2] * T / 2
            c, s = math.cos(a) * T, math.sin(a) * T
            end = (pose[0] + c * w[0] - s * w[1], pose[1] + s * w[0] + c * w[1], pose[2] + w[2] * T)
            off = self._off(q, end) - (0.015 if w == self.last else 0.0)              # no dithering between two
            if (best is None or off < best[0]) and check_cmd(view, pose, w, horizon=T, margin=self.air)[0] == w:
                best = (off, w)
        if self.air and (best is None or best[1] != self.last):      # another small move, or none: that is not pushing
            self.at = None
        self.last = best[1] if best else None
        return self.last or (0.0, 0.0, 0.0)

    @staticmethod
    def _off(p, q):
        return math.hypot(p[0] - q[0], p[1] - q[1]) + 0.25 * abs(wrap(p[2] - q[2]))


def contact(view, pose, sent):
    """He pushes and does not move: where is it? The map is a few cm wrong there, so: the spot on the edge of his body that this
    push moves outwards and that is nearest to something on the map. -> (x, y) just outside it, or None."""
    if not any(sent):
        return None
    x, y = np.linspace(-HALF_L, HALF_L, 15), np.linspace(-HALF_W, HALF_W, 9)
    p = np.array([(a, b, 0., np.sign(b)) for a in x for b in (-HALF_W, HALF_W)] + [(a, b, np.sign(a), 0.) for a in (-HALF_L, HALF_L) for b in y])
    vx, vy = sent[0] - sent[2] * p[:, 1], sent[1] + sent[2] * p[:, 0]
    p = p[vx * p[:, 2] + vy * p[:, 3] > 0.05]
    if not len(p):
        return None
    c, s = math.cos(pose[2]), math.sin(pose[2])
    p = p[:, :2] + OUT_M * p[:, 2:]
    wx, wy = pose[0] + c * p[:, 0] - s * p[:, 1], pose[1] + s * p[:, 0] + c * p[:, 1]
    k = int(np.argmin(view.dist_at(wx, wy)))
    return float(wx[k]), float(wy[k])


class Wedge:
    """Caught on something the map does not show quite right: it pushes and does not move. Then: back off, the
    opposite of the last push first. step() -> a command while it is getting loose, "free"/"stuck" once at the end, None otherwise."""
    PUSH_S, TRY_S, REST_S = 5.0, 2.0, 15.0
    WAYS = [(-0.22, 0.0, 0.0), (0.22, 0.0, 0.0), (0.0, 0.25, 0.0), (0.0, -0.25, 0.0), (0.0, 0.0, 0.6), (0.0, 0.0, -0.6)]

    def __init__(self, push=PUSH_S):
        self.push = push
        self.at, self.pushed, self.last, self.ways, self.t, self.rest = None, 0.0, None, [], 0.0, -1e9

    def _moved(self, pose, d, a):
        return self.at is None or math.hypot(pose[0] - self.at[0], pose[1] - self.at[1]) > d or abs(wrap(pose[2] - self.at[2])) > a

    def step(self, pose, sent, now):
        dt, self.last = 0.0 if self.last is None else min(now - self.last, 0.3), now
        if self.ways:
            if self._moved(pose, 0.06, 0.17):
                self.ways, self.at, self.pushed = [], None, 0.0
                return "free"
            if now - self.t > self.TRY_S:
                self.ways, self.t = self.ways[1:], now
                if not self.ways:
                    self.at, self.pushed, self.rest = None, 0.0, now
                    return "stuck"
            return self.ways[0]
        if self._moved(pose, 0.03, 0.09):
            self.at, self.pushed = tuple(pose[:3]), 0.0
        if abs(sent[0]) >= 0.14 or abs(sent[1]) >= 0.2 or abs(sent[2]) >= 0.3:      # the Go2 ignores weaker ones
            self.pushed += dt
        if self.pushed > self.push and now - self.rest > self.REST_S:
            push = [sent[0] / 0.22, sent[1] / 0.25, sent[2] / 0.6]
            self.ways = sorted(self.WAYS, key=lambda w: w[0] / 0.22 * push[0] + w[1] / 0.25 * push[1] + w[2] / 0.6 * push[2])
            self.t = now
            return self.ways[0]
        return None
