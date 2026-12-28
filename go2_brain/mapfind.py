"""Finds the old map again after a restart, when the odometry starts from another zero point.

find():  lays the map made since the restart over the old one: every turn, every shift. Good only if the walls fall on
         walls, the free floor on free floor, and no other place fits nearly as well (two rooms can look alike).
merge(): the old map stays, what was seen since the restart is written over it. No averaging: that makes double walls.
Finder:  decides when to look, and wants the same answer twice from different spots. If the robot is charging, the
         charger itself says where it is and one look is enough.
Computes only; wander.py swaps the maps. T = (x, y, yaw): new map -> old map.
"""
import copy
import math

import cv2
import numpy as np

from gridnav import RES, wrap

STEP = 2                                  # the rough search works on 10 cm cells
NEAR = 0.10                               # m, a wall this far off still counts for a third
GOOD, MARGIN = 0.70, 0.17                 # score to accept, and how much better than any other place
# When it knew only a part of the office, new walls keep the score low although the place is right. Then many looks count
# instead: the same place, clearly the best one every time, seen from different spots.
SAME_N, SAME_GOOD, SAME_MARGIN, SAME_MOVED = 6, 0.45, 0.13, 1.0      # looks in a row, lowest score, mean lead, m between them
# Patience alone is not enough: in a mirrored office a wrong place stayed the best one for minutes. The share of walls on old
# walls, only where the old map knows the ground: right place 0.89-1.0, wrong one 0.65-0.93, half of them under 0.79 (102 restarts).
ON_WALL = 0.87
# Many looks in a row at the same place, only the walls fit a little worse (chairs moved, people). 18 other offices: at most
# lead 0.13 with 0.79 of the walls in 40 looks; the right one: 0.17 with 0.83. Both have to be better than that.
LONG_N, LONG_MARGIN, LONG_WALL = 20, 0.155, 0.81
GOOD_CHARGER = 0.50                       # the same when the charger says it is there
MIN_WALLS, MIN_AREA = 150, 6.0            # cells, m2 seen since the restart before it makes sense to look


def apply(T, p):
    c, s = math.cos(T[2]), math.sin(T[2])
    return (c * p[0] - s * p[1] + T[0], s * p[0] + c * p[1] + T[1]) + ((wrap(p[2] + T[2]),) if len(p) > 2 else ())


def inverse(T):
    c, s = math.cos(T[2]), math.sin(T[2])
    return -(c * T[0] + s * T[1]), s * T[0] - c * T[1], -T[2]


def between(a, b):
    """The T that brings pose a (new map) onto pose b (old map)."""
    w = wrap(b[2] - a[2])
    c, s = math.cos(w), math.sin(w)
    return b[0] - (c * a[0] - s * a[1]), b[1] - (s * a[0] + c * a[1]), w


def apart(T, U, at):
    """(m, rad) between where T and U put the pose `at`."""
    a, b = apply(T, at), apply(U, at)
    return math.hypot(a[0] - b[0], a[1] - b[1]), abs(wrap(a[2] - b[2]))


def copy_map(grid):
    """What the search needs, cut to the known part. Quick: called from the control loop."""
    ii, jj = np.where(grid.known.any(1))[0], np.where(grid.known.any(0))[0]
    if grid.ox is None or not len(ii):
        return None
    s = slice(ii[0], ii[-1] + 1), slice(jj[0], jj[-1] + 1)
    return dict(occ=grid.occupied()[s], known=grid.known[s].copy(), ox=grid.ox + ii[0] * RES, oy=grid.oy + jj[0] * RES)


def _points(m, rng, n=600):
    """Wall and free cells as points (m); single specks are left out."""
    _, lab, st, _ = cv2.connectedComponentsWithStats(m["occ"].astype(np.uint8), connectivity=8)
    wall = m["occ"] & (st[lab, cv2.CC_STAT_AREA] >= 3)
    free = m["known"] & (cv2.dilate(m["occ"].astype(np.uint8), np.ones((5, 5), np.uint8)) == 0)
    out = []
    for q in (wall, free):
        p = np.argwhere(q)
        if len(p) > n:
            p = p[rng.choice(len(p), n, replace=False)]
        out.append((p + 0.5) * RES + (m["ox"], m["oy"]))
    return out + [int(wall.sum())]


class Old:
    """The old map, prepared once."""

    def __init__(self, m):
        pad = 20
        self.occ, self.known = (np.pad(m[k], pad, "constant") for k in ("occ", "known"))
        self.ox, self.oy = m["ox"] - pad * RES, m["oy"] - pad * RES
        d = cv2.distanceTransform((~self.occ).astype(np.uint8), cv2.DIST_L2, 5) * RES if self.occ.any() else np.full(self.occ.shape, 9.0)
        self.near = np.exp(-np.minimum(d / NEAR, 4.0) ** 2).astype(np.float32)
        self.wide = np.exp(-np.minimum(d / 0.25, 4.0) ** 2).astype(np.float32)
        self.seen = cv2.dilate(self.known.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0
        self.wall = cv2.dilate(self.occ.astype(np.uint8), np.ones((7, 7), np.uint8)) > 0

    def on_wall(self, T, m):
        """Of the walls in m that lie on ground this map knows: the share that is a wall here too."""
        p = np.argwhere(m["occ"])
        x, y = m["ox"] + (p[:, 0] + .5) * RES, m["oy"] + (p[:, 1] + .5) * RES
        c, s = math.cos(T[2]), math.sin(T[2])
        i, j = np.floor((c * x - s * y + T[0] - self.ox) / RES).astype(int), np.floor((s * x + c * y + T[1] - self.oy) / RES).astype(int)
        ok = (i >= 0) & (j >= 0) & (i < self.occ.shape[0]) & (j < self.occ.shape[1])
        i, j = i[ok], j[ok]
        wall = self.wall[i, j]
        knows = wall | self.seen[i, j]
        return float(wall[knows].mean()) if knows.sum() >= MIN_WALLS / 2 else 0.0

    def score(self, T, walls, free, wide=False):
        """T (M, 3) -> (M,): walls on walls, minus free floor on walls. Ground the old map never saw counts half."""
        c, s = np.cos(T[:, 2:3]), np.sin(T[:, 2:3])

        def cells(p):
            i = ((c * p[:, 0] - s * p[:, 1] + T[:, :1] - self.ox) / RES).astype(int)
            j = ((s * p[:, 0] + c * p[:, 1] + T[:, 1:2] - self.oy) / RES).astype(int)
            ok = (i >= 0) & (j >= 0) & (i < self.occ.shape[0]) & (j < self.occ.shape[1])
            return np.where(ok, i, 0), np.where(ok, j, 0)                    # the border is unknown
        i, j = cells(walls)
        a = (self.wide if wide else self.near)[i, j].sum(1) / np.where(self.seen[i, j], 1.0, 0.5).sum(1)
        i, j = cells(free)
        return a - self.occ[i, j].sum(1) / np.maximum(self.known[i, j].sum(1), max(len(free) * 0.3, 1))

    def find(self, m, at, hint=None, seed=0, never=()):
        """m: copy_map() of the new map, at: robot on it, never: places (T) that proved wrong. -> (T, score, score of the best other place) or None."""
        walls, free, n = _points(m, np.random.RandomState(seed))
        if n < MIN_WALLS or m["known"].sum() * RES ** 2 < MIN_AREA:
            return None
        if hint is not None:                                                # the charger: look only around it
            g = np.stack(np.meshgrid(np.arange(-.3, .31, .1), np.arange(-.3, .31, .1), np.radians(np.arange(-15, 16, 3)), indexing="ij"), -1).reshape(-1, 3)
            c = np.array([self._about(hint, q, at) for q in g])
            c = c[np.argsort(-self._many(c, walls, free, True))[:12]]
        else:
            c = self._rough(walls, free)
        c, v = self._fine(c, walls, free, at)
        for T in never:
            v = np.where([apart(t, T, at)[0] < 0.6 and apart(t, T, at)[1] < math.radians(15) for t in c], -1.0, v)
        k = int(v.argmax())
        other = [q for T, q in zip(c, v) if apart(T, c[k], at)[0] > 0.4 or apart(T, c[k], at)[1] > math.radians(12)]
        return tuple(float(q) for q in c[k]), float(v[k]), float(max(other)) if other else 0.0

    @staticmethod
    def _about(T, d, at):
        """T, then moved by d = (dx, dy, turn) with the turn about the robot."""
        p = apply(T, at)
        return between(at, (p[0] + d[0], p[1] + d[1], p[2] + d[2]))

    def _many(self, T, walls, free, wide=False):
        return np.concatenate([self.score(T[k:k + 64], walls, free, wide) for k in range(0, len(T), 64)])

    def _rough(self, walls, free, turns=120, keep=60):
        """Every turn (3 deg) with every shift at once, by FFT. -> the best places, clearly different ones."""
        A = self.wide[::STEP, ::STEP] - 0.0
        B = self.occ[:self.occ.shape[0] // STEP * STEP, :self.occ.shape[1] // STEP * STEP]
        B = B.reshape(B.shape[0] // STEP, STEP, -1, STEP).any((1, 3)).astype(np.float32)
        q = STEP * RES
        mid = walls.mean(0)
        r = int(np.hypot(*(np.concatenate([walls, free]) - mid).T).max() / q) + 2
        shape = [cv2.getOptimalDFTSize(k + 2 * r) for k in A.shape]
        FA, FB = np.fft.rfft2(A, shape), np.fft.rfft2(B, shape)
        found = []
        for w in np.arange(turns) * 2 * math.pi / turns:
            c, s = math.cos(w), math.sin(w)
            F = []
            for p in (walls, free):
                x = p - mid
                img = np.zeros(shape, np.float32)
                np.add.at(img, (np.round((c * x[:, 0] - s * x[:, 1]) / q).astype(int) % shape[0],
                                np.round((s * x[:, 0] + c * x[:, 1]) / q).astype(int) % shape[1]), 1.0 / len(p))
                F.append(np.conj(np.fft.rfft2(img)))
            v = np.fft.irfft2(FA * F[0] - FB * F[1], shape).astype(np.float32)
            top = np.argwhere((v == cv2.dilate(v, np.ones((5, 5), np.uint8))) & (v > v.max() - 0.25))
            top = top[np.argsort(-v[top[:, 0], top[:, 1]])[:6]]
            for i, j in top:
                a, b = (k - n if k > n - r else k for k, n in zip((i, j), shape))
                cx, cy = self.ox + (a * STEP + 0.5) * RES, self.oy + (b * STEP + 0.5) * RES       # where mid lands
                found.append((v[i, j], cx - (c * mid[0] - s * mid[1]), cy - (s * mid[0] + c * mid[1]), w))
        found = np.array(sorted(found, reverse=True)[:keep])
        return found[:, 1:]

    def _fine(self, T, walls, free, at):
        for wide, dd, dw in ((True, .10, 1.5), (True, .05, 1.0), (False, .05, .5), (False, .025, .25)):
            g = np.stack(np.meshgrid(*[(-1, 0, 1)] * 3, indexing="ij"), -1).reshape(-1, 3) * (dd, dd, math.radians(dw))
            for _ in range(2):
                c = np.array([[self._about(t, d, at) for d in g] for t in T])
                v = self._many(c.reshape(-1, 3), walls, free, wide).reshape(len(T), -1)
                k = v.argmax(1)
                T = c[np.arange(len(T)), k]
        return T, v[np.arange(len(T)), k]


class Finder:
    EVERY_S, MOVED_M, STILL_S, TRIES = 6.0, 0.7, 30.0, 60
    LATER_S = 30.0                 # after TRIES looks it goes on, only less often: he may have walked in one corner all the time

    def __init__(self, old, pad, log=print):
        """old: GridMap the robot does not recognise now, pad: the charger on it or None."""
        self.grid, self.pad, self.log = old, pad, log
        self.old = Old(copy_map(old))
        self.t, self.at, self.last, self.tries, self.busy = -1e9, None, None, 0, False
        self.result = None                                                  # T, once it is sure
        self.long = []                                                      # the same without ON_WALL: (T, lead, share of walls)
        self.same = []                                                      # looks in a row at the same place: (T, lead, at)
        self.wrong = []                                                     # [(T, until)]: the charger was not there

    def due(self, pose, now, charging):
        if self.busy or self.result is not None or now - self.t < (self.EVERY_S if self.tries < self.TRIES else self.LATER_S):
            return False
        moved = self.at is None or math.hypot(pose[0] - self.at[0], pose[1] - self.at[1]) > self.MOVED_M
        return moved or now - self.t > self.STILL_S or (charging and self.tries < 5)      # it may be stuck in a small place

    def start(self, grid, pose, now, pad=None):
        """-> the slow part, to run in the background. pad: the charger on the new map, if it has charged there."""
        m, at = copy_map(grid), tuple(float(v) for v in pose[:3])
        self.t, self.at, self.busy = now, at, True
        self.wrong = [q for q in self.wrong if q[1] > now]
        never = [q[0] for q in self.wrong]
        return lambda: self._look(m, at, pad, never)

    def not_there(self, T, until):
        self.wrong.append((T, until))
        self.result = self.last = self.at = None
        self.tries, self.same, self.long = 0, [], []

    def _look(self, m, at, pad, never=()):
        try:
            hint = between(pad, self.pad) if pad is not None and self.pad is not None else None
            r = self.old.find(m, at, hint, never=() if hint else never) if m is not None else None
            if hint is not None and (r is None or r[1] < GOOD_CHARGER):         # another charger, or someone moved it
                hint, r = None, self.old.find(m, at, never=never) if m is not None else None
            if r is None:
                return
            self.tries += 1
            T, v, other = r
            wall = self.old.on_wall(T, m)
            fits = hint is not None or wall >= ON_WALL
            if hint is not None:
                self.result = T
            elif hint is None and fits and v >= GOOD and v - other >= MARGIN:
                d = apart(T, self.last, at) if self.last is not None else (9, 9)
                if d[0] < 0.3 and d[1] < math.radians(6):
                    self.result = T
                self.last = T
            elif hint is None:
                self.last = None
            if hint is None and self.result is None and self._long(T, v, v - other, wall, at):
                self.result = T
            if not fits:
                self.same = []
            elif hint is None and self.result is None and self._agree(T, v, v - other, at):
                self.result = T
        finally:
            self.busy = False

    def _long(self, T, v, lead, wall, at):
        near = apart(T, self.long[-1][0], at) if self.long else (0, 0)
        if v < SAME_GOOD or near[0] > 0.3 or near[1] > math.radians(6):
            self.long = []
            return False
        self.long = self.long[1 - LONG_N:] + [(T, lead, wall)]
        return len(self.long) >= LONG_N and np.mean([q[1] for q in self.long]) >= LONG_MARGIN and np.mean([q[2] for q in self.long]) >= LONG_WALL

    def _agree(self, T, v, lead, at):
        near = apart(T, self.same[-1][0], at) if self.same else (0, 0)
        if v < SAME_GOOD or lead < SAME_MARGIN / 2 or near[0] > 0.3 or near[1] > math.radians(6):
            self.same = []
        if v < SAME_GOOD or lead < SAME_MARGIN / 2:
            return False
        self.same = self.same[1 - SAME_N * 2:] + [(T, lead, at)]
        moved = max(math.hypot(q[2][0] - at[0], q[2][1] - at[1]) for q in self.same)
        return len(self.same) >= SAME_N and moved >= SAME_MOVED and np.mean([q[1] for q in self.same]) >= SAME_MARGIN


def merge(old, new, T):
    """Writes the new map over the old one, in place. T: new -> old."""
    m = copy_map(new)
    if m is None:
        return
    c, s = math.cos(T[2]), math.sin(T[2])
    n = old.n
    x, y = np.meshgrid(old.ox + (np.arange(n) + .5) * RES - T[0], old.oy + (np.arange(n) + .5) * RES - T[1], indexing="ij")
    i, j = np.floor((c * x + s * y - new.ox) / RES).astype(int), np.floor((-s * x + c * y - new.oy) / RES).astype(int)
    ok = (i >= 0) & (j >= 0) & (i < new.n) & (j < new.n)
    i, j = np.where(ok, i, 0), np.where(ok, j, 0)
    seen, ev = ok & new.known[i, j], np.where(ok, new.ev[i, j], 0.0)
    wall = seen & (ev >= new.OCC_T)
    beside = cv2.dilate(wall.astype(np.uint8), np.ones((5, 5), np.uint8)) > 0       # the same wall a cell or two off
    old.ev[beside] = 0.0
    old.ev[seen] = ev[seen]
    old.known |= seen
    q = old.VISIT
    k = i[q // 2::q, q // 2::q] // q, j[q // 2::q, q // 2::q] // q
    old.visit += np.where(ok[q // 2::q, q // 2::q], new.visit[k], 0.0)
    old.trail = (list(old.trail) + [apply(T, p) for p in new.trail])[-3000:]
    old.ground_z, old.ground_tilt, old.src = new.ground_z, new.ground_tilt, new.src
    old.virtual = [apply(T, v[:2]) + (v[2],) for v in new.virtual]
    old.pose = None


def snapshot(grid):
    """A full copy that later changes of the map do not touch."""
    g = copy.copy(grid)
    for k, v in list(g.__dict__.items()):
        if isinstance(v, (np.ndarray, list)):
            setattr(g, k, v.copy())
    return g


class Jump:
    """Put down somewhere else and the odometry did not notice. Trust needs a map it knows well and ground it has seen; on a
    young map that never came true, and the new place was drawn over the old one for good. But from one second to the next
    the LiDAR always sees nearly the same walls: when it does not, several seconds in a row, it is not there any more.
    The copy from before is kept meanwhile: that is the map to look for the place on."""
    EVERY_S, OLD_S, AWAY_M = 1.0, 30.0, 1.5      # no look for a while (docking, no LiDAR): a copy this old, or from this far away, says nothing
    LOW, LOOKS = 0.62, 4            # how well the walls fit the copy, so many looks in a row. Simulated: carried 0.25-0.54, nine people round him never below 0.79
    SAME, FAR_M = 0.68, 2.5         # fits so well: the same place as when the copy was made, also seen from this far. After 144 carries 0.59 at most, one look in a turn 0.70
    MIN_PTS, REACH, HOLDS = 80, 5.0, 0.8         # HOLDS: a copy is good for comparing when it shows what he sees now

    def __init__(self):
        self.rng = np.random.RandomState(0)
        self.reset()

    def reset(self):
        self.old = self.grid = self.fit = None
        self.t = self.made = -1e9
        self.at, self.low = None, 0
        self.since = 1e9             # from then on every look fitted the copy before it: nobody carried him since

    def check(self, pts, pose, grid, now):
        """pts, pose: on the map, before they are drawn into it. -> True when it is somewhere else; grid: the map from before."""
        if now - self.t < self.EVERY_S or grid.ground_z is None:
            return False
        self.t = now
        h, r = pts[:, 2] - grid.ground_z, np.hypot(pts[:, 0] - pose[0], pts[:, 1] - pose[1])
        p = pts[(h > 0.15) & (h < 0.75) & (r > 0.5) & (r < 4.0), :2]
        if len(p) < self.MIN_PTS:
            return False
        q = p[self.rng.choice(len(p), 200, replace=False)] if len(p) > 200 else p
        if self.old is not None and now - self.made <= self.OLD_S and math.hypot(pose[0] - self.at[0], pose[1] - self.at[1]) < self.AWAY_M:
            self.fit = self._fits(q, pose)
            if self.fit < self.LOW:
                self.low, self.since = self.low + 1, 1e9
                return self.low >= self.LOOKS
            same = self.fit >= self.SAME
        else:
            same = self.old is not None and now - self.made <= self.OLD_S and math.hypot(pose[0] - self.at[0], pose[1] - self.at[1]) < self.FAR_M and self._fits(q, pose) >= self.SAME
        if not same:
            self.since = now
        self.low = 0
        self._copy(grid, pose, q, now)
        return False

    def _fits(self, q, pose):
        knew = Trust._knew(self.old, q)
        return float(self.old.score(Trust._near(pose), q[knew], q[:0]).max()) if knew.any() else 0.0

    def _copy(self, grid, pose, q, now):
        m = copy_map(grid)
        self.old = None
        if m is None or m["occ"].sum() < MIN_WALLS / 2:
            return
        i, j = int((pose[0] - m["ox"]) / RES), int((pose[1] - m["oy"]) / RES)
        k = int(self.REACH / RES)
        a, b = max(i - k, 0), max(j - k, 0)
        m = dict(occ=m["occ"][a:max(i + k, 1), b:max(j + k, 1)], known=m["known"][a:max(i + k, 1), b:max(j + k, 1)], ox=m["ox"] + a * RES, oy=m["oy"] + b * RES)
        old = Old(m) if m["occ"].any() else None
        if old is not None and float(old.score(np.zeros((1, 3)), q, q[:0])[0]) >= self.HOLDS:      # a map only just begun does not show all of it yet
            self.old, self.grid, self.made, self.at = old, snapshot(grid), now, pose[:2]


class Trust:
    """Is the robot still where it thinks? Compares every second what the LiDAR sees with a copy of the map from a while
    ago. Carried without noticing, or on the wrong old map: the walls stop falling on walls, wherever it walks.
    Only ground that the copy before it knew too is judged: a corner seen once from afar still changes a lot."""
    EVERY_S, NEW_S = 1.0, 40.0
    WALKED_M = 1.0
    PROOF = 8                # looks while moving, none of them a bad fit, until a new copy counts
    FADE = 0.94              # a look
    KNOWS = 0.76             # above everything seen after a carry: he is where he thinks
    LOW, SURE = 0.78, 0.9   # carried away: 0.4-0.68, in place: 0.97, seldom below 0.89 (simulated)

    def __init__(self, proved=None):
        """proved: a map from the disk or one just joined. It is compared with as it is, from the first look on."""
        self.old = self.before = self.grid = self.next = None
        self.moves = 0                               # looks from a new spot, also where there is nothing to compare with
        self.trail = np.zeros((0, 2), np.float32)
        self.t = self.made = -1e9
        self.good_t = -1e9                           # when he last saw what the copy shows
        self.bad, self.fit, self.at, self.looks, self.since, self.total, self.recent = 0.0, None, None, 0, -1e9, 0.0, 1.0
        if proved is not None:
            self.take(proved, -1e9)
            self.before = self.old

    @classmethod
    def doubt(cls, bad, fit):
        """Adds up over 5-13 looks when he was carried, and fades: 0.74 for half a minute, with some crooked walls on the map, is not lost."""
        return max(0.0, cls.FADE * bad + cls.LOW - fit)

    def proved(self):
        """Many looks, from where it walked, and nearly all of them fit."""
        return self.looks >= 30 and self.total / self.looks > 0.85 and self.bad < 0.15

    def take(self, grid, now):
        """This map is right: compare with it from now on."""
        m = copy_map(grid)
        if m is None or m["occ"].sum() < MIN_WALLS:
            return
        self.before, self.old, self.made, self.grid, self.next = self.old, Old(m), now, copy.copy(grid), None
        self.trail = np.array([t[:2] for t in grid.trail], np.float32).reshape(-1, 2)
        for k, v in list(self.grid.__dict__.items()):
            if isinstance(v, np.ndarray):
                setattr(self.grid, k, v.copy())

    def here(self, grid, now):
        """Nobody carried him since the copy fitted (Jump.since): then the copy is crooked and he is not lost. Compare with the map of now."""
        self.take(grid, now)
        self.bad, self.recent, self.good_t = 0.0, 1.0, now

    def _renew(self, grid, now):
        """A newer copy of the map. It waits until the robot moved on and nothing looked wrong: carried just now, the map
        gets redrawn around the wrong place while the robot stands or docks, and such a copy would always fit."""
        good = self.bad < 0.15 and self.recent > 0.85
        if self.next is not None:
            if not good:
                self.next = None
            elif self.moves - self.next[1] >= self.PROOF:
                self.take(self.next[0], now)
        elif good and now - self.made > self.NEW_S and now - self.since > 15.0:
            if self.before is None:                  # nothing to compare with yet
                self.take(grid, now)
                return
            self.next = snapshot(grid), self.moves

    @staticmethod
    def _near(at):
        """Small shifts and turns about the robot."""
        g = np.stack(np.meshgrid((-.16, -.08, 0., .08, .16), (-.16, -.08, 0., .08, .16), np.radians((-5., -2.5, 0., 2.5, 5.)), indexing="ij"), -1).reshape(-1, 3)
        c, s = np.cos(g[:, 2]), np.sin(g[:, 2])
        return np.stack([at[0] + g[:, 0] - (c * at[0] - s * at[1]), at[1] + g[:, 1] - (s * at[0] + c * at[1]), g[:, 2]], 1)

    @staticmethod
    def _knew(o, p):
        i, j = ((p[:, 0] - o.ox) / RES).astype(int), ((p[:, 1] - o.oy) / RES).astype(int)
        ok = (i >= 0) & (j >= 0) & (i < o.occ.shape[0]) & (j < o.occ.shape[1])
        return ok & o.seen[np.where(ok, i, 0), np.where(ok, j, 0)]

    def check(self, pts, pose, grid, now, keep=False):
        """pts, pose: on the map. keep: do not renew the copy (an old map that is not proved yet). -> True when it is lost."""
        if now - self.t < self.EVERY_S or grid.ground_z is None:
            return False
        if now - self.t > 5.0:                       # it did not look for a while (docking): look first, then renew
            self.since = now
        self.t = now
        if not keep:
            self._renew(grid, now)
        if self.before is None or self.at is not None and math.hypot(pose[0] - self.at[0], pose[1] - self.at[1]) < 0.05 and abs(wrap(pose[2] - self.at[2])) < 0.05:
            return False
        self.at, self.moves = tuple(pose[:3]), self.moves + 1
        if len(self.trail) and np.hypot(self.trail[:, 0] - pose[0], self.trail[:, 1] - pose[1]).min() > self.WALKED_M:
            return False                             # it only knows this place from afar: walls it has never seen show up
        h, r = pts[:, 2] - grid.ground_z, np.hypot(pts[:, 0] - pose[0], pts[:, 1] - pose[1])
        p = pts[(h > 0.15) & (h < 0.75) & (r > 0.5) & (r < 4.0), :2]
        ok = self._knew(self.old, p) & self._knew(self.before, p)
        if ok.sum() < 80 or ok.sum() < 0.4 * len(p):                         # new ground: nothing to compare with
            return False
        p = p[ok]
        q = p[np.random.choice(len(p), 200, replace=False)] if len(p) > 200 else p        # left-over drift is not being lost
        self.fit, self.looks = float(self.old.score(self._near(pose), q, q[:0]).max()), self.looks + 1
        self.total += self.fit
        self.recent += 0.3 * (self.fit - self.recent)
        self.bad = self.doubt(self.bad, self.fit)
        if self.fit >= self.KNOWS:
            self.good_t = now
        return self.bad > self.SURE
