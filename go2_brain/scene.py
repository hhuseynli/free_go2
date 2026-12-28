"""What is around Neo, in words a visitor understands: the room and its walls, tables, chairs, plants, people.
All sensors in one picture, in map metres: the LiDAR says where things stand and how big they are, the depth camera
says which of them are people, the object model (spotter.py, optional) gives names. For the app only: nothing here
moves the robot, and the planner does not use it."""
import itertools
import math
import threading
import time

import cv2
import numpy as np

from gridnav import RES, wrap
from memory import Memory, same

POST = 0.24                 # m: thinner than this is a leg or a pole
CHAIR = (0.28, 0.62)        # m between the legs
TABLE = 2.2
FAR = 2.6                   # longer than this inside a room: a wall
FOV, SEES = math.radians(30), 4.0        # the camera surely sees a person here
SIZE = {"table": (1.2, 0.7), "chair": (0.5, 0.5), "sofa": (1.7, 0.8), "plant": (0.45, 0.45), "screen": (1.0, 0.12), "bag": (0.4, 0.25), "animal": (0.5, 0.2), "fridge": (0.6, 0.6)}
MOST = {"bag": .9, "fridge": 1.3, "plant": 1.6, "chair": 1.3}      # m: a shape longer than this is something else (a 1.8 m "bag" was a wall, 2026-12-28)


# ------------------------------------------------------------ the room, from the LiDAR map
def _straight(P, dom):
    """Walls are straight and square: segments within 12 degrees of the room's axes are laid onto them."""
    c, s = math.cos(-dom), math.sin(-dom)
    Q = P @ np.array([[c, s], [-s, c]])
    for k in range(len(Q) - 1):
        d = Q[k + 1] - Q[k]
        a = abs(math.degrees(math.atan2(d[1], d[0]))) % 180
        for ax, off in ((1, min(a, 180 - a)), (0, abs(a - 90))):
            if off < 12:
                Q[k, ax] = Q[k + 1, ax] = (Q[k, ax] + Q[k + 1, ax]) / 2
    return Q @ np.array([[c, -s], [s, c]])


def _runs(on, gap=7, least=6):
    """[(first, last)] of the True stretches of a closed line; short gaps are closed."""
    n = len(on)
    if on.all():
        return [(0, n)]
    if not on.any():
        return []
    start = int(np.argmin(on))                      # begin at a False
    b = np.roll(on, -start)
    out = []
    for k in np.flatnonzero(b):
        if out and k - out[-1][1] <= gap:
            out[-1][1] = int(k)
        else:
            out.append([int(k), int(k)])
    return [(p + start, q + start) for p, q in out if q - p >= least]


def _furniture(walls, dom, free):
    """A wall that steps into the room and comes back to the same line: something stands against it. -> (walls, things)"""
    c, s = math.cos(-dom), math.sin(-dom)
    R, B, out, things = np.array([[c, s], [-s, c]]), np.array([[c, -s], [s, c]]), [], []
    for P in walls:
        Q = P @ R
        i = 0
        while i < len(Q) - 3:
            d = Q[i + 1] - Q[i]
            ax = int(abs(d[1]) > abs(d[0]))                            # the wall runs along this axis
            hit = None
            for j in range(i + 3, min(i + 11, len(Q))):
                e = Q[j] - Q[j - 1]
                if abs(e[ax]) < .08 or abs(e[1 - ax]) > .12 or abs(Q[j][1 - ax] - Q[i][1 - ax]) > .22 or np.sign(e[ax]) != np.sign(d[ax]) or abs(d[ax]) < .08 or abs(d[1 - ax]) > .12:
                    continue
                M = Q[i + 1:j]
                lo, hi = M.min(0), M.max(0)
                mid = (lo + hi) / 2 @ B
                if .3 < hi[ax] - lo[ax] < 2.8 and .2 < hi[1 - ax] - lo[1 - ax] < 1.3 and not free(*mid):
                    hit = (j, lo, hi, mid)
            if hit is None:
                i += 1
                continue
            j, lo, hi, mid = hit
            things.append(dict(k="object", x=mid[0], y=mid[1], a=dom + ax * math.pi / 2, l=hi[ax] - lo[ax], w=hi[1 - ax] - lo[1 - ax]))
            Q = np.vstack([Q[:i + 1], Q[j:]])
        lo, hi = Q.min(0), Q.max(0)
        L, S = sorted(hi - lo, reverse=True)
        if np.hypot(*np.diff(Q, axis=0).T).sum() < .5:                     # a crumb of something he saw one corner of
            continue
        if len(Q) > 2 and L < 2.7 and .3 < S < 1.3:                       # the front of something: a sofa the wall is not connected to
            mid = (lo + hi) / 2 @ B
            if not free(*mid):
                w = hi - lo
                things.append(dict(k="object", x=mid[0], y=mid[1], a=dom + (math.pi / 2 if w[1] > w[0] else 0.0), l=float(L), w=float(S)))
                continue
        for W in _fronts(Q, free, B, dom, things):
            out.append(W @ B)
    return out, things


def _fronts(Q, free, B, dom, things):
    """Side, front, side, with something behind it that he cannot walk into: a sofa or a plant whose outline runs on into
    the wall because he has not seen the gap behind it. It is taken out of the wall. -> what is left of the wall"""
    S = Q[:1].tolist()                                                     # without the small cut corners
    for k in range(1, len(Q)):
        if k < len(Q) - 1 and math.hypot(*(Q[k] - S[-1])) < .2:
            d = Q[k + 1] - Q[k]
            S[-1] = [S[-1][0], Q[k][1]] if abs(d[0]) > abs(d[1]) else [Q[k][0], S[-1][1]]
        else:
            S.append(Q[k].tolist())
    S = np.array(S)
    for i in range(len(S) - 3):
        a, b, c = np.diff(S[i:i + 4], axis=0)
        ax = int(abs(b[1]) > abs(b[0]))
        if abs(b[1 - ax]) > .15 or not .4 < abs(b[ax]) < 2.8 or any(abs(v[ax]) > .15 or not .3 < abs(v[1 - ax]) < 1.4 for v in (a, c)) or a[1 - ax] * c[1 - ax] > 0:
            continue
        lo, hi = S[i:i + 4].min(0), S[i:i + 4].max(0)
        mid = (lo + hi) / 2 @ B
        if free(*mid):
            continue
        things.append(dict(k="object", x=mid[0], y=mid[1], a=dom + ax * math.pi / 2, l=hi[ax] - lo[ax], w=hi[1 - ax] - lo[1 - ax]))
        left, right = S[:i + 1], S[i + 3:]
        slant = lambda p, q: math.hypot(*(p - q)) < .5 or math.hypot(*(p - q)) < .9 and min(abs(p - q)) > .1
        while len(left) > 1 and slant(left[-1], left[-2]):                 # the edge of what he has not seen is not a wall
            left = left[:-1]
        while len(right) > 1 and slant(right[0], right[1]):
            right = right[1:]
        return [w for p in (left, right) if len(p) > 1 for w in _fronts(p, free, B, dom, things)]
    return [Q]


def room(grid, pose):
    """{"floor": polygon, "walls": [polyline], "things": [{"k", "x", "y", "a", "l", "w"}]}, or None without a map."""
    if grid.ox is None or pose is None or not grid.known.any():
        return None
    ks, js = np.where(grid.known.any(1))[0], np.where(grid.known.any(0))[0]
    i0, j0, i1, j1 = max(ks[0] - 4, 0), max(js[0] - 4, 0), ks[-1] + 5, js[-1] + 5
    occ = grid.ev[i0:i1, j0:j1] >= grid.OCC_T
    free = (grid.known[i0:i1, j0:j1] & ~occ).astype(np.uint8)
    lab = cv2.connectedComponents(free, connectivity=4)[1]
    pi, pj = grid.cell(pose[0], pose[1])
    near = lab[max(pi - i0 - 3, 0):pi - i0 + 4, max(pj - j0 - 3, 0):pj - j0 + 4]
    near = near[near > 0]
    if not near.size:
        return None
    here = (lab == np.bincount(near).argmax()).astype(np.uint8)        # the place Neo is in; shreds seen through gaps are not
    here = cv2.morphologyEx(here, cv2.MORPH_OPEN, np.ones((3, 3), np.uint8))
    cs = cv2.findContours(here, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]
    if not cs:
        return None
    edge = max(cs, key=cv2.contourArea)

    def m(p):                                                          # contour points (column, row) -> map metres
        p = np.asarray(p, np.float64).reshape(-1, 2)
        return np.stack([grid.ox + (i0 + p[:, 1] + .5) * RES, grid.oy + (j0 + p[:, 0] + .5) * RES], 1)
    fat = cv2.dilate(occ.astype(np.uint8), np.ones((5, 5), np.uint8))
    e = edge.reshape(-1, 2)
    runs = _runs(fat[e[:, 1], e[:, 0]] > 0)
    if runs == [(0, len(e))]:                                          # walls all around
        c = m(cv2.approxPolyDP(edge, 1.8, True))
        rough = [np.vstack([c, c[:1]])]
    else:
        rough = [cv2.approxPolyDP(np.take(e, range(p, q + 1), 0, mode="wrap").reshape(-1, 1, 2), 1.8, False) for p, q in runs]
        rough = [m(r) for r in rough if len(r) > 1]
    h = np.zeros(90)                                                   # the direction most walls have
    for P in rough:
        for d in np.diff(P, axis=0):
            h[int(math.degrees(math.atan2(d[1], d[0]))) % 90] += math.hypot(*d)
    h = sum(np.roll(h, k) for k in (-2, -1, 0, 1, 2))
    top, num, den = int(np.argmax(h)), 0.0, 1e-9
    for P in rough:
        for d in np.diff(P, axis=0):
            a, l = math.degrees(math.atan2(d[1], d[0])) - top, math.hypot(*d)
            a = (a + 45) % 90 - 45
            if abs(a) < 6 and l > .5:
                num, den = num + l * a, den + l
    dom = math.radians(top + num / den)
    walls = [_straight(P, dom) for P in rough]
    if runs == [(0, len(e))]:
        walls[0][-1] = walls[0][0]
    for k in range(len(walls)):                                        # a corner with a small gap is still a corner
        a, b = walls[k], walls[(k + 1) % len(walls)]
        if len(walls) > 1 and 0 < math.hypot(*(a[-1] - b[0])) < .4:
            walls[k] = np.vstack([a, b[:1]])

    def free_at(x, y, r=1):                                            # floor that he can walk to: not what he sees inside a hollow outline
        i, j = int((x - grid.ox) / RES) - i0, int((y - grid.oy) / RES) - j0
        a = here[max(i - r, 0):i + r + 1, max(j - r, 0):j + r + 1]
        return bool(a.size and a.all())
    walls, against = _furniture(walls, dom, free_at)

    inside = np.zeros(occ.shape, np.uint8)
    cv2.drawContours(inside, [edge], -1, 1, -1)
    rim = np.zeros(occ.shape, np.uint8)
    cv2.polylines(rim, [edge], True, 1, 3)
    n, lb, st, _ = cv2.connectedComponentsWithStats(cv2.morphologyEx(occ.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((3, 3), np.uint8)) * inside, connectivity=8)
    posts, things = [], []
    for k in range(1, n):
        q = np.argwhere(lb == k)
        if len(q) < 2 or rim[q[:, 0], q[:, 1]].any():
            continue
        (cx, cy), (l, w), a = cv2.minAreaRect(q.astype(np.float32))
        x, y, l, w, a = grid.ox + (i0 + cx + .5) * RES, grid.oy + (j0 + cy + .5) * RES, (l + 1) * RES, (w + 1) * RES, math.radians(a)
        if max(l, w) <= POST:
            posts.append((x, y))
        elif max(l, w) > FAR:
            c = cv2.findContours((lb == k).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0][0]
            c = m(cv2.approxPolyDP(c, 1.8, True))
            walls.append(np.vstack([c, c[:1]]))
        else:
            things.append(dict(k="object", x=x, y=y, a=a, l=l, w=w))
    for t in against:                                                  # the floor goes on under it
        b = cv2.boxPoints((((t["x"] - grid.ox) / RES - i0, (t["y"] - grid.oy) / RES - j0), (t["l"] / RES + 1, t["w"] / RES + 1), math.degrees(t["a"])))
        cv2.fillPoly(inside, [np.round(b[:, ::-1]).astype(np.int32)], 1)
    soft = cv2.morphologyEx(inside, cv2.MORPH_OPEN, cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (13, 13)))      # rays through gaps leave spikes: not a floor plan
    cs = cv2.findContours(soft if soft.any() else inside, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)[0]
    edge = max(cs, key=cv2.contourArea)
    return dict(floor=m(cv2.approxPolyDP(edge, 1.8, True)), walls=walls, things=things + against + legs(posts, seen=free_at), dom=dom, seen=free_at)


def legs(posts, tol=0.13, seen=lambda x, y: True):
    """Four thin posts in a rectangle are the legs of a chair or a table. Three are enough for a chair, and for a table
    when the place of the fourth has not been seen yet."""
    P, out, used = np.array(posts, float).reshape(-1, 2), [], set()
    found = []
    D = np.hypot(P[:, None, 0] - P[None, :, 0], P[:, None, 1] - P[None, :, 1])
    near = [np.flatnonzero((D[i] > CHAIR[0]) & (D[i] < TABLE)).tolist() for i in range(len(P))]
    for i, j, k in ((i, j, k) for i in range(len(P)) for j, k in itertools.combinations(near[i][:14], 2)):       # the right angle is at i
        a, b = P[j] - P[i], P[k] - P[i]
        l, w = math.hypot(*a), math.hypot(*b)
        if min(l, w) < CHAIR[0] or max(l, w) > TABLE or abs(a @ b) / (l * w) > (.24 if max(l, w) <= CHAIR[1] else .12):
            continue
        d = np.hypot(*(P - (P[j] + P[k] - P[i])).T)
        small = max(l, w) <= CHAIR[1]
        four = int(np.argmin(d)) if d.min() < tol + .06 * small else None
        if four is None and not small:                                 # three: only a clean corner that stands alone. People who walk by leave traces
            u = (P - P[i]) @ np.stack([a / l, b / w], 1)
            extra = ((u > -.4) & (u < np.array([l, w]) + .4)).all(1).sum() - 3
            if min(l, w) < .5 or extra or abs(a @ b) / (l * w) > .06 or seen(*(P[j] + P[k] - P[i])):
                continue
        found.append((four is None, l + w, {i, j, k} | ({four} if four is not None else set()), i, j, k, l, w, a))
    for _, _, ids, i, j, k, l, w, a in sorted(found, key=lambda q: q[:2]):
        if ids & used:
            continue
        used |= ids
        c = (P[j] + P[k]) / 2
        out.append(dict(k="chair" if max(l, w) <= CHAIR[1] else "table", x=c[0], y=c[1], a=math.atan2(a[1], a[0]), l=l + .06, w=w + .06))
    return out + [dict(k="post", x=x, y=y, a=0.0, l=.08, w=.08) for n, (x, y) in enumerate(posts) if n not in used]


# ------------------------------------------------------------ people
class People:
    """The camera says who is a person and where. When Neo turns away, the LiDAR keeps the place for a while."""

    NAME_S, APART, JUMP = 2.0, 1.2, 0.7      # a name lasts this long without a picture of its owner; nobody else this close, m; a step from one picture to the next, m

    def __init__(self):
        self.t, self.n, self.list = None, 0, []

    def _beside(self, p, people):
        """Is somebody else so close that the two could be mixed up?"""
        return any(q is not p and q["hits"] >= 2 and math.hypot(q["fx"] - p["fx"], q["fy"] - p["fy"]) < self.APART for q in people)

    def name(self, now, name, x, y):
        """The face of name was recognised just now, on somebody at x, y. Only when it can be nobody else. -> True: he has the name now"""
        near = [p for p in self.list if p["hits"] >= 3 and now - p["seen"] < .5 and not p.get("robot") and math.hypot(p["fx"] - x, p["fy"] - y) < .8]
        if len(near) != 1 or self._beside(near[0], self.list):
            return False
        for p in self.list:
            if p.get("name") == name:
                del p["name"]
        near[0]["name"] = name
        return True

    def update(self, now, pose, seen, seen_new, pts):
        """seen: [(x, y, hand raised or None when the arms are not in the picture, robot or not or None)] in map metres from this camera picture; pts: (N,2) LiDAR points now, map metres."""
        dt = 0.1 if self.t is None else min(1.0, max(0.0, now - self.t))
        self.t = now
        if seen_new:
            left = list(self.list)
            for x, y, hand, *kind in seen:
                p = min(left, key=lambda q: math.hypot(q["fx"] - x, q["fy"] - y), default=None)
                if p is not None and math.hypot(p["fx"] - x, p["fy"] - y) < 0.9:
                    left.remove(p)
                    if math.hypot(p["fx"] - x, p["fy"] - y) > self.JUMP:             # is that still the same one?
                        p.pop("name", None)
                    self._measure(p, x, y, now)
                    p["hits"] += 1
                else:
                    self.n += 1
                    p = dict(id=self.n, x=x, y=y, fx=x, fy=y, vx=0.0, vy=0.0, tm=now, v=0.0, a=math.atan2(pose[1] - y, pose[0] - x), hits=1, walks=False, fast=0, up=0.0)
                    self.list.append(p)
                p.update(seen=now, near=now)
                if kind and kind[0] is not None:
                    p["robot"] = kind[0]
                if hand is not None:
                    p["arms"] = now
                if hand is not None or now - p.get("arms", -1e9) > 1.0:
                    p["up"] += (float(bool(hand)) - p["up"]) * .45
        for p in self.list:
            self._show(p, dt)
            if now - p["seen"] < .4:
                continue
            p["up"] *= .9
            # out of the camera's view: the LiDAR follows the legs, also when they walk
            t = min(1.0, max(0.0, now - p["tm"]))
            px, py = p["fx"] + p["vx"] * t, p["fy"] + p["vy"] * t
            c = pts[np.hypot(pts[:, 0] - px, pts[:, 1] - py) < .5] if len(pts) else pts
            if len(c) >= 3 and t >= .08:
                m = np.median(c, axis=0)
                c = c[np.hypot(*(c - m).T) < .35]
                u = m - pose[:2]
                m = c.mean(0) + .08 * u / max(float(np.hypot(*u)), .3)               # it sees the near side of the legs
                p["near"] = now
                self._measure(p, float(m[0]), float(m[1]), now, .3)
            elif t > .5:
                p["vx"], p["vy"] = p["vx"] * .8, p["vy"] * .8
        keep = []
        for p in self.list:
            r, b = math.hypot(p["fx"] - pose[0], p["fy"] - pose[1]), wrap(math.atan2(p["fy"] - pose[1], p["fx"] - pose[0]) - pose[2])
            looks = abs(b) < FOV and .6 < r < SEES
            there = now - p["near"] < (.8 if looks else 1.3) or not looks and now - p.get("kept", -1e9) < 2.5                    # the LiDAR still has something at this place
            wait = 1.2 if p["hits"] < 3 or not there else (30.0 if looks else 60.0) * (10 if p.get("robot") else 1)      # a robot on its chair stays there
            if now - p["seen"] <= max(wait, 1.2):
                keep.append(p)
        for p in keep:                                                     # he leaves the picture, or somebody comes so close that the two could be mixed up: no name any more
            if "name" in p and (now - p["seen"] > self.NAME_S or p.get("robot") or self._beside(p, keep)):
                del p["name"]
        keep.sort(key=lambda p: p["id"])
        self.list = []
        for p in keep:                                                     # nobody stands in somebody
            o = next((q for q in self.list if math.hypot(q["fx"] - p["fx"], q["fy"] - p["fy"]) < .42), None)
            if o is None:
                self.list.append(p)
            else:
                o.update(seen=max(o["seen"], p["seen"]), near=max(o["near"], p["near"]), hits=max(o["hits"], p["hits"]))

    @staticmethod
    def _measure(p, x, y, now, gain=.38):
        """Position and speed from noisy distances: the depth of a person jumps by 10-20 cm from picture to picture."""
        dt = min(1.0, max(.05, now - p["tm"]))
        p["tm"] = now
        px, py = p["fx"] + p["vx"] * dt, p["fy"] + p["vy"] * dt
        rx, ry = x - px, y - py
        p["fx"], p["fy"] = px + gain * rx, py + gain * ry
        k = gain * .22 / max(dt, .15)
        p["vx"], p["vy"] = p["vx"] + k * rx, p["vy"] + k * ry
        v = math.hypot(p["vx"], p["vy"])
        p["fast"] = p["fast"] + 1 if v > .34 else 0
        if p["fast"] >= 2:
            p["walks"] = True
        elif v < .2:
            p["walks"] = False

    @staticmethod
    def _show(p, dt):
        """What the app gets: somebody who stands, stands still. Only a real walk moves and turns the figure."""
        ex, ey = p["fx"] - p["x"], p["fy"] - p["y"]
        e, v = math.hypot(ex, ey), math.hypot(p["vx"], p["vy"])
        if p["walks"]:
            g = 1 - math.exp(-7 * dt)
            p["x"], p["y"] = p["x"] + p["vx"] * dt + ex * g, p["y"] + p["vy"] * dt + ey * g
            turn = wrap(math.atan2(p["vy"], p["vx"]) - p["a"])
            p["a"] = wrap(p["a"] + max(-3.0 * dt, min(3.0 * dt, turn * min(1.0, 5 * dt))))
            p["v"] += (v - p["v"]) * min(1.0, 4 * dt)
        else:
            step = 0.0 if e < .12 else min(e - .1, (.12 if e < .5 else .8) * dt)      # slowly to the average, no steps on the spot
            if e > 0:
                p["x"], p["y"] = p["x"] + ex / e * step, p["y"] + ey / e * step
            p["v"] = 0.0

    def show(self):
        return [dict(id=p["id"], x=round(p["x"], 2), y=round(p["y"], 2), a=round(p["a"], 2), v=round(p["v"], 2), hand=p["up"] > .5, **({"robot": True} if p.get("robot") else {}), **({"name": p["name"]} if "name" in p else {})) for p in self.list if p["hits"] >= 3]


def inside(p, t, more=.05):
    """Is the point p on the footprint of t?"""
    c, s, u, v = math.cos(t["a"]), math.sin(t["a"]), p["x"] - t["x"], p["y"] - t["y"]
    return abs(c * u + s * v) < t["l"] / 2 + more and abs(c * v - s * u) < t["w"] / 2 + more


# ------------------------------------------------------------ names from the object model
class Names:
    """Remembers what the camera called the things at a place. Three looks before the name counts, or two when the model was very sure."""
    LOOKS = 3

    def __init__(self):
        self.list = []

    def add(self, now, kind, x, y, wide=0.0, strong=False, cut=False):
        """strong: a look that counts twice. cut: only a part of it is in the picture. That keeps a name alive, but makes and changes none.
        wide: how wide it looked, m. Chairs and sofas are told apart by that: the model mixes them up."""
        k = 2 if strong else 1
        sofa = k if kind == "sofa" else 0
        kind = "seat" if kind in ("chair", "sofa") else kind
        if kind in MOST and wide > MOST[kind]:
            return
        near = [s for s in self.list if s["k"] == kind and math.hypot(s["x"] - x, s["y"] - y) < (.9 if kind in ("seat", "table") else .6)]
        if near:
            s = min(near, key=lambda q: math.hypot(q["x"] - x, q["y"] - y))
            if not cut and s["at"] == now and math.hypot(s["x"] - x, s["y"] - y) > .45:
                near = []                                                  # two chairs side by side in one picture are two things, not two looks
        if near:
            if cut or s["at"] == now:
                s["t"] = now
                return
            g = 1.0 / min(s["n"] + 1, 8)
            s.update(x=s["x"] + g * (x - s["x"]), y=s["y"] + g * (y - s["y"]), n=min(s["n"] + k, 30), t=now, at=now, w=max(wide, s["w"] * .98), sofa=s["sofa"] + sofa)
        elif not cut:
            self.list = (self.list + [dict(k=kind, x=x, y=y, n=k, t=now, at=now, w=wide, sofa=sofa)])[-80:]
        self.list = [s for s in self.list if s["n"] >= self.LOOKS or now - s["t"] < 30]

    def fade(self, now, spots):
        """Where he sees something else now, the old name wears off. spots: [(kind, x, y)] of this look, already added."""
        for s in self.list:
            if s["t"] != now and any(math.hypot(s["x"] - x, s["y"] - y) < .4 for _, x, y in spots):
                s["n"] -= 1
        self.list = [s for s in self.list if s["n"] > 0]

    def forget(self, kind, x, y):
        self.list = [s for s in self.list if not (same("chair" if s["k"] == "seat" else s["k"], kind) and math.hypot(s["x"] - x, s["y"] - y) < .6)]

    def onto(self, things, walls=(), dom=0.0, free=lambda x, y: False):
        """The names on the shapes of the LiDAR; what the LiDAR has no shape for stands there in its usual size."""
        things, extra = [dict(t) for t in things], []

        def near(t, s):
            return math.hypot(t["x"] - s["x"], t["y"] - s["y"]) < .35 + max(t["l"], t["w"]) / 2
        for s in sorted((s for s in self.list if s["n"] >= self.LOOKS), key=lambda q: -q["n"]):
            if s["k"] == "animal" and time.monotonic() - s["t"] > 3:       # it walks about
                continue
            t = min((t for t in things if not t.get("named") and max(t["l"], t["w"]) <= MOST.get(s["k"], 99)), key=lambda q: math.hypot(q["x"] - s["x"], q["y"] - s["y"]), default=None)
            if s["k"] == "seat":
                s = dict(s, k="sofa" if (t is not None and near(t, s) and max(t["l"], t["w"]) > 1.15 and (s["w"] > 1.15 or s["sofa"] > s["n"] / 3)) or (t is None or not near(t, s)) and (s["w"] > 1.15 or s["w"] > .8 and s["sofa"] > s["n"] / 2) else "chair", sofa=s["sofa"])
            if t is not None and math.hypot(t["x"] - s["x"], t["y"] - s["y"]) < .35 + max(t["l"], t["w"]) / 2 and (t["k"] != "table" or s["k"] in ("table", "chair")):
                t["named"] = True
                if t["k"] == "table" and s["k"] == "chair":
                    continue
                t["k"] = s["k"]
                L, W = SIZE[s["k"]]
                if t["w"] > t["l"]:
                    t["l"], t["w"], t["a"] = t["w"], t["l"], t["a"] + math.pi / 2
                t["l"], t["w"] = max(t["l"], .7 * L), max(t["w"], .7 * W)      # the LiDAR sees only its front
            elif not any(inside(s, q) for q in things if q["k"] not in ("object", "post", "table")) and not any(math.hypot(q["x"] - s["x"], q["y"] - s["y"]) < (1.3 if q["k"] == "sofa" and s["k"] in ("sofa", "chair") else .5) for q in things + extra) and \
                    not all(free(s["x"] + i, s["y"] + j) for i, j in ((0, 0), (.25, 0), (-.25, 0), (0, .25), (0, -.25))):      # the LiDAR looks right through it: a mistake
                extra.append(dict(k=s["k"], x=s["x"], y=s["y"], a=0.0, l=SIZE[s["k"]][0], w=SIZE[s["k"]][1], named=True, sofa=s["sofa"]))
        seats = [t for t in extra if t["k"] in ("chair", "sofa")]
        for a, b in itertools.combinations(seats, 2):                  # both ends of one sofa
            q = _nearest(walls, a["x"], a["y"])
            if a in extra and b in extra and a["sofa"] + b["sofa"] and .5 < math.hypot(a["x"] - b["x"], a["y"] - b["y"]) < 1.8 and q is not None and q[2] < 1.6:
                extra.remove(b)
                a.update(k="sofa", x=(a["x"] + b["x"]) / 2, y=(a["y"] + b["y"]) / 2, l=SIZE["sofa"][0], w=SIZE["sofa"][1])
        for t in things + extra:                                       # a sofa stands with its back to the wall
            if t["k"] == "sofa":
                q = _nearest(walls, t["x"], t["y"], 1.5) or _nearest(walls, t["x"], t["y"])
                if q is not None and q[2] < 2.0:
                    a, step = (t["a"], math.pi) if t not in extra else (dom, math.pi / 2)
                    t["a"] = a + step * round(wrap(math.atan2(q[0] - t["x"], t["y"] - q[1]) - a) / step)
        return things + extra


def _nearest(walls, x, y, least=0.0):
    """(x, y, distance) of the nearest point of the walls. least: only straight pieces this long."""
    best = None
    for P in walls:
        for a, b in zip(P, P[1:]):
            d = b - a
            if math.hypot(*d) < least:
                continue
            k = min(1.0, max(0.0, float(((x - a[0]) * d[0] + (y - a[1]) * d[1]) / max(d @ d, 1e-9))))
            q = a + k * d
            r = math.hypot(q[0] - x, q[1] - y)
            if best is None or r < best[2]:
                best = (float(q[0]), float(q[1]), r)
    return best


# ------------------------------------------------------------ a picture that stands still
def _off(P, Q):
    """How far the corners of the lines P are from the lines Q, m."""
    if not len(P):
        return 0.0
    p, legs = np.vstack(P), [(q[:-1], np.diff(q, axis=0)) for q in Q if len(q) > 1]
    if not legs:
        return 9.0
    a, d = (np.vstack(q) for q in zip(*legs))
    k = np.clip(((p[:, None] - a) * d).sum(2) / np.maximum((d * d).sum(1), 1e-9), 0, 1)      # all at once: one by one this took 0.5 s of every second on Neo (2026-12-28)
    return float(np.hypot(*np.moveaxis(p[:, None] - a - k[..., None] * d, 2, 0)).min(1).max())


class Steady:
    """The LiDAR map trembles at its limits: on 2026-12-26 an object came and went and a post hopped by 3 cm, in 33 of 40 looks,
    while Neo lay still in an empty room. So a shape, once found (Scene._sure), goes only after several looks without it, and moves only
    when it is worth it. What memory.py knows of is steady already."""
    GOES, EMPTY, OTHER = 15, 4, 6                # looks: missing until it goes / the same when he sees floor there / until it is called something else
    MOVE_M, LINE_M, LINES, LONG = .12, .15, 4, 20   # m, less than this is no move / the same for walls and floor / looks with the same new outline until it counts / until any does

    def __init__(self):
        self.list, self.lines, self.next, self.odd, self.same = [], None, None, 0, 0

    def things(self, now, known, free, people=()):
        """now: shapes of this look. known: what the memory shows. free(x, y): empty floor. people: [(x, y)]"""
        left, pair = list(range(len(now))), {}
        for _, i, j in sorted((math.hypot(t["x"] - o["mean"]["x"], t["y"] - o["mean"]["y"]) + .15 * (t["k"] != o["k"]), i, j) for i, o in enumerate(self.list) for j, t in enumerate(now)
                              if math.hypot(t["x"] - o["mean"]["x"], t["y"] - o["mean"]["y"]) < max(.3, .35 * max(o["l"], t["l"]))):      # the closest pairs first: a post beside a box stays the post
            if i not in pair and j in left:
                pair[i] = now[j]
                left.remove(j)
        for i, o in enumerate(self.list):
            t = pair.get(i)
            if t is None:
                o["miss"] += 1 if o["k"] != "table" else self.GOES            # _keep has looked for its legs already
                o["bare"] = o["bare"] + 1 if all(free(o["x"] + u * o["l"], o["y"] + v * o["l"]) for u, v in ((0, 0), (.3, 0), (-.3, 0), (0, .3), (0, -.3))) else 0
                continue
            o.update(n=o["n"] + 1, miss=0, bare=0)
            o["new"] = o["new"] + 1 if t["k"] != o["k"] else 0
            g = 1.0 / min(o["n"], 8)
            for k in o["mean"]:
                o["mean"][k] += g * (t[k] - o["mean"][k])
            m = o["mean"]
            if o["new"] >= self.OTHER:
                o.update({k: t[k] for k in "kxyalw"}, new=0, mean={k: t[k] for k in "xylw"})
            elif math.hypot(m["x"] - o["x"], m["y"] - o["y"]) > self.MOVE_M or max(abs(m["l"] - o["l"]), abs(m["w"] - o["w"])) > .2:
                o.update(m, a=t["a"])
        self.list += [dict({k: t[k] for k in "kxyalw"}, n=1, miss=0, bare=0, new=0, mean={k: t[k] for k in "xylw"}) for t in (now[j] for j in left)]
        self.list = [o for o in self.list if o["miss"] < self.GOES and o["bare"] < self.EMPTY]
        big = known + [o for o in self.list if o["k"] not in ("object", "post")]
        return [{k: o[k] for k in "kxyalw"} for o in self.list if not any(q is not o and inside(o, q, .12) for q in big)
                and not (o["miss"] and any(math.hypot(o["x"] - x, o["y"] - y) < .6 for x, y in people))]

    def _like(self, a, b):
        """Are the two rooms, (floor, walls), the same but for the trembling?"""
        F, G = ([np.vstack([q[0], q[0][:1]])] for q in (a, b))
        return max(_off(F, G), _off(G, F), _off(a[1], b[1]), _off(b[1], a[1])) < self.LINE_M

    def outline(self, floor, walls):
        """The room as shown: the old lines, until the new ones are really different and stay so."""
        now = floor, walls
        if self.lines is None or self._like(now, self.lines):
            self.lines, self.next, self.odd = self.lines or now, None, 0
            return self.lines
        self.odd += 1
        self.same = self.same + 1 if self.next is not None and self._like(now, self.next) else 1
        self.next = now
        if self.same >= self.LINES or self.odd >= self.LONG:
            self.lines, self.next, self.odd = now, None, 0
        return self.lines


# ------------------------------------------------------------ everything together
class Scene:
    CALL_S = 1.0                # s: so long a recognised face waits for its person in the picture
    EVERY = 1.0                 # s between two looks at the map: walls do not run

    def __init__(self, memory=None):
        self.lock = threading.Lock()
        self.version = -1
        self.memory = memory or Memory()                                  # what he knows of also when he does not see it now
        self.people, self.names, self.tables, self.known, self.empty, self.solid, self.stays = People(), Names(), [], [], set(), [], []
        self.steady = Steady()
        self.called = None                                                # (when, name, x, y): recognised, but not found among the people yet
        self.room, self.key, self.t, self.cam_t, self.front_t, self.spot_t, self.made = None, 0, -1e9, None, None, None, None

    def clear(self):
        with self.lock:
            self._clear()

    def _clear(self):
        self.people, self.names, self.room, self.t, self.tables, self.known, self.empty, self.solid, self.stays = People(), Names(), None, -1e9, [], [], set(), [], []
        self.version, self.called, self.steady = -1, None, Steady()

    def call(self, now, name, x, y):
        """A face was recognised just now, on the person at x, y (map metres), the only one in the picture."""
        with self.lock:
            self.called = now, name, x, y

    def named(self):
        """Has somebody a name now, or gets one? In memory only, and gone when that person leaves the picture."""
        with self.lock:
            return self.called is not None or any("name" in p for p in self.people.list)

    def rename(self, name, new=None):
        """new None: this person was deleted."""
        with self.lock:
            if self.called is not None and self.called[1] == name:
                self.called = None
            for p in self.people.list:
                if p.get("name") == name:
                    if new:
                        p["name"] = new
                    else:
                        del p["name"]

    @staticmethod
    def at(pose, fwd, left):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        return pose[0] + c * fwd - s * left, pose[1] + s * fwd + c * left

    def look(self, now, grid, pts=None, snap=None, cam_x=0.3, spots=None, was=None):
        """pts: LiDAR obstacles now, robot coordinates. snap: camera_worker's last picture. spots: spotter's last result.
        was(time): where Neo stood when a picture was taken. While he turns, 0.15 s late means somebody jumps by 20 cm."""
        with self.lock:
            pose = grid.pose
            if pose is None:
                return None
            if grid.version < self.version:                                # a new map without a word: another odometry has other numbers
                self._clear()
                self.memory.lost(keep=False)
            self.version = grid.version
            if pts is not None and len(pts):
                p = np.asarray(pts, float)[:, :2]
                p = p[np.hypot(p[:, 0], p[:, 1]) < 6]
                if len(p) > 6000:
                    p = p[::len(p) // 6000 + 1]
                w = np.stack(self.at(pose, p[:, 0], p[:, 1]), 1)
            else:
                w = np.zeros((0, 2))
            seen, new = [], False
            top, front = (self._newest(snap, k) for k in ("seen", "front"))
            if top is not None and top["t"] != self.cam_t:
                self.cam_t, new = top["t"], True
                seen = self._places(top, pose, was, cam_x)
            if front is not None and front["t"] != self.front_t:          # who the front camera sees: further away, or small
                self.front_t, new = front["t"], True
                seen = self._both(seen, self._places(front, pose, was, cam_x))
            if self.room is not None and seen:                             # nobody stands in the wall: that was the distance of something behind
                f = self.room["floor"].astype(np.float32).reshape(-1, 1, 2)
                seen = [q for q in seen if cv2.pointPolygonTest(f, (float(q[0]), float(q[1])), True) > -.15]
            self.people.update(now, pose, seen, new, self._loose(w))
            if self.called is not None and (self.people.name(now, *self.called[1:]) or not 0 <= now - self.called[0] < self.CALL_S):
                self.called = None
            if spots is not None and spots["t"] != self.spot_t:
                self.spot_t = spots["t"]
                L = [(q[0], self.at(spots["pose"] or pose, cam_x + q[2] + SIZE[q[0]][1] / 2, q[2] * math.tan(q[1])), q[3:]) for q in spots["list"]]
                for k, at, how in sorted(L, key=lambda q: q[2][2]):        # how: wide, strong, cut. The whole ones first
                    self.names.add(now, k, *at, *how)
                self.names.fade(now, [(k,) + at for k, at, how in L if not how[2]])
            if now - self.t >= self.EVERY:
                self.t, r = now, room(grid, pose)
                if r is not None:
                    self.room = r
                    for p in self.people.list:                             # behind his back the LiDAR is blind too: what stood there on the map still stands there
                        if p["v"] == 0 and now - p["seen"] < (400 if p.get("robot") else 40) and any(t["k"] in ("object", "post") and math.hypot(t["x"] - p["x"], t["y"] - p["y"]) < .45 for t in r["things"]):
                            p["kept"] = now
                    r["things"] = self._stay(self._keep(self._sure(r["things"], w), r["seen"]), r["seen"])
                    self._floor(r)
                    things = self._no_people(self.names.onto(r["things"], r["walls"], r["dom"], r["seen"]))
                    things = self.memory.look(now, things, pose, r["seen"], len(w) > 0, [(p["x"], p["y"]) for p in self.people.list if p["hits"] >= 2])
                    for o in self.memory.gone:
                        self.names.forget(o["k"], o["x"], o["y"])
                    mine = {(o["k"], o["x"], o["y"]) for o in self.memory.things}
                    known = [t for t in things if (t["k"], t["x"], t["y"]) in mine]
                    people = [(p["x"], p["y"]) for p in self.people.list if p["hits"] >= 2]
                    things = self.steady.things([t for t in things if (t["k"], t["x"], t["y"]) not in mine], known, r["seen"], people) + known
                    floor, walls = self.steady.outline(r["floor"], r["walls"])
                    out = dict(floor=np.round(floor, 2).tolist(), walls=[np.round(q, 2).tolist() for q in walls],
                               things=[dict(k=t["k"], **{n: round(float(t[n]), 2) for n in ("x", "y", "a", "l", "w")}) for t in things])
                    if out != self.made:
                        self.made, self.key = out, self.key + 1
            return pose

    @staticmethod
    def _newest(snap, key):
        """The newest look of one camera, {"t", "list"}, not older than a second. The app asks less often than the pictures come."""
        q = snap.get(key) if snap is not None else None
        if isinstance(q, list):
            q = {"t": snap["t"], "list": q}
        return q if q is not None and snap["t"] - q["t"] < 1.0 else None

    def _places(self, look, pose, was, cam_x):
        """-> [(x, y, hand raised, True for a robot, None when that is not known)] on the map."""
        then = (was(look["t"]) if was is not None else None) or pose
        return [self.at(then, cam_x + q[1], q[1] * math.tan(q[0])) + (q[2], q[3] if len(q) > 3 else None) for q in look["list"] if q[1] is not None and q[1] < 6]

    @staticmethod
    def _both(top, front):
        """Everybody once. The front camera cuts the arms off: a hand it does not see is no hand that went down (None)."""
        left = [(x, y, h or None, k) for x, y, h, k in front]
        for i, p in enumerate(top):
            q = min(left, key=lambda q: math.hypot(q[0] - p[0], q[1] - p[1]), default=None)
            if q is not None and math.hypot(q[0] - p[0], q[1] - p[1]) < .7:
                left.remove(q)
                top[i] = p[:2] + (p[2] or q[2] or False, p[3] if p[3] is not None else q[3])
        return top + left

    def _loose(self, pts):
        """LiDAR points that can be somebody's legs: not the furniture and the walls. A chair must not keep a person there who walked past it."""
        if self.room is None or not len(pts):
            return pts
        ok = np.ones(len(pts), bool)
        for t in self.made["things"] if self.made is not None else ():
            if t["k"] in ("object", "post"):
                continue
            c, s, u, v = math.cos(t["a"]), math.sin(t["a"]), pts[:, 0] - t["x"], pts[:, 1] - t["y"]
            ok &= ~((np.abs(c * u + s * v) < t["l"] / 2 + .2) & (np.abs(c * v - s * u) < t["w"] / 2 + .2))
        for P in self.room["walls"]:
            a, d = P[:-1], np.diff(P, axis=0)
            k = np.clip(((pts[:, None] - a) * d).sum(2) / np.maximum((d * d).sum(1), 1e-9), 0, 1)
            ok &= np.hypot(*(pts[:, None] - a - k[..., None] * d).transpose(2, 0, 1)).min(1) > .2
        return pts[ok]

    def _floor(self, r, step=.2):
        """Remembers which places have been empty floor."""
        lo, hi = r["floor"].min(0), r["floor"].max(0)
        for i in range(int(lo[0] / step), int(hi[0] / step) + 1):
            for j in range(int(lo[1] / step), int(hi[1] / step) + 1):
                if (i, j) not in self.empty and r["seen"](i * step, j * step):
                    self.empty.add((i, j))

    def _stay(self, things, free):
        """Furniture he has known for a while does not vanish because its outline runs into the wall for a moment.
        It is gone when he sees floor where it stood."""
        for o in self.stays:
            if any(math.hypot(o["x"] - t["x"], o["y"] - t["y"]) < max(o["l"], o["w"], t["l"], t["w"]) / 2 + .1 for t in things if t.get("sure", True)):
                continue
            c, s = math.cos(o["a"]), math.sin(o["a"])
            P = [free(o["x"] + c * u - s * v, o["y"] + s * u + c * v) for u in np.linspace(-.4, .4, 5) * o["l"] for v in np.linspace(-.4, .4, 5) * o["w"]]
            if sum(P) < .4 * len(P):
                things = things + [o]
        self.stays = [t for t in things if t["k"] == "object" and t.get("n", 0) >= 10]
        return things

    def _new_here(self, t, step=.2):
        """Its whole place was empty floor before, and it is not furniture whose outline he only sees better now."""
        if any(math.hypot(t["x"] - x, t["y"] - y) < d for x, y, d in self.solid):
            return False
        c, s = math.cos(t.get("a", 0.0)), math.sin(t.get("a", 0.0))
        P = [(t["x"] + c * u - s * v, t["y"] + s * u + c * v) for u in np.linspace(-.5, .5, 5) * t["l"] for v in np.linspace(-.5, .5, 5) * t["w"]]
        return sum((round(x / step), round(y / step)) in self.empty for x, y in P) > .75 * len(P)

    def _sure(self, things, pts, looks=3, late=30, step=.2):
        """People who walk by leave traces on the map. A thing counts when the LiDAR found it there in several looks.
        What turns up where the floor was empty is nearly always a person: that has to stay for half a minute."""
        now = []
        for t in things:
            o = min(self.known, key=lambda q: math.hypot(q[0] - t["x"], q[1] - t["y"]), default=None)
            old = o is not None and math.hypot(o[0] - t["x"], o[1] - t["y"]) < .3
            n = o[2] if old else 0
            need = o[3] if old else late if self._new_here(t) else looks
            if len(pts) and (np.hypot(pts[:, 0] - t["x"], pts[:, 1] - t["y"]) < max(t["l"], t["w"]) / 2 + .2).any():
                n += 1
            t["sure"] = n >= (need if t["k"] in ("object", "post") else looks)
            t["n"] = n
            if t["sure"] and t["k"] == "object":
                self.solid.append((t["x"], t["y"], max(t["l"], t["w"]) / 2 + .25))
                self.solid = self.solid[-300:]
            now.append((t["x"], t["y"], n, need))
        self.known = now
        return things

    def _keep(self, things, free):
        """A table stays a table while somebody stands in front of two of its legs. Gone when three places are seen empty."""
        now = [t for t in things if t["k"] == "table" and t.get("sure", True)]
        for o in self.tables:
            if any(math.hypot(o["x"] - t["x"], o["y"] - t["y"]) < .6 for t in now):
                continue
            c, s = math.cos(o["a"]), math.sin(o["a"])
            L = [(o["x"] + c * i - s * j, o["y"] + s * i + c * j) for i in (o["l"] / 2 - .03, .03 - o["l"] / 2) for j in (o["w"] / 2 - .03, .03 - o["w"] / 2)]
            if sum(free(*p) for p in L) < 3:
                now.append(o)

        def under(t, o):
            u, v = t["x"] - o["x"], t["y"] - o["y"]
            c, s = math.cos(o["a"]), math.sin(o["a"])
            return abs(c * u + s * v) < o["l"] / 2 + .12 and abs(c * v - s * u) < o["w"] / 2 + .12
        self.tables = now
        return now + [t for t in things if (t["k"] != "table" or not t.get("sure", True)) and not (t["k"] == "post" and any(under(t, o) for o in now))]

    def _no_people(self, things):
        """Somebody who stands still is an obstacle on the map too, but not furniture."""
        things = [t for t in things if t.get("named") or t.get("sure", True)]
        return [t for t in things if t["k"] not in ("object", "post", "chair") or t.get("named") or
                all(math.hypot(t["x"] - p["x"], t["y"] - p["y"]) > .6 for p in self.people.list if p["hits"] >= 2)]

    def json(self, have):
        """The room only when the app does not have it yet."""
        with self.lock:
            ps = self.people.show()
            out = dict(key=self.key, people=ps)
            if self.made is not None and have != self.key:
                out["room"] = self.made
            return out
