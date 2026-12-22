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

POST = 0.24                 # m: thinner than this is a leg or a pole
CHAIR = (0.28, 0.62)        # m between the legs
TABLE = 2.2
FAR = 2.6                   # longer than this inside a room: a wall
FOV, SEES = math.radians(30), 4.0        # the camera surely sees a person here
SIZE = {"table": (1.2, 0.7), "chair": (0.5, 0.5), "sofa": (1.7, 0.8), "plant": (0.45, 0.45), "screen": (1.0, 0.12), "bag": (0.4, 0.25), "animal": (0.5, 0.2), "fridge": (0.6, 0.6)}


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
    return dict(floor=m(cv2.approxPolyDP(edge, 1.2, True)), walls=walls, things=things + legs(posts))


def legs(posts, tol=0.13):
    """Four thin posts in a rectangle are the legs of a chair or a table; for a chair three are enough, one is often hidden."""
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
        if four is None and not small:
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

    def __init__(self):
        self.t, self.n, self.list = None, 0, []

    def update(self, now, pose, seen, seen_new, pts):
        """seen: [(x, y, hand raised)] in map metres from this camera picture; pts: (N,2) LiDAR points now, map metres."""
        dt = 0.1 if self.t is None else min(1.0, max(0.0, now - self.t))
        self.t = now
        if seen_new:
            left = list(self.list)
            for x, y, hand in seen:
                p = min(left, key=lambda q: math.hypot(q["x"] - x, q["y"] - y), default=None)
                if p is not None and math.hypot(p["x"] - x, p["y"] - y) < 0.9:
                    left.remove(p)
                    g = 0.5
                    vx, vy = (x - p["x"]) / max(now - p["seen"], .05), (y - p["y"]) / max(now - p["seen"], .05)
                    p.update(x=p["x"] + g * (x - p["x"]), y=p["y"] + g * (y - p["y"]), v=.7 * p["v"] + .3 * min(2.0, math.hypot(vx, vy)))
                    if p["v"] > .25:
                        p["a"] = math.atan2(vy, vx)
                    p["hits"] += 1
                else:
                    self.n += 1
                    p = dict(id=self.n, x=x, y=y, v=0.0, a=math.atan2(pose[1] - y, pose[0] - x), hits=1)
                    self.list.append(p)
                p.update(seen=now, near=now, hand=bool(hand))
        for p in self.list:
            if now - p["seen"] < .4:
                continue
            p["v"] *= .8
            p["hand"] = False
            d = np.hypot(pts[:, 0] - p["x"], pts[:, 1] - p["y"]) if len(pts) else np.zeros(0)
            c = pts[d < .4] if len(pts) else pts
            if len(c) >= 3:
                p["near"] = now
                step = np.clip(c.mean(0) - (p["x"], p["y"]), -1.2 * dt, 1.2 * dt)
                p["x"], p["y"] = p["x"] + float(step[0]), p["y"] + float(step[1])
        keep = []
        for p in self.list:
            r, b = math.hypot(p["x"] - pose[0], p["y"] - pose[1]), wrap(math.atan2(p["y"] - pose[1], p["x"] - pose[0]) - pose[2])
            looks = abs(b) < FOV and .6 < r < SEES
            wait = 1.2 if looks or p["hits"] < 3 else 20.0 if now - p["near"] < 2.5 else 0.0
            if now - p["seen"] <= max(wait, 1.2):
                keep.append(p)
        self.list = keep

    def show(self):
        return [dict(id=p["id"], x=round(p["x"], 2), y=round(p["y"], 2), a=round(p["a"], 2), v=round(p["v"], 2), hand=p["hand"]) for p in self.list if p["hits"] >= 2]


# ------------------------------------------------------------ names from the object model
class Names:
    """Remembers what the camera called the things at a place. The same name twice before it counts."""

    def __init__(self):
        self.list = []

    def add(self, now, kind, x, y):
        near = [s for s in self.list if s["k"] == kind and math.hypot(s["x"] - x, s["y"] - y) < (.9 if kind in ("sofa", "table") else .6)]
        if near:
            s = min(near, key=lambda q: math.hypot(q["x"] - x, q["y"] - y))
            g = 1.0 / min(s["n"] + 1, 8)
            s.update(x=s["x"] + g * (x - s["x"]), y=s["y"] + g * (y - s["y"]), n=s["n"] + 1, t=now)
        else:
            self.list = (self.list + [dict(k=kind, x=x, y=y, n=1, t=now)])[-80:]
        self.list = [s for s in self.list if s["n"] >= 2 or now - s["t"] < 30]

    def onto(self, things, grid=None):
        """The names on the shapes of the LiDAR; what the LiDAR has no shape for stands there in its usual size."""
        things, extra = [dict(t) for t in things], []
        for s in sorted((s for s in self.list if s["n"] >= 2), key=lambda q: -q["n"]):
            if s["k"] == "animal" and time.monotonic() - s["t"] > 3:       # it walks about
                continue
            t = min((t for t in things if not t.get("named")), key=lambda q: math.hypot(q["x"] - s["x"], q["y"] - s["y"]), default=None)
            if t is not None and math.hypot(t["x"] - s["x"], t["y"] - s["y"]) < .35 + max(t["l"], t["w"]) / 2 and (t["k"] != "table" or s["k"] in ("table", "chair")):
                t["named"] = True
                if t["k"] == "table" and s["k"] == "chair":
                    continue
                t["k"] = s["k"]
                L, W = SIZE[s["k"]]
                if t["w"] > t["l"]:
                    t["l"], t["w"], t["a"] = t["w"], t["l"], t["a"] + math.pi / 2
                t["l"], t["w"] = max(t["l"], .7 * L), max(t["w"], .7 * W)      # the LiDAR sees only its front
            elif not any(math.hypot(q["x"] - s["x"], q["y"] - s["y"]) < .5 for q in things + extra):
                extra.append(dict(k=s["k"], x=s["x"], y=s["y"], a=0.0, l=SIZE[s["k"]][0], w=SIZE[s["k"]][1], named=True))
        return things + extra


# ------------------------------------------------------------ everything together
class Scene:
    EVERY = 1.0                 # s between two looks at the map: walls do not run

    def __init__(self):
        self.lock = threading.Lock()
        self.people, self.names = People(), Names()
        self.room, self.key, self.t, self.cam_t, self.spot_t, self.made = None, 0, -1e9, None, None, None

    def clear(self):
        with self.lock:
            self.people, self.names, self.room, self.t = People(), Names(), None, -1e9

    @staticmethod
    def at(pose, fwd, left):
        c, s = math.cos(pose[2]), math.sin(pose[2])
        return pose[0] + c * fwd - s * left, pose[1] + s * fwd + c * left

    def look(self, now, grid, pts=None, snap=None, cam_x=0.3, spots=None):
        """pts: LiDAR obstacles now, robot coordinates. snap: camera_worker's last picture. spots: spotter's last result."""
        with self.lock:
            pose = grid.pose
            if pose is None:
                return None
            if pts is not None and len(pts):
                p = np.asarray(pts, float)
                w = np.stack(self.at(pose, p[:, 0], p[:, 1]), 1)
            else:
                w = np.zeros((0, 2))
            new = snap is not None and snap["t"] != self.cam_t and snap.get("seen") is not None
            seen = []
            if new:
                self.cam_t = snap["t"]
                seen = [self.at(pose, cam_x + d, d * math.tan(a)) + (h,) for a, d, h in snap["seen"] if d is not None and d < 6]
            self.people.update(now, pose, seen, new, w)
            if spots is not None and spots["t"] != self.spot_t:
                self.spot_t = spots["t"]
                for k, a, d in spots["list"]:
                    self.names.add(now, k, *self.at(spots["pose"] or pose, cam_x + d + SIZE[k][1] / 2, d * math.tan(a)))
            if now - self.t >= self.EVERY:
                self.t, r = now, room(grid, pose)
                if r is not None:
                    self.room = r
                    out = dict(floor=np.round(r["floor"], 2).tolist(), walls=[np.round(q, 2).tolist() for q in r["walls"]],
                               things=[dict(k=t["k"], **{n: round(float(t[n]), 2) for n in ("x", "y", "a", "l", "w")}) for t in self.names.onto(r["things"])])
                    if out != self.made:
                        self.made, self.key = out, self.key + 1
            return pose

    def json(self, have):
        """The room only when the app does not have it yet."""
        with self.lock:
            ps = self.people.show()
            out = dict(key=self.key, people=ps)
            if self.made is not None and have != self.key:
                out["room"] = self.made
            return out
