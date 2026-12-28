"""Cars as things of their own ("Cars here" in the app, off until somebody switches it on). First version, NOT measured beside a real car.

The LiDAR sees low bumpers, glass and dark paint badly. The front camera recognises a car; with the edges of the car in the picture, the place
where it stands on the floor, and whatever LiDAR and depth camera do measure, many car-sized rectangles are tried. The outline is the hull around
ALL rectangles that fit about equally well: as long as only a part was seen it is bigger than the car, more looks make it smaller, never faster
than three fits in a row agree. Outline and margin together are the zone he must not enter.

It only ever adds obstacles (GridMap.zones) and takes motion away (Cars.guard). Kept with the map, like the lines in walls.py."""
import json
import math
import os
import threading
import time

import cv2
import numpy as np

import blackbox
from gridnav import FOOTPRINT, RES, _wrap_arr, wrap
from sight import FRONT_X, front_ray

LOW, SURE, STRONG = .25, .5, .75      # how sure the model is: may be a car, two such looks are one, one such look is one
KINDS = {2: "car", 3: "motorcycle", 5: "bus", 7: "truck"}                # COCO numbers
SIZE = {"car": (4.6, .4, 3.4, 5.6, 1.9, .10), "truck": (5.2, .7, 3.6, 8., 2.05, .15), "bus": (7., 2., 5., 12., 2.4, .15),
        "motorcycle": (2.1, .2, 1.6, 2.7, .85, .1)}                      # length, its spread, least, most, width, its spread
OVER = 1.0                            # m: the bumper reaches this far over the place where the first wheel stands on the floor
# Margin in m between his body and the outline. BASE: 0.15 to stop, and 0.30 for what the simulator does not know. (There the side of the car next to
# him was inside the outline in 99 of 100 looks; in 3 of 400 walks it stuck out by 0.3 to 1.3 for a look or two.) SLIP: how far the map moved under him within so many seconds of walking since the car was last seen: 99 of 100 values in the
# recording of 2026-12-24 (41 minutes, 116 m), and at the end what one correction can do at once (1.0 to 1.36 m that day).
BASE = .45
SLIP = ((0., 5., 10., 20., 30., 60.), (0., .33, .46, .68, .90, 1.35))
# m more to everything he walks past while "Cars here" is on, also what he does not take for a car. The LiDAR sees sills and the lower edge of a bumper; doors and
# bumpers stick out over that by a hand, and the camera on his back is high enough to touch them. It looks up, so it does not see them itself (the owner, 2026-12-28).
AIR, AIR_PAD = .25, 1.9               # not so near to the charger: there he has to get close to a wall
MAYBE = .30                           # more for something that may be a car
NEAR_M = .30                          # this close to the zone the app gets a message
LOOK_OLD, TURNED = 3.0, math.radians(35)       # s, rad: walks ahead only where he looked for cars a moment ago
SPEED = .3                            # m/s at most by himself
EDGE_A = math.radians(36)             # nearer to the edge of the picture the lens formula no longer holds: as good as cut off
THIN = math.radians(12)
VIEW = math.radians(38)               # half the width of the front picture, a little less than it has
EDGE = np.array([(x, y) for x0, x1, hw in FOOTPRINT for x in np.linspace(x0, x1, 5) for y in (-hw, hw)], np.float32)     # his body from above


# ------------------------------------------------------------ out of the picture
def seen(out, r, dx, dy, low=LOW):
    """Answer of the object model -> [(kind, box in the picture, score)]"""
    out = np.asarray(out).reshape(84, -1).T
    c = np.array(sorted(KINDS))
    p = out[:, 4 + c]
    k, s = p.argmax(1), p.max(1)
    ok = s > low
    out, k, s, res = out[ok], k[ok], s[ok], []
    for i in np.argsort(-s):
        x, y, w, h = out[i, :4]
        b = tuple(float(v) for v in ((x - w / 2 - dx) / r, (y - h / 2 - dy) / r, (x + w / 2 - dx) / r, (y + h / 2 - dy) / r))
        if all(_iou(b, q[1]) < .6 for q in res):
            res.append((KINDS[int(c[k[i]])], b, float(s[i])))
    return res


def _iou(a, b):
    w, h = min(a[2], b[2]) - max(a[0], b[0]), min(a[3], b[3]) - max(a[1], b[1])
    if w <= 0 or h <= 0:
        return 0.
    return w * h / ((a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - w * h)


def _down(u, v, w, h, up):
    """Pixel -> (direction over the floor, + = left; how steep down)."""
    x, y = front_ray(u, v, w, h)
    f = math.cos(up) + y * math.sin(up)
    return -math.atan2(x, f), (y * math.cos(up) - math.sin(up)) / f


def edges(box, w, h, up, height):
    """What one box says: its left and right direction, whether the picture cuts it there, and how far its nearest part can be (from, to), m ahead."""
    mid = (box[1] + box[3]) / 2
    left, right = _down(box[0], mid, w, h, up)[0], _down(box[2], mid, w, h, up)[0]
    um = (box[0] + box[2]) / 2
    foot, low = _down(um, min(box[3], h), w, h, up)[1], box[3] > h - .02 * h
    lo, hi, soft = .0, 9., .4
    if low:                                                   # the picture ends before its foot: nearer than the nearest floor he sees
        hi = height / max(foot, .05)
        soft = .15
    elif foot > .045:                                         # stands on the floor there; a tilt of one degree is a lot far away
        d = height / foot
        lo, hi, soft = max(d - OVER, 0.), d, .15 + .08 * d * d
        if left > EDGE_A or right < -EDGE_A:                    # maybe no wheel in the picture: then the lowest thing is the sill, 22 cm up, and nearer
            lo = min(lo, .36 * d)
    if box[1] > .02 * h and not low:                          # roof and foot in the picture: its height tells too, whatever he tilts
        top = -_down(um, box[1], w, h, up)[1]
        if top > .03:
            lo2, hi2 = max(.95 / top - 2.2, 0.), 1.7 / top
            if hi2 < lo or foot <= .045:
                lo, hi, soft = lo2, hi2, .5
            else:
                hi = min(hi, max(hi2, lo))
    return dict(l=left, r=right, cl=left > EDGE_A, cr=right < -EDGE_A, lo=lo, hi=hi, soft=soft)


def look(found, w, h, up, height, t, pose):
    """One look of the front camera, for Cars.take(). pose: where he stood then, on the map. t: time.monotonic() of the picture."""
    return {"t": t, "pose": tuple(pose[:3]), "list": [dict(edges(b, w, h, up, height), kind=k, s=s) for k, b, s in found]}


# ------------------------------------------------------------ where it stands
def _sides(P, n=8):
    """(M, 5) x, y, heading, length, width -> (M, 4 n, 2) points round the rectangle."""
    t = np.arange(n) / float(n) * 2 - 1
    one = np.ones(n)
    u, v = np.concatenate((t, one, -t, -one)) / 2, np.concatenate((-one, t, one, -t)) / 2
    c, s = np.cos(P[:, 2])[:, None], np.sin(P[:, 2])[:, None]
    a, b = P[:, 3:4] * u, P[:, 4:5] * v
    return np.stack((P[:, 0:1] + c * a - s * b, P[:, 1:2] + s * a + c * b), 2)


def corners(q):
    return _sides(np.asarray(q, float)[None], 1)[0]


def _depth(P, xy):
    """(M, N): how far a point lies outside a rectangle (+) or inside (-)."""
    dx, dy = xy[None, :, 0] - P[:, 0:1], xy[None, :, 1] - P[:, 1:2]
    c, s = np.cos(P[:, 2])[:, None], np.sin(P[:, 2])[:, None]
    du, dv = np.abs(c * dx + s * dy) - P[:, 3:4] / 2, np.abs(c * dy - s * dx) - P[:, 4:5] / 2
    return np.hypot(np.maximum(du, 0), np.maximum(dv, 0)) + np.minimum(np.maximum(du, dv), 0)


def _behind(P, xy, at):
    """As _depth(), but inside it counts from the sides that face him: what he sees now is never the far side."""
    dx, dy = xy[None, :, 0] - P[:, 0:1], xy[None, :, 1] - P[:, 1:2]
    c, s = np.cos(P[:, 2])[:, None], np.sin(P[:, 2])[:, None]
    u, v, l, w = c * dx + s * dy, c * dy - s * dx, P[:, 3:4] / 2, P[:, 4:5] / 2
    ax, ay = at[0] - P[:, 0:1], at[1] - P[:, 1:2]
    au, av = c * ax + s * ay, c * ay - s * ax
    out = np.hypot(np.maximum(np.abs(u) - l, 0), np.maximum(np.abs(v) - w, 0))
    du, dv = np.where(np.abs(au) > l, l - np.sign(au) * u, 9.), np.where(np.abs(av) > w, w - np.sign(av) * v, 9.)
    return np.where(out > 0, out, -np.minimum(du, dv))


def _cost(P, views, pts, been, size, now=None):
    """How badly each rectangle fits what was seen."""
    S = _sides(P)
    L, sl, l0, l1, W, sw = size
    out = ((P[:, 3] - L) / sl) ** 2 + ((P[:, 4] - W) / sw) ** 2
    out += 50. * ((P[:, 3] < l0) | (P[:, 3] > l1) | (np.abs(P[:, 4] - W) > 3 * sw))
    for q in views:
        x, y, a = q["at"]
        dx, dy, c, s = S[..., 0] - x, S[..., 1] - y, math.cos(a), math.sin(a)
        f, l = c * dx + s * dy, c * dy - s * dx
        m = np.arctan2(l.mean(1), f.mean(1))[:, None]
        ang = _wrap_arr(np.arctan2(l, f) - m) + m                    # one that reaches behind him must not turn over from +180 to -180
        hi, lo = ang.max(1), ang.min(1)
        part = (ang < q["l"] + .05) & (ang > q["r"] - .05) & (f > 0)
        near = np.where(part, f, 99.).min(1)
        near = np.where(near > 50., np.maximum(f.min(1), 0.), near)
        sig = .035 + .08 / np.maximum(near, .5)                      # the edge of the box, and 8 cm of not knowing where he stood
        a1, a2 = (q["l"] - hi) / sig, (lo - q["r"]) / sig
        cost = (np.maximum(a1, 0) if q["cl"] else a1) ** 2 + (np.maximum(a2, 0) if q["cr"] else a2) ** 2
        cost += (np.maximum(near - q["hi"], 0) / q["soft"]) ** 2 + (np.maximum(q["lo"] - near, 0) / q["soft"]) ** 2
        cost += 60. * (_depth(P, np.array([[x, y]]))[:, 0] < .05)
        out += np.minimum(cost, 80.)
    for pts, d in ((pts, lambda: _depth(P, pts)), (now, lambda: _behind(P, now, views[-1]["at"]))):
        if pts is None or not len(pts):
            continue
        d = d()
        d = np.where(d > 0, d, -.35 * d) / .12                          # inside is not wrong: he sees wheels, and through under it
        out += (np.minimum(d, 2.5) ** 2).sum(1) * min(1., 14. / len(pts))
    if len(been):
        out += 40. * (_depth(P, been) < .15).sum(1).clip(0, 3)          # he walked there: no car
    return out


def fit(views, pts, been, kind="car", old=None, now=None, rnd=None):
    """-> (best rectangle, hull around all that fit about as well, cost of the best)"""
    rnd = rnd or np.random.RandomState(7)
    size, q = SIZE[kind], views[-1]
    L, sl, l0, l1, W, sw = size
    n = 1100
    mid, half = (q["l"] + q["r"]) / 2, (q["l"] - q["r"]) / 2
    b = mid + rnd.uniform(-1, 1, n) * half
    near = rnd.uniform(q["lo"], max(q["hi"], q["lo"] + .1), n)
    pp = pts if now is None or not len(now) else np.concatenate((pts, now))
    if len(pp):                                                        # where the LiDAR sees something, more tries
        c, s = math.cos(q["at"][2]), math.sin(q["at"][2])
        f = np.maximum(c * (pp[:, 0] - q["at"][0]) + s * (pp[:, 1] - q["at"][1]), .1)
        k = rnd.randint(0, len(pp), n // 2)
        near[:n // 2] = f[k]
    P = np.zeros((n, 5))
    P[:, 2] = rnd.uniform(0, math.pi, n)
    P[:, 3], P[:, 4] = np.clip(rnd.normal(L, sl, n), l0, l1), rnd.normal(W, sw, n)
    g = q["at"][2] + b
    deep = (np.abs(np.cos(P[:, 2] - g)) * P[:, 3] + np.abs(np.sin(P[:, 2] - g)) * P[:, 4]) / 2
    r = near / np.maximum(np.cos(b), .3) + deep * rnd.uniform(.6, 1., n)
    P[:, 0], P[:, 1] = q["at"][0] + r * np.cos(g), q["at"][1] + r * np.sin(g)
    if old is not None:
        P[:120] = np.asarray(old) + rnd.normal(0, 1, (120, 5)) * (.3, .3, .1, .15, .04)
    allP, allC, step = [P], [_cost(P, views, pts, been, size, now)], np.array((.40, .40, .25, .25, .06))
    for i in range(6):
        A, C = np.concatenate(allP), np.concatenate(allC)
        top = np.argsort(C)[:60 if i < 4 else 30]
        P = A[top[rnd.randint(0, len(top), 450)]] + rnd.normal(0, 1, (450, 5)) * step
        allP.append(P)
        allC.append(_cost(P, views, pts, been, size, now))
        step = step * .72
    A, C = np.concatenate(allP), np.concatenate(allC)
    best = int(C.argmin())
    good = A[C < C[best] + 3.5]
    return tuple(float(v) for v in A[best]), hull(_sides(good, 1).reshape(-1, 2)), float(C[best])


# ------------------------------------------------------------ closed outlines
def hull(P):
    """Convex, counter-clockwise."""
    h = cv2.convexHull(np.asarray(P, np.float32).reshape(-1, 1, 2)).reshape(-1, 2).astype(float)
    n = np.roll(h, -1, 0)
    return h if (h[:, 0] * n[:, 1] - n[:, 0] * h[:, 1]).sum() > 0 else h[::-1]


def gap(H, P):
    """Distance of points (..., 2) from a convex outline, negative inside."""
    P = np.asarray(P, float)
    d, q = np.roll(H, -1, 0) - H, P[..., None, :] - H
    n = np.maximum((d * d).sum(1), 1e-9)
    k = np.clip((q * d).sum(-1) / n, 0, 1)
    far = np.sqrt(((q - k[..., None] * d) ** 2).sum(-1)).min(-1)
    inside = ((d[:, 0] * q[..., 1] - d[:, 1] * q[..., 0]) >= 0).all(-1)
    return np.where(inside, -far, far)


def clear_of(H, best, been):
    """Many guesses together can lie all round him. Where he has just walked stands no car, so the outline ends before it, on the side of the best guess."""
    u = np.array([[math.cos(best[2]), math.sin(best[2])], [-math.sin(best[2]), math.cos(best[2])]])
    for p in been[::-1]:
        if len(H) < 3 or float(gap(H, p)) >= .2:
            continue
        v = u @ (p - np.asarray(best[:2]))
        q = np.clip(v, (-best[3] / 2, -best[4] / 2), (best[3] / 2, best[4] / 2))
        far = math.hypot(*(q - v))
        if far < .15:
            continue
        n = (q - v) @ u / far
        k = (H - p) @ n - min(.2, far - .1)
        out = []
        for i in range(len(H)):
            j = (i + 1) % len(H)
            if k[i] >= 0:
                out.append(H[i])
            if (k[i] >= 0) != (k[j] >= 0):
                out.append(H[i] + (H[j] - H[i]) * k[i] / (k[i] - k[j]))
        H = hull(np.array(out)) if len(out) > 2 else H
    return H


def ahead(line, d, pose):
    """How far ahead an outline begins in the direction of this look; inf: it is not there at all."""
    n = np.roll(line, -1, 0)
    t = np.linspace(0, 1, 24, endpoint=False)[:, None, None]
    P = (line + (n - line) * t).reshape(-1, 2) - pose[:2]
    c, s = math.cos(pose[2]), math.sin(pose[2])
    f, l = c * P[:, 0] + s * P[:, 1], c * P[:, 1] - s * P[:, 0]
    g = np.arctan2(l, f)
    k = (g < d["l"] + .1) & (g > d["r"] - .1) & (f > 0)
    return float(f[k].min()) if k.any() else float("inf")


def fits_not(H, d, pose):
    return ahead(H, d, pose) > d["hi"] + max(.2, d["soft"])


def body(x, y, a):
    """(..., n, 2) edge points of his body at these places."""
    c, s = np.cos(a)[..., None], np.sin(a)[..., None]
    return np.stack((x[..., None] + c * EDGE[:, 0] - s * EDGE[:, 1], y[..., None] + s * EDGE[:, 0] + c * EDGE[:, 1]), -1)


NEAREST = .15
JUST = 10.                                     # s: where he stood so short ago there can be no car
LATELY = 30.                                   # s: so long he trusts that no car came to where he looked
TROD = 8.                                      # s: the same for where he walked. Behind him somebody parks in that time, and he went 1.7 m back into it (simulator, 6004321)
TROD_HERE, HERE_M = 15., .5                    # on his way out of a zone, the first step back from where he stood: he stands 2 s first
LONG, WIDE = float(np.ptp(EDGE[:, 0])), float(np.ptp(EDGE[:, 1]))


class Air:
    """How much more distance he keeps from everything while cars are expected. Between two things that are nearer than that he could not move at
    all (simulator, 2026-12-28: he stood for minutes): then less, until he is out. LEAST where he has that much: the LiDAR sees the sill of a car, its doors stick out."""
    LEAST, STUCK_S, MOVED = .15, 20., .3

    def __init__(self):
        self.now, self.at, self.t = AIR, None, 0.

    def step(self, now, pose, wants, room):
        """wants: he walks by himself. room: m from his body to the nearest thing, measured. -> m"""
        if not wants or self.at is None or math.hypot(pose[0] - self.at[0], pose[1] - self.at[1]) > self.MOVED:
            self.at, self.t = tuple(pose[:2]), now
        if now - self.t > self.STUCK_S:
            self.now, self.t = min(self.now, max(min(self.LEAST, room - .03), 0.)), now       # he is that close already: from there he may go away, not nearer
        elif self.now < AIR and room > AIR + .03:
            self.now = AIR
        return self.now


class Car:
    KEEP = 9                                   # looks from different places

    def __init__(self, kind="car", best=None, hulls=(), sure=False):
        self.kind, self.best, self.hulls, self.sure = kind, best, [np.asarray(h, float) for h in hulls], sure
        self.part = None                       # hull of the newest look that shows only a part: adds to the others, takes nothing away
        self.views, self.hits, self.away, self.off = [], 0, [], 0
        self.slip = 1e9                        # s of walking since he saw that it is still there
        self.fresh()

    def fresh(self):
        h = self.hulls + ([self.part] if self.part is not None else [])
        self.line = hull(np.concatenate(h)) if h else None

    def margin(self):
        return BASE + float(np.interp(self.slip, *SLIP)) + (0. if self.sure else MAYBE)

    def expects(self, pose):
        """(left, right, nearest ahead) of the best rectangle, seen from there."""
        S = _sides(np.asarray(self.best)[None])[0]
        c, s = math.cos(pose[2]), math.sin(pose[2])
        dx, dy = S[:, 0] - pose[0], S[:, 1] - pose[1]
        f, l = c * dx + s * dy, c * dy - s * dx
        m = math.atan2(l.mean(), f.mean())
        a = _wrap_arr(np.arctan2(l, f) - m) + m
        return float(a.max()), float(a.min()), float(f.min())

    def data(self):
        return dict(kind=self.kind, best=[round(v, 3) for v in self.best], sure=self.sure, hulls=[np.round(h, 3).tolist() for h in self.hulls + ([self.part] if self.part is not None else [])])


class Cars:
    """on: the switch in the app. Everything in map numbers, handled like walls.Walls when the map changes."""

    def __init__(self, path=None, fresh=False, log=print):
        self.path, self.fresh, self.log = path, fresh, log
        self.on, self.list, self.old, self.back = False, [], [], []
        self.lock, self.gen, self.busy, self.took = threading.RLock(), 0, False, -1e9
        self.steps, self.t = [], None                              # his way, to go back on it
        self.trod, self.looks = [], []                             # (time, place) of the last half minute: walked, looked from there
        self.key, self.dirty, self.saved = 0, False, -1e9
        try:
            with open(path) as f:
                d = json.load(f)
            self.on = d["on"] is not False                         # whatever else stands there: careful
            if not fresh:
                self.list, self.old = ([self._read(q) for q in d[k]] for k in ("cars", "old"))
        except FileNotFoundError:
            pass
        except (OSError, TypeError, ValueError, KeyError) as e:
            if path is not None:                                   # it was switched on or off once, and that cannot be read: careful
                self.on = True
                log("Cars: the file cannot be read (%r), so \"Cars here\" is on" % e)

    @staticmethod
    def _read(q):
        return Car(q["kind"] if q["kind"] in SIZE else "car", tuple(float(v) for v in q["best"]), q["hulls"], bool(q["sure"]))

    def save(self):
        if self.path:
            os.makedirs(os.path.dirname(self.path), exist_ok=True)
            if self.fresh and os.path.exists(self.path):
                os.replace(self.path, blackbox.unused(os.path.join(os.path.dirname(self.path), time.strftime("old_%Y%m%d_%H%M%S_cars.json"))))
            self.fresh = False
            with open(self.path + ".tmp", "w") as f:
                json.dump(dict(on=self.on, cars=[c.data() for c in self.list], old=[c.data() for c in self.old]), f)
            os.replace(self.path + ".tmp", self.path)

    def _changed(self, new=True):
        """new: other numbers or other cars, a fit that is still being worked out is worth nothing."""
        self.gen += new
        self.key += 1
        self.dirty = True
        if new:
            self.store()

    def store(self):
        self.dirty, self.saved = False, time.monotonic()
        try:
            self.save()
        except OSError as e:
            self.log("Cars not saved: %r" % e)

    def switch(self, on):
        with self.lock:
            self.on = bool(on)
            self._changed()

    def clear(self):
        with self.lock:
            self.list, self.old, self.steps, self.trod, self.looks = [], [], [], [], []
            self._changed()

    # ------------------------------------------------ another map (as walls.Walls)
    def lost(self, keep=True):
        with self.lock:
            gone = self.old if keep else self.list
            self.old, self.list, self.steps = self.list if keep else self.old, [], []
            self.trod, self.looks = [], []
            self._changed()
            return len(gone)

    def apart(self):
        with self.lock:
            self.old, self.list = [c for c in self.list if c in self.back], [c for c in self.list if c not in self.back]
            self._changed()

    def move(self, T):
        import mapfind
        with self.lock:
            for c in self.list:
                x, y, a = mapfind.apply(T, c.best[:3])
                c.best = (x, y, a) + tuple(c.best[3:])
                c.hulls, c.part = [np.array([mapfind.apply(T, (p[0], p[1], 0.))[:2] for p in h]) for h in c.hulls + ([c.part] if c.part is not None else [])], None
                c.views, c.away = [], []
                c.slip = 1e9                                       # maps were laid over each other: as far off as that can be
                c.fresh()
            self.steps = [mapfind.apply(T, p) for p in self.steps]
            self.trod, self.looks = [], []
            self._changed()

    def found(self):
        with self.lock:
            for c in self.old:
                c.slip = 1e9
            self.list, self.old, self.back = self.old + self.list, [], self.old
            self._changed()

    # ------------------------------------------------ every step
    def tick(self, now, pose, vel=None):
        """The longer he walks without seeing a car, the less he knows where it is."""
        dt, self.t = 0. if self.t is None else min(max(now - self.t, 0.), 1.), now
        if vel is None or max(abs(vel[0]), abs(vel[1])) > .05 or abs(vel[2]) > .1:
            for c in self.list:
                c.slip += dt
        p = tuple(pose[:3])
        if not self.trod or now - self.trod[-1][0] > .4:
            self.trod = [q for q in self.trod if now - q[0] < LATELY] + [(now, p)]
        if self.steps and math.hypot(p[0] - self.steps[-1][0], p[1] - self.steps[-1][1]) > .8:
            self.steps = []                         # carried, or the map jumped
        if not self.steps or math.hypot(p[0] - self.steps[-1][0], p[1] - self.steps[-1][1]) > .08:
            self.steps = (self.steps + [p])[-300:]

    def look_at(self, now, pose):
        """The turn that brings the car he is too close to in front of his camera, or "stop". Only where his corners swing over floor he knows."""
        q = self.nearest(pose)
        if q is None or q[0].best is None:
            return "stop"
        a = wrap(math.atan2(q[0].best[1] - pose[1], q[0].best[0] - pose[0]) - pose[2])
        if abs(a) < .25 or self.unseen(now, pose, (0., 0., math.copysign(.4, a))):
            return "stop"
        return 0., 0., math.copysign(.4, a)

    def unseen(self, now, pose, cmd, ahead=.35, stood=None):
        """Backwards and sideways he walks blind, and a car may have come. True: that way leads onto floor where he has neither walked nor looked lately."""
        v = math.hypot(cmd[0], cmd[1])
        if v < .02 and abs(cmd[2]) < .02:
            return False
        x, y, a = pose[:3]
        c, s = math.cos(a), math.sin(a)
        if v < .02:                                                # on the spot: his corners
            B = body(np.full(2, x), np.full(2, y), a + np.array([.35, .7]) * math.copysign(1., cmd[2])).reshape(-1, 2)
        else:
            dx, dy = (c * cmd[0] - s * cmd[1]) / v * ahead, (s * cmd[0] + c * cmd[1]) / v * ahead
            B = body(np.array(x + dx), np.array(y + dy), np.array(a))
        B = B[_depth(np.array([[x, y, a, LONG, WIDE]]), B)[0] > .03]
        ok = np.zeros(len(B), bool)
        P = np.array([(*p, LONG, WIDE) for t, p in self.trod if now - t < (TROD_HERE if stood is not None and math.hypot(p[0] - stood[0], p[1] - stood[1]) < HERE_M else TROD)] + [(x, y, a, LONG, WIDE)])
        ok |= (_depth(P, B) < .12).any(0)
        for t, p, found in self.looks[::-1]:
            if now - t < LATELY and not ok.all():
                f, l = math.cos(p[2]) * (B[:, 0] - p[0]) + math.sin(p[2]) * (B[:, 1] - p[1]), math.cos(p[2]) * (B[:, 1] - p[1]) - math.sin(p[2]) * (B[:, 0] - p[0])
                g = np.arctan2(l, f - FRONT_X)
                free = (f > .5) & (f < 3.5) & (np.abs(g) < VIEW)
                for r_, l_, lo in found:                           # where a car is, the floor is not free, wherever its outline is drawn
                    free &= (g < r_) | (g > l_) | (f < lo)
                ok |= free
        return not ok.all()

    def zones(self):
        return [(c.line, c.margin()) for c in self.list if c.line is not None]

    def refresh(self, grid):
        """Into the map, as more occupied floor: planner, check_cmd() and everything that asks for room sees it."""
        z = [(h, math.ceil((m + .02) / RES) * RES) for h, m in self.zones()] if self.on else []
        key = (self.key, tuple(m for _, m in z), self.on)
        if grid.zone_key != key:
            grid.zones, grid.zone_key = z, key

    def nearest(self, pose):
        """(car, distance of his body from its outline, how much that is over the margin) of the car whose zone is nearest, or None."""
        B, best = body(*(np.array(float(v)) for v in pose[:3])), None
        for c in self.list:
            if c.line is not None:
                d = float(gap(c.line, B).min())
                if best is None or d - c.margin() < best[2]:
                    best = c, d, d - c.margin()
        return best

    def inside(self, pose, slack=.05):
        q = self.nearest(pose)
        return q if q is not None and q[2] < -slack else None

    def covers(self, pose, more=0.):
        """Is this place (the charger) in a zone?"""
        q = self.nearest(pose)
        return q is not None and q[2] < more

    def guard(self, pose, cmd, horizon=1., back=False):
        """The last word: a command that would bring his body into a zone, or nearer to a car when he is in it already, is cut. -> (cmd, note or None)
        back: on his own steps out of a zone he may pass along the car, a little nearer too, but not within NEAREST."""
        if not self.on or max(abs(v) for v in cmd) < 1e-3:
            return cmd, None
        x, y, a = (float(v) for v in pose[:3])
        near = [c for c in self.list if c.line is not None and gap(c.line, (x, y)) < c.margin() + 1.5]
        if not near:
            return cmd, None
        t = np.arange(0, int(round(horizon / .1)) + 1) * .1

        def free(vx, vy, wz):
            th = a + wz * t
            c, s = np.cos(th - wz * .05), np.sin(th - wz * .05)
            px, py = x + np.cumsum(np.r_[0., (vx * c - vy * s)[1:] * .1]), y + np.cumsum(np.r_[0., (vx * s + vy * c)[1:] * .1])
            B = body(px, py, th)
            for q in near:
                d, m = gap(q.line, B).min(1), q.margin()
                if (d[1:] < min(m, max(d[0] - .04, NEAREST) if back and d[0] > NEAREST else d[0]) - 1e-4).any():
                    return False
            return True
        if free(*cmd):
            return cmd, None
        for k in ((cmd[0], 0., cmd[2]), (cmd[0], 0., 0.), (0., cmd[1], 0.), (0., 0., cmd[2])):
            if k != tuple(cmd) and max(abs(v) for v in k) > 1e-3 and free(*k):
                return k, "car close - only part of the way"
        return (0., 0., 0.), "car close - stopped"

    # ------------------------------------------------ every look
    def take(self, q, grid, pts=None, now=None):
        """One look of the camera. Takes a moment: not in the control loop. pts: LiDAR and depth camera now, on the map, (N, 2)."""
        with self.lock:
            if not self.on or q["t"] <= self.took or q["pose"] is None:
                return
            self.took, gen, cars = q["t"], self.gen, list(self.list)
            self.looks = [k for k in self.looks if q["t"] - k[0] < LATELY] + [(q["t"], tuple(q["pose"][:3]), [(d["r"] - .08, d["l"] + .08, d["lo"] - .2) for d in q["list"]])]
            been = np.array([p[:2] for t, p in self.trod if q["t"] - t < JUST], float).reshape(-1, 2)
        pose, now = q["pose"], q["t"] if now is None else now
        occ = _cells(grid, pose)
        new = np.asarray(pts, float).reshape(-1, 2) if pts is not None else np.zeros((0, 2))
        used, done, text = set(), [], []
        for d in sorted(q["list"], key=lambda d: -d["s"]):
            if d["hi"] >= 9. and not d["cl"] and not d["cr"]:
                continue                                           # far away: he comes nearer before it matters
            view = dict(d, at=pose, t=now)
            c = self._which(cars, d, pose, used)
            if c is None:
                if d["hi"] > 1.8 and d["l"] - d["r"] < THIN and (d["cl"] or d["cr"]) and min(abs(d["l"]), abs(d["r"])) > VIEW - .02:
                    continue                                       # at the very edge of the picture and not near: that way he goes only after he has turned there and looked
                c = Car(d["kind"])
                cars.append(c)
            used.add(id(c))
            c.away, fits = [], self._agrees(c, d, pose)
            c.hits += 1 if d["s"] >= SURE else 0
            sure = c.sure or d["s"] >= STRONG or c.hits >= 2
            other = not c.views or all(math.hypot(v["at"][0] - pose[0], v["at"][1] - pose[1]) > .25 or abs(wrap(v["at"][2] - pose[2])) > .2 for v in c.views)
            if d["l"] - d["r"] < THIN and (d["cl"] or d["cr"]) and c.best is not None:
                done.append((c, c.views, c.best, None, sure, fits))      # says that a car is there, nothing about where it ends
            elif other or not fits or len(c.hulls) < 3:
                views = c.views + [view]
                if not fits:                                       # it, or the map, moved: old looks are worth less than this one
                    c.off += 1
                    if c.off >= 3:
                        views = [v for v in views if now - v["t"] < 20.][-3:]
                else:
                    c.off = 0
                if len(views) > Car.KEEP:                          # one that shows only a part goes first
                    k = [i for i, v in enumerate(views[:-1]) if v["cl"] or v["cr"]]
                    views = [v for i, v in enumerate(views) if i != (k[0] if len(k) > 3 else 0)]
                best, H, _ = fit(views, _of_it(occ, views[-1]), been, c.kind, c.best, _of_it(new, views[-1]))
                here = np.concatenate((been, [pose[:2]]))
                H = clear_of(H, best, here)
                if fits_not(H, view, pose):                        # this look says that something is nearer: then the older ones or the map are wrong
                    b2, H2, _ = fit([view], _of_it(new, view), been, c.kind)
                    H2 = clear_of(H2, b2, here)
                    views, best, H, fits = [view], b2, hull(np.concatenate((H, H2))) if fits_not(H2, view, pose) else H2, False
                if d["hi"] < 1.6 and ahead(H, d, pose) > d["hi"] - .1:      # so near its foot is below the picture: the outline comes at least that near
                    g, f = max(-.5, min(.5, (d["l"] + d["r"]) / 2)), d["hi"] - .1
                    H = hull(np.concatenate((H, [(pose[0] + f * (math.cos(pose[2]) - math.tan(g) * math.sin(pose[2])), pose[1] + f * (math.sin(pose[2]) + math.tan(g) * math.cos(pose[2])))])))
                done.append((c, views, best, H, sure, fits))
            else:
                done.append((c, c.views, c.best, None, sure, True))
        gone = [c for c in cars if id(c) not in used and self._not_there(c, q, grid, occ, now)]
        with self.lock:
            if self.gen != gen or not self.on:
                return
            before = {id(c) for c in self.list}
            for c, views, best, H, sure, fits in done:
                c.views, c.best = views, best
                if H is not None:
                    if fits and len(views) >= 3 and not all(v["cl"] for v in views) and not all(v["cr"] for v in views) or not (views[-1]["cl"] or views[-1]["cr"]):
                        c.hulls, c.part = (c.hulls + [H])[-3:], None       # both ends were seen, in one look or in several
                    else:
                        c.part = H
                    c.fresh()
                if sure and not c.sure:
                    text.append("Sees a %s, %.1f m away" % (c.kind, max(float(gap(c.line, pose[:2])), 0.)))
                c.sure = sure
                if fits or id(c) not in before:
                    c.slip = 0.
                    c.off = 0
            self.list = self._merge([c for c in cars if c not in gone])
            if gone:
                text.append("A car that stood here is gone")
            self._confirm(new, pose)
            if text or any(H is not None for _, _, _, H, _, _ in done):
                self._changed(new=False)
            if self.dirty and time.monotonic() - self.saved > 10.:
                self.store()
        for s in text:
            self.log("Cars: " + s)

    @staticmethod
    def _which(cars, d, pose, used):
        """The known car this one is, or None."""
        best = None
        for c in cars:
            if c.best is None or id(c) in used:
                continue
            if c.line is not None and ahead(c.line, d, pose) > d["hi"] + max(.35, d["soft"] + .2):
                continue                                           # something stands nearer there than this one can: another car
            l, r, f = c.expects(pose)
            both = min(l, d["l"]) - max(r, d["r"])
            thin = d["l"] - d["r"] < THIN                          # a sliver at the edge of the picture: roughly there is enough
            if both < (-.15 if thin else .35 * min(l - r, d["l"] - d["r"])):
                continue
            off = max(d["lo"] - f, f - d["hi"], 0.)
            if off < max(1.3, .4 * max(f, 0.)) and (best is None or off - both < best[0]):
                best = off - both, c
        return best and best[1]

    @staticmethod
    def _agrees(c, d, pose):
        """Does the car still stand where he thinks, by this look?"""
        if c.best is None:
            return False
        l, r, f = c.expects(pose)
        lim = .09 + .12 / max(f, .5)
        a, b = d["l"] - l, r - d["r"]
        return (a < lim if d["cl"] else abs(a) < lim) and (b < lim if d["cr"] else abs(b) < lim) and max(d["lo"] - f, f - d["hi"]) < d["soft"] + .3

    def _confirm(self, pts, pose):
        """Beside a car he does not see it with the camera. Its side in the LiDAR says that the map still fits, but not how far along it he is."""
        if len(pts) < 8:
            return
        for c in self.list:
            if c.best is None or c.slip <= 5.:
                continue
            k = np.abs(_depth(np.asarray(c.best)[None], pts)[0]) < .18
            if k.sum() >= 12 and np.ptp(pts[k], axis=0).max() > .8:
                c.slip = 5.

    @staticmethod
    def _not_there(c, q, grid, occ, now):
        """Gone is a car only when he looked at its place again and again, from several sides, and neither camera nor LiDAR found anything."""
        pose = q["pose"]
        if c.best is None:
            return False
        l, r, f = c.expects(pose)
        if l > VIEW or r < -VIEW or not .6 < f < 4.5:
            return False
        if any(min(l, d["l"]) - max(r, d["r"]) > .3 * min(l - r, d["l"] - d["r"]) for d in q["list"]):
            c.away = []
            return False
        cx, cy = c.best[0] - pose[0], c.best[1] - pose[1]
        n = math.hypot(cx, cy)
        if len(occ):                                               # something in between
            f_, l_ = (occ[:, 0] - pose[0]) * cx / n + (occ[:, 1] - pose[1]) * cy / n, (occ[:, 1] - pose[1]) * cx / n - (occ[:, 0] - pose[0]) * cy / n
            if ((f_ > .3) & (f_ < f - .3) & (np.abs(l_) < .4)).sum() > 3:
                return False
        c.away = (c.away + [(now, pose[0], pose[1])])[-60:]
        places = []
        for _, x, y in c.away:
            if all(math.hypot(x - a, y - b) > .7 for a, b in places):
                places.append((x, y))
        long = now - c.away[0][0]
        if c.sure:
            if len(c.away) < 20 or len(places) < 3 or long < 45.:
                return False
        elif len(c.away) < 8 or long < 10.:
            return False
        if len(occ) and (_depth(np.asarray(c.best)[None], occ)[0] < 0.).sum() > (3 if c.sure else 25):
            return False
        return True

    @staticmethod
    def _merge(cars):
        """The same car twice: two cars do not stand in one place."""
        out = []
        for c in cars:
            if c.best is None:
                continue
            for o in out:
                a, b = hull(corners(o.best)), hull(corners(c.best))
                k = cv2.intersectConvexConvex(a.astype(np.float32), b.astype(np.float32))[0]
                if k > .1 * min(cv2.contourArea(a.astype(np.float32)), cv2.contourArea(b.astype(np.float32))):
                    if len(c.views) > len(o.views):               # the one he has looked at more often is the better one; of the other only its best guess stays for now
                        o.best, o.hulls, o.part, o.views, o.kind, a, b = c.best, c.hulls, c.part, c.views, c.kind, b, a
                    o.part = b if o.part is None else hull(np.concatenate((o.part, b)))
                    o.sure, o.slip, o.hits = o.sure or c.sure, min(o.slip, c.slip), o.hits + c.hits
                    o.fresh()
                    break
            else:
                out.append(c)
        return out

    def json(self):
        with self.lock:
            return [dict(x=round(c.best[0], 2), y=round(c.best[1], 2), a=round(c.best[2], 3), l=round(c.best[3], 2), w=round(c.best[4], 2), kind=c.kind, sure=c.sure,
                         line=np.round(c.line, 2).tolist(), m=round(c.margin(), 2)) for c in self.list if c.best is not None and c.line is not None] if self.on else []


def _cells(grid, pose, r=6.):
    """What the LiDAR has on the map around him: also weak traces count. (N, 2)"""
    if grid is None or grid.ox is None:
        return np.zeros((0, 2))
    i, j = grid.cell(pose[0], pose[1])
    h = int(r / RES)
    i0, j0 = max(i - h, 0), max(j - h, 0)
    a, b = np.nonzero(grid.ev[i0:i + h, j0:j + h] >= grid.OCC_T)
    return np.stack((grid.ox + (i0 + a + .5) * RES, grid.oy + (j0 + b + .5) * RES), 1)


def _of_it(pts, v, most=70):
    """The points that can belong to the car of this look."""
    if not len(pts):
        return pts
    x, y, a = v["at"]
    c, s = math.cos(a), math.sin(a)
    dx, dy = pts[:, 0] - x, pts[:, 1] - y
    f, l = c * dx + s * dy, c * dy - s * dx
    g = _wrap_arr(np.arctan2(l, f))
    p = pts[(f > .2) & (g < v["l"] + .03) & (g > v["r"] - .03) & (f > v["lo"] - .6) & (f < v["hi"] + 3.)]
    return p[:: len(p) // most + 1]


class Leave:
    """A zone turned up around him: he stands, then goes back the way he came until he is out of it. Nothing else."""
    STAND_S, STUCK_S, MAX_S, V = 2.0, 12.0, 60.0, .22
    LOOK_S = 1.5                               # no way back for so long: he turns to the car, a first look makes it larger than it is

    def __init__(self, now, steps):
        self.t, self.steps, self.at, self.moved, self.phase = now, list(steps), None, now, "stand"
        self.stood = tuple(steps[-1][:2]) if steps else None

    def step(self, now, pose, out):
        """out: he is outside again. -> "stop" or (vx, vy, wz). phase ends as "out" or "stuck"."""
        if out:
            self.phase = "out"
        if self.phase in ("out", "stuck"):
            return "stop"
        if now - self.t < self.STAND_S:
            self.moved = now
            return "stop"
        self.phase = "back"
        if self.at is None or math.hypot(pose[0] - self.at[0], pose[1] - self.at[1]) > .06:
            self.at, self.moved = pose[:2], now
        while self.steps and math.hypot(self.steps[-1][0] - pose[0], self.steps[-1][1] - pose[1]) < .25:
            self.steps.pop()
        if not self.steps or now - self.moved > self.STUCK_S or now - self.t > self.MAX_S:
            self.phase = "stuck"
            return "stop"
        dx, dy = self.steps[-1][0] - pose[0], self.steps[-1][1] - pose[1]
        a = wrap(math.atan2(dy, dx) - pose[2])
        if abs(a) > math.radians(120):                             # behind him, as nearly always: straight back
            return -self.V, 0., float(np.clip(1.2 * wrap(a + math.pi), -.4, .4))
        return (self.V * math.cos(a), self.V * math.sin(a), 0.) if abs(math.cos(a)) > .8 else (0., math.copysign(.25, a), 0.)
