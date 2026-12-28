"""One upright picture out of two cameras, for the app: the front camera (floor, legs) and the camera that looks up (body, face).

Both are bolted to the same body, so the angle between them stays. The two are some cm apart: what is near does not
fit by the angle alone, so the upper part is moved a little in every picture (_fit). The angle was fitted on 2026-12-23 with 15 pairs of pictures:
up 42.5 deg in every half of them; side and roll are only good to 2-3 deg. After the upper camera was moved: fit again.
Green or blue on a wall is his own head light, not the lens: do not correct it.
Only a picture to look at. Nothing that moves the robot reads it.
"""
import math
import threading
import time

import cv2
import numpy as np

import dock_vision

UP, SIDE, ROLL = 42.5, -3.0, -2.0        # deg, the upper camera as the front camera sees it
# For an upright phone and for one held sideways: width, height, deg above and below straight ahead, and
# deg from the middle to the side if the scale of the middle went on to there
TALL, WIDE = (448, 608, 60.0, -25.0, 33.0), (576, 480, 47.0, -25.0, 40.0)
SIDE_MAX = 46.0                          # deg, the most to each side
SOFT = 9.0                               # px, width of the seam
FAR = (-3.0, -5.0)                       # px, shift of the upper picture for things a few metres away
SLOPE, FADE = .6, 130.0                  # near things move the upper picture by .6 px to the left for each px up; over this height (px) that fades out
BACK = (26, 24, 23)                      # the app's background


def _rot(up, side, roll):
    a, b, c = (cv2.Rodrigues(np.array(v))[0] for v in ((math.radians(up), 0., 0.), (0., math.radians(side), 0.), (0., 0., math.radians(roll))))
    return b.dot(a).dot(c)


def _maps(x, y, ok):
    x, y = np.where(ok, x, -10).astype(np.float32), np.where(ok, y, -10).astype(np.float32)
    return cv2.convertMaps(x, y, cv2.CV_16SC2)


def _sees(ray, front, top, fx, fy, cx, cy):
    """Where the directions `ray` are in the front and in the upper picture: -> (x, y, inside), (x, y, inside)."""
    # front: lens as measured for docking. Far outside of the picture its formula folds back: leave that out
    f, k = dock_vision.LENS_F * front[0] / 1920., dock_vision.LENS_K1
    x, y = ray[..., 0] / ray[..., 2], ray[..., 1] / ray[..., 2]
    r2 = x * x + y * y
    x, y = x * (1 + k * r2) * f + front[0] / 2., y * (1 + k * r2) * f + front[1] / 2.
    low = x, y, (r2 < 1 / (-3 * k)) & (x > 1) & (x < front[0] - 2) & (y > 1) & (y < front[1] - 2)
    q = ray.dot(_rot(UP, SIDE, ROLL))
    z = np.maximum(q[..., 2], .05)
    x, y = q[..., 0] / z * fx + cx, q[..., 1] / z * fy + cy
    return low, (x, y, (q[..., 2] > .1) & (x > 1) & (x < top[0] - 2) & (y > 1) & (y < top[1] - 2))


def _ray(az, el):
    az, el = np.broadcast_arrays(az, el)
    return np.stack([np.sin(az) * np.cos(el), -np.sin(el), np.cos(az) * np.cos(el)], -1)


def _sides(el, *cams):
    """How far to the left and to the right (rad) the two cameras see, per row. They see least where they meet."""
    az = np.radians(np.arange(0., SIDE_MAX + .1, .25))
    out = []
    for s in (-1, 1):
        low, up = _sees(_ray(s * az[None], el[:, None]), *cams)
        n = np.logical_and.accumulate(low[2] | up[2], 1).sum(1)
        a = az[np.clip(n - 1, 0, None)].astype(np.float32)[:, None]
        a = cv2.erode(a, np.ones((121, 1), np.uint8))                       # smooth along the height, and never more than they see
        out.append(cv2.GaussianBlur(a, (1, 181), 38, borderType=cv2.BORDER_REPLICATE)[:, 0])
    return out


class Both:
    def __init__(self, front, top, fx, fy, cx, cy, shape=TALL):
        """front, top: (width, height) of the pictures; fx.. of the upper camera."""
        self.key = (front, top)
        self.shape = W, H, TOP, BOTTOM, MIDDLE = shape
        cams = front, top, fx, fy, cx, cy
        el = np.radians(TOP - (np.arange(H) + .5) * (TOP - BOTTOM) / H)
        left, right = _sides(el, *cams)
        # the middle has the same scale everywhere, so a face stays a face; only the outer parts are drawn wider or
        # narrower, so that each row shows all there is to the sides and no corner is empty
        u = ((np.arange(W) + .5) / W * 2 - 1)[None]
        m = math.radians(MIDDLE)
        self.az = m * u + (np.where(u < 0, left[:, None], right[:, None]) - m) * u ** 3
        self.el = el
        self.layout = {"top": TOP, "bottom": BOTTOM, "middle": MIDDLE, "left": np.round(np.degrees(left[::8]), 1).tolist(), "right": np.round(np.degrees(right[::8]), 1).tolist()}
        low, high = _sees(_ray(self.az, el[:, None]), *cams)
        self.low, self.high = ok, up = low[2], high[2]
        self.front = _maps(*low)
        self.top = _maps(np.clip(high[0], 1, top[0] - 2), np.clip(high[1], 1, top[1] - 2), np.ones_like(up))
        rows = np.nonzero((ok & up)[:, W // 4:-W // 4].all(1))[0]          # what both cameras see
        self.r0, self.r1 = (int(rows[0]), int(rows[-1]) + 1) if len(rows) else (0, 0)
        self.t0 = max(0, self.r0 - 40)
        self.r1 = min(H, int(np.nonzero(up.any(1))[0][-1]) + 1)
        half_size = lambda m: m[self.t0:self.r1][:(self.r1 - self.t0) // 2 * 2:2, ::2]  # noqa: E731
        self.r1 -= (self.r1 - self.t0) % 2
        mid = np.abs(u) < .7                                                   # there the scale is the same in every row
        self.masks = [half_size(ok & mid), half_size(up & mid)]
        self.bins = np.radians(np.arange(-70., 70., .25))                      # direction -> column, for every row
        self.col = np.stack([np.interp(self.bins, a, np.arange(W), -40, W + 40) for a in self.az[:self.r1]]).astype(np.float32)
        self.shift, self.gain, self.rest, self.seam, self.k = np.array(FAR), None, None, None, 0
        self.yy, self.xx = np.mgrid[0:self.r1, 0:W].astype(np.float32)
        d = np.clip((self.r0 - self.yy) / FADE, 0, 1)
        self.fade = 1 - d * d * (3 - 2 * d)                                # further up nothing has to fit: the shift fades out

    def _match(self, dx, dy):
        """How alike both pictures are where they overlap (-1..1) with the upper one moved by dx, dy (half-size pixels)."""
        a, b, la, lb = self.small
        h = a.shape[0]
        y0, y1, x0, x1 = max(0, dy), min(h, h + dy), max(0, dx), min(a.shape[1], a.shape[1] + dx)
        m = la[y0:y1, x0:x1] & lb[y0 - dy:y1 - dy, x0 - dx:x1 - dx]
        n = int(np.count_nonzero(m))
        if n < 600:
            return -1.
        p, q = a[y0:y1, x0:x1][m], b[y0 - dy:y1 - dy, x0 - dx:x1 - dx][m]
        p, q = p - p.mean(), q - q.mean()
        sp, sq = float(p.dot(p)) / n, float(q.dot(q)) / n
        return float(p.dot(q)) / n / math.sqrt(sp * sq) if min(sp, sq) > 20. else -1.           # a plain wall fits everywhere

    def _fit(self, a, b):
        """How far the upper picture has to move so that it goes on where the lower one ends: the cameras are a few cm apart, so that
        depends on how far away things are. A plain wall tells nothing: then it goes back to what fits a few metres away."""
        s = slice(self.t0, self.r1)
        g = lambda i: cv2.resize(cv2.cvtColor(i[s], cv2.COLOR_BGR2GRAY), None, fx=.5, fy=.5, interpolation=cv2.INTER_AREA).astype(np.float32)  # noqa: E731
        self.small = [g(a), g(b)] + self.masks
        x, y = [int(round(v / 2)) for v in self.shift]
        near = [(i, j) for i in range(x - 2, x + 3) for j in range(y - 2, y + 3)]
        wide = [(int(round(j * SLOPE)) + i, j) for j in range(-22, 4) for i in range(-4, 5, 2)] if self.k % 12 == 0 else []
        best, at = max((self._match(i, j), (i, j)) for i, j in near + wide)
        if best > .6 and -24 < at[1] < 5:
            fine, near = np.array(at, float) * 2, .4
        else:
            fine, near = np.array(FAR), .08
        self.shift = fine if self.k == 0 else self.shift + near * (fine - self.shift)

    def _colours(self, a, b, ok):
        """The two cameras expose differently: b as bright and as coloured as a where they meet. One value for the whole picture,
        and what is left column by column, but that only near the seam: further up it left coloured clouds. All of it changes slowly."""
        p, q = a[ok][::5], b[ok][::5]
        k = (q.min(1) > 25) & (q.max(1) < 235) & (p.max(1) < 235)              # not what is too dark or too bright to tell
        if k.sum() > 100:
            want = np.clip(np.median(p[k] / q[k], 0), .6, 1.7).astype(np.float32)
            self.gain = want if self.gain is None else self.gain + .2 * (want - self.gain)
        elif self.gain is None:
            self.gain = np.ones(3, np.float32)
        w = (ok & (b.min(2) > 25) & (a.min(2) > 25)).astype(np.float32)[..., None]
        if self.seam is not None:                                          # just there, not where they no longer touch: his own light is
            w = w * np.exp(-((np.arange(len(a))[:, None] - self.seam[None]) / 7.) ** 2)[..., None].astype(np.float32)      # stronger further up
        w = w * (np.abs(a - b * self.gain).max(2) < .14 * a.max(2))[..., None]       # the edge of something, a little beside itself in the other picture, tells no colour
        s = lambda i: cv2.GaussianBlur((i * w).sum(0)[None], (0, 0), 32, borderType=cv2.BORDER_REPLICATE)  # noqa: E731
        n = 2. * float(s(np.ones_like(a)).max()) + 1.
        want = np.clip((s(a) + n) / (s(b * self.gain) + n), .75, 1.3) - 1
        self.rest = want if self.rest is None else self.rest + .2 * (want - self.rest)

    def _path(self, a, b, ok):
        """The seam runs where the two pictures differ least, not straight through a face."""
        c = np.abs(a - b).sum(2) + np.where(ok, 0, 3000.)
        c = cv2.blur(c.astype(np.float32), (3, 3))
        if self.seam is not None and self.k:                               # and stays where it was, unless another way is clearly better
            c += np.minimum(np.abs(np.arange(len(c))[:, None] - self.seam[None]), 12) * 1.5
        n, d = len(c), c.copy()
        W = c.shape[1]
        for x in range(1, W):
            p = np.pad(d[:, x - 1], 1, mode="constant", constant_values=1e9)
            d[:, x] += np.minimum(np.minimum(p[:-2] + 4, p[2:] + 4), p[1:-1])
        y = np.empty(W, int)
        y[-1] = int(d[:, -1].argmin())
        for x in range(W - 1, 0, -1):
            o = [i for i in (y[x], y[x] - 1, y[x] + 1) if 0 <= i < n]
            y[x - 1] = min(o, key=lambda i: d[i, x - 1] + (0 if i == y[x] else 4))
        self.seam = cv2.blur(y[None].astype(np.float32), (9, 1))[0]

    def picture(self, front, top):
        """top None: no fresh picture from the upper camera, its part stays empty."""
        out = cv2.remap(front, self.front[0], self.front[1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=BACK)
        if top is None or self.r1 - self.r0 < 8:
            return out
        t0, r1 = self.t0, self.r1
        b = cv2.remap(top, self.top[0][:r1], self.top[1][:r1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        if self.k % 3 == 0:                              # not everything in the same picture: he has little to spare
            self._fit(out, b)
        dx, dy = self.shift
        my = self.yy - self.fade * np.float32(dy)
        turn = self.az[:r1] - self.fade * (dx / (self.shape[0] / 2.) * math.radians(self.shape[4]))        # as an angle: a px is not the same everywhere
        mx = cv2.remap(self.col, ((turn - self.bins[0]) / (self.bins[1] - self.bins[0])).astype(np.float32), my.astype(np.float32),
                       cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        b = cv2.remap(b, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        high = cv2.remap(self.high[:r1].astype(np.uint8), mx[t0:], my[t0:], cv2.INTER_NEAREST) > 0
        both = high & self.low[t0:r1]
        a, c = out[t0:r1].astype(np.float32), b[t0:].astype(np.float32)
        if self.k % 6 == 1 or self.gain is None:
            self._colours(a, c, both)
        f0 = max(0, self.r0 - int(FADE))                 # above it one value for all: a table is quick
        lut = np.clip(np.arange(256)[:, None] * self.gain, 0, 255).astype(np.uint8)[:, None, :]
        out[:f0] = cv2.LUT(b[:f0], lut)
        b = b[f0:].astype(np.float32) * (self.gain * (1 + self.rest * self.fade[f0:, :, None])).astype(np.float32)
        c = b[t0 - f0:]
        if self.k % 6 == 2 or self.seam is None:
            self._path(a, c, both)
        self.k += 1
        mix = np.clip((self.seam[None] + SOFT / 2. - np.arange(r1 - t0)[:, None]) / SOFT, 0, 1)       # 1: the upper camera
        mix = np.where(self.low[t0:r1], np.where(high, mix, 0), 1.)[..., None].astype(np.float32)
        out[t0:r1] = np.clip(a * (1 - mix) + c * mix, 0, 255).astype(np.uint8)
        out[f0:t0] = np.clip(b[:t0 - f0], 0, 255).astype(np.uint8)
        return out


class BothStream:
    """JPEGs for the app. Made once per front picture, however many phones watch."""
    GAP_S = 0.05

    def __init__(self, sensors, cam, shape=TALL):
        self.shape = shape
        self.sensors, self.cam = sensors, cam            # dock.DockSensors, perception.Camera
        self.lock, self.both = threading.Lock(), None
        self.jpeg, self.n, self.t = None, -1, -1e9

    def latest(self):
        front, n = self.sensors.raw, self.sensors.raw_n
        with self.lock:
            if front is None or n == self.n or time.monotonic() - self.t < self.GAP_S:
                return self.jpeg, self.n
            top, _, t = self.cam.latest()
            if top is None or time.time() - t > 1.0:     # an old face above new legs would be a lie
                top = None
            c = self.cam
            key = (front.shape[1::-1], (c.W, c.H))
            if self.both is None or self.both.key != key:
                self.both = Both(key[0], key[1], c.fx, c.fy, c.cx, c.cy, self.shape)
            ok, buf = cv2.imencode(".jpg", self.both.picture(front, top), [cv2.IMWRITE_JPEG_QUALITY, 70])
            if ok:
                self.jpeg, self.n, self.t = buf.tobytes(), n, time.monotonic()
            return self.jpeg, self.n

    def frames(self):
        self.sensors.watch(1)
        last = -1
        try:
            while True:
                j, n = self.latest()
                if j is not None and n != last:
                    last = n
                    yield j
                time.sleep(.015)
        finally:
            self.sensors.watch(-1)


HIGH = {"person": 1.72, "robot": 1.4, "table": .8, "chair": .95, "sofa": .9, "plant": 1.2, "screen": 1.4, "bag": .5, "fridge": 1.7, "animal": .5}


def names(pose, people, things, free=None, height=.35, ahead=.3, far=4.5):
    """What stands where in the picture, out of the same list as the map (scene.py): [[kind, name or None, deg to the right, deg up]].
    free(angles): how far it is clear from the middle of the robot in these map directions: what is behind a wall has no name."""
    out = []
    for q in [dict(p, k="robot" if p.get("robot") else "person") for p in people] + list(things):
        if q["k"] not in HIGH:
            continue
        dx, dy = q["x"] - pose[0], q["y"] - pose[1]
        d, a = math.hypot(dx, dy), math.atan2(dy, dx)
        c, s = math.cos(pose[2]), math.sin(pose[2])
        x, y = c * dx + s * dy - ahead, c * dy - s * dx
        r = math.hypot(x, y)
        if x < .1 or r > far:
            continue
        if free is not None and q["k"] not in ("person", "robot") and float(free([a])[0]) < d - max(q.get("l", .5), q.get("w", .5)) / 2 - .35:
            continue
        out.append([q["k"], q.get("name"), round(-math.degrees(math.atan2(y, x)), 1), round(math.degrees(math.atan2(HIGH[q["k"]] - height, r)), 1)])
    return out
