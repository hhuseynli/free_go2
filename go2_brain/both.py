"""One upright picture out of two cameras, for the app: the front camera (floor, legs) and the camera that looks up (body, face).

Both are bolted to the same body, so the angle between them stays. It was fitted on 2026-12-23 with 15 pairs of pictures:
up 42.5 deg in every half of them; side and roll are only good to 2-3 deg. After the upper camera was moved: fit again.
Only a picture to look at. Nothing that moves the robot reads it.
"""
import math
import threading
import time

import cv2
import numpy as np

import dock_vision

UP, SIDE, ROLL = 42.5, -3.0, -2.0        # deg, the upper camera as the front camera sees it
W, H, PX = 448, 608, 288.0               # picture; PX = pixels per radian
TOP, BOTTOM = 66.0, -26.0                # deg above and below straight ahead
SOFT = 11.0                              # px, width of the seam
BACK = (26, 24, 23)                      # the app's background


def _rot(up, side, roll):
    a, b, c = (cv2.Rodrigues(np.array(v))[0] for v in ((math.radians(up), 0., 0.), (0., math.radians(side), 0.), (0., 0., math.radians(roll))))
    return b.dot(a).dot(c)


def _maps(x, y, ok):
    x, y = np.where(ok, x, -10).astype(np.float32), np.where(ok, y, -10).astype(np.float32)
    return cv2.convertMaps(x, y, cv2.CV_16SC2)


class Both:
    def __init__(self, front, top, fx, fy, cx, cy):
        """front, top: (width, height) of the pictures; fx.. of the upper camera."""
        self.key = (front, top)
        u, v = np.meshgrid(np.arange(W), np.arange(H))
        az, el = (u - W / 2.) / PX, np.radians(TOP - v * (TOP - BOTTOM) / H)
        ray = np.stack([np.sin(az) * np.cos(el), -np.sin(el), np.cos(az) * np.cos(el)], -1)
        # front: lens as measured for docking. Far outside of the picture its formula folds back: leave that out
        f, k = dock_vision.LENS_F * front[0] / 1920., dock_vision.LENS_K1
        x, y = ray[..., 0] / ray[..., 2], ray[..., 1] / ray[..., 2]
        r2 = x * x + y * y
        x, y = x * (1 + k * r2) * f + front[0] / 2., y * (1 + k * r2) * f + front[1] / 2.
        ok = (r2 < 1 / (-3 * k)) & (x > 1) & (x < front[0] - 2) & (y > 1) & (y < front[1] - 2)
        self.front = _maps(x, y, ok)
        q = ray.dot(_rot(UP, SIDE, ROLL))
        z = np.maximum(q[..., 2], .05)
        x, y = q[..., 0] / z * fx + cx, q[..., 1] / z * fy + cy
        up = (q[..., 2] > .1) & (x > 1) & (x < top[0] - 2) & (y > 1) & (y < top[1] - 2)
        self.top = _maps(x, y, up)
        inside = cv2.distanceTransform(np.pad(up, 1, mode="constant").astype(np.uint8), cv2.DIST_L2, 3)[1:-1, 1:-1]
        a = np.where(ok, np.clip(inside / SOFT, 0, 1), up.astype(np.float32))
        seam = np.nonzero(((a > 0) & (a < 1)).any(1))[0]
        self.rows = slice(int(seam[0]), int(seam[-1]) + 1) if len(seam) else slice(0, 0)      # blending is slow: only there
        self.a = np.repeat((a[self.rows] * 256).astype(np.uint16)[..., None], 3, 2)
        self.b = 256 - self.a
        self.upper = (a >= 1).astype(np.uint8) * 255
        yy, xx = np.nonzero(ok & up)
        self.strip = yy[::23], xx[::23]                  # some points both cameras see
        self.gain, self.k = np.ones(3), 0

    def picture(self, front, top):
        """top None: no fresh picture from the upper camera, its part stays empty."""
        out = cv2.remap(front, self.front[0], self.front[1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=BACK)
        if top is None:
            return out
        b = cv2.remap(top, self.top[0], self.top[1], cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=BACK)
        if len(self.strip[0]) > 20:                      # the two cameras expose differently: bring the upper one closer, slowly
            if self.k % 5 == 0:
                want = np.clip((out[self.strip].mean(0) + 8) / (b[self.strip].mean(0) + 8), .8, 1.3)
                self.gain += (.3 if self.k else 1.) * (want - self.gain)
                self.lut = np.clip(np.arange(256)[:, None] * self.gain, 0, 255).astype(np.uint8)[:, None, :]
            self.k += 1
            b = cv2.LUT(b, self.lut)
        r = self.rows
        mix = ((out[r] * self.b + b[r] * self.a) >> 8).astype(np.uint8)
        cv2.copyTo(b, self.upper, out)
        out[r] = mix
        return out


class BothStream:
    """JPEGs for the app. Made once per front picture, however many phones watch."""
    GAP_S = 0.12

    def __init__(self, sensors, cam):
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
                self.both = Both(key[0], key[1], c.fx, c.fy, c.cx, c.cy)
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
                time.sleep(.03)
        finally:
            self.sensors.watch(-1)
