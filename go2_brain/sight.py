"""Neo's two cameras.

    depth camera (RealSense) on his back, looks about 45 deg up:  faces, raised hands and distance of people close by
    front camera (Go2 head), looks straight ahead:                furniture, children, people further away. No depth: the LiDAR tells how far

Both answer in the same form: (direction, forward distance) over the floor, seen from the depth camera's place.
"""
import math
import threading
import time

import numpy as np

FRONT_X, FRONT_H = 0.30, 0.35        # m, front camera ahead of the body centre, above the floor when he stands
LENS_F, LENS_K1 = 1178.7, -0.281     # front camera at 1920 px width (as in dock_vision)


class View:
    """A camera that knows where up is. Needs fx, fy, cx, cy and up (unit vector in camera coordinates: x right, y down, z ahead)."""
    up = np.array([0.0, -1.0, 0.0])

    def axes(self):
        """up, forward and left over the floor, in camera coordinates."""
        u = np.asarray(self.up, float).copy()
        f = np.array([0.0, 0.0, 1.0]) - u[2] * u
        f /= np.linalg.norm(f) + 1e-9
        return u, f, np.cross(u, f)

    def pitch_deg(self):
        """Positive = looks down, negative = looks up."""
        return math.degrees(math.asin(float(np.clip(-self.up[2], -1, 1))))

    def bearing(self, box):
        """Direction over the floor of the middle of a box, rad, + = left."""
        _, f, left = self.axes()
        r = np.array([((box[0] + box[2]) / 2 - self.cx) / self.fx, ((box[1] + box[3]) / 2 - self.cy) / self.fy, 1.0])
        return math.atan2(float(r @ left), float(r @ f))

    def ahead(self, depth, box, crop, pct, lo=.2, hi=8.0, least=20):
        """Forward distance over the floor. A depth picture holds the distance along the lens: 45 deg up that is something else.
        crop: part of the box (left, top, right, bottom, each 0..1)."""
        x1, y1, x2, y2 = [float(v) for v in box]
        w, h = x2 - x1, y2 - y1
        ax, bx = max(0, int(x1 + crop[0] * w)), max(1, int(x1 + crop[2] * w))
        ay, by = max(0, int(y1 + crop[1] * h)), max(1, int(y1 + crop[3] * h))
        z = depth[ay:by, ax:bx]
        if z.size == 0:
            return None
        _, f, _ = self.axes()
        v, u = np.mgrid[ay:ay + z.shape[0], ax:ax + z.shape[1]]
        d = z * (f[0] * (u - self.cx) / self.fx + f[1] * (v - self.cy) / self.fy + f[2])
        d = d[(z > lo) & (z < hi) & (d > .1)]
        return float(np.percentile(d, pct)) if d.size > least else None


def front_ray(u, v, w, h):
    """Pixel of the front camera -> (tan right, tan down), without the bend of the lens."""
    f = LENS_F * w / 1920.0
    xd, yd = (u - w / 2.0) / f, (v - h / 2.0) / f
    rd = math.hypot(xd, yd)
    r = q = min(rd, .70)                     # the lens numbers hold up to here; the last degrees at the edge are rough
    for _ in range(12):
        r = q / (1.0 + LENS_K1 * r * r)
    k = r / q if q > 1e-6 else 1.0
    return xd * k, yd * k


def front_place(box, w, h, pts, nose_up=0.0, height=FRONT_H):
    """Where is the thing in this box of the front picture? pts: (N,2) LiDAR obstacles now, robot coordinates.
    -> (direction, forward distance or None, width), seen from the front camera."""
    ym = (box[1] + box[3]) / 2
    a, _ = front_ray(box[0], ym, w, h)
    b, _ = front_ray(box[2], ym, w, h)
    mid = (a + b) / 2
    foot = None                              # where it stands on the floor
    if box[3] < h - .02 * h and height:
        down = math.atan(front_ray((box[0] + box[2]) / 2, box[3], w, h)[1]) - nose_up
        if down > math.radians(2.5):
            foot = height / math.tan(down)
    dist = None
    if pts is not None and len(pts):
        p = np.asarray(pts, float)
        x, y = p[:, 0] - FRONT_X, p[:, 1]
        with np.errstate(divide="ignore", invalid="ignore"):
            t = -y / x
        d = np.sort(x[(x > .15) & (x < 6.5) & (t > a + .15 * (b - a)) & (t < b - .15 * (b - a))])
        heaps = [c for c in np.split(d, np.where(np.diff(d) > .3)[0] + 1) if len(c) >= 3] if len(d) else []
        near = [float(np.percentile(c, 25)) for c in heaps]
        if near and foot is None:
            dist = near[0]
        elif near:
            n = min(near, key=lambda q: abs(q - foot))
            dist = n if abs(n - foot) < max(.5, .35 * foot) else None
    if dist is None and foot is not None and foot < 4.5:
        dist = foot
    return -math.atan(mid), dist, (b - a) * (dist or 0.0)


def shift(a, d, cam_x):
    """From the front camera's place to the depth camera's place."""
    ahead = max(.05, d + FRONT_X - cam_x)
    return math.atan2(d * math.tan(a), ahead), ahead


def pairs(top, front, apart=math.radians(15), near=.7, off=1.0):
    """The same person in both cameras. top, front: [(direction, forward distance or None, ...)].
    -> [(index in top or None, index in front or None)], everybody once. Two people in one line stay two: their distances tell."""
    todo = []
    for i, p in enumerate(top):
        for j, q in enumerate(front):
            a = abs(p[0] - q[0])
            if p[1] is None or q[1] is None:
                if a < apart:
                    todo.append((a / apart, i, j))
                continue
            m = math.hypot(p[1] - q[1], p[1] * math.tan(p[0]) - q[1] * math.tan(q[0]))
            if m < near or a < apart and abs(p[1] - q[1]) < off:
                todo.append((min(m / near, a / apart), i, j))
    of, used = {}, set()
    for _, i, j in sorted(todo):
        if i not in of and j not in used:
            of[i] = j
            used.add(j)

    def again(q):                                # a second box around somebody who is counted already: legs and body apart
        return q[1] is not None and any(front[j][1] is not None and math.hypot(q[1] - front[j][1], q[1] * math.tan(q[0]) - front[j][1] * math.tan(front[j][0])) < .3 for j in used)
    return [(i, of.get(i)) for i in range(len(top))] + [(None, j) for j, q in enumerate(front) if j not in used and not again(q)]


def one(p, q):
    """One person out of what both cameras say, each (direction, distance or None, hands up) or None. The depth camera measures; what it can not see,
    the front camera adds."""
    if p is None or q is None:
        return tuple(p or q)
    return (p[0], p[1] if p[1] is not None else q[1], max(p[2], q[2])) if len(p) > 2 else (p[0], p[1] if p[1] is not None else q[1])


def merge(top, front, apart=math.radians(15)):
    """People of both cameras, each once. Who the depth camera sees counts from there: it measures the distance."""
    return [one(top[i] if i is not None else None, front[j] if j is not None else None) for i, j in pairs(top, front, apart)]


def step_between(then, now):
    """How he moved between two places on the map (x, y, yaw): (ahead, left, turned), seen from the first. None when that is not known, or the map jumped."""
    if then is None or now is None:
        return None
    dx, dy, c, s = now[0] - then[0], now[1] - then[1], math.cos(then[2]), math.sin(then[2])
    return (c * dx + s * dy, c * dy - s * dx, (now[2] - then[2] + math.pi) % (2 * math.pi) - math.pi) if math.hypot(dx, dy) < 1.0 else None


def from_here(a, d, step, cam_x):
    """Somebody seen from the first place, as seen from the second. -> (direction, forward distance or None), None when he is beside or behind him now."""
    if step is None:
        return a, d
    if d is None:
        a = a - step[2]
        return (a, None) if abs(a) < math.radians(80) else None
    x, y = cam_x + d - step[0], d * math.tan(a) - step[1]
    c, s = math.cos(step[2]), math.sin(step[2])
    ahead, left = c * x + s * y - cam_x, c * y - s * x
    return (math.atan2(left, ahead), ahead) if ahead > .1 else None


def points_there(pts, step):
    """LiDAR points from the second place, as seen from the first."""
    if step is None or pts is None or not len(pts):
        return pts
    c, s, p = math.cos(step[2]), math.sin(step[2]), np.asarray(pts, float)
    return np.stack([c * p[:, 0] - s * p[:, 1] + step[0], s * p[:, 0] + c * p[:, 1] + step[1]], 1)


class FrontEye:
    """Front camera pictures, only while somebody wants them. Own thread: a picture that never comes holds up nobody."""
    PERIOD = 0.25

    def __init__(self, log=print, camera=None, busy=lambda: False):
        self.log, self.camera, self.busy = log, camera, busy
        self.until, self.img, self.t = -1e9, None, 0.0
        self.said = False
        threading.Thread(target=self._run, name="front eye", daemon=True).start()

    def want(self, seconds=2.0):
        self.until = max(self.until, time.monotonic() + seconds)

    def latest(self, age=0.6):
        """(picture, time.time() it was taken) or (None, 0)."""
        img, t = self.img, self.t
        return (img, t) if img is not None and time.time() - t < age else (None, 0.0)

    def _run(self):
        while True:
            t0 = time.monotonic()
            if t0 >= self.until or self.busy():           # docking needs this camera for itself
                time.sleep(.05)
                continue
            try:
                if self.camera is None:
                    from dock_vision import FrontCamera
                    self.camera = FrontCamera()
                t = time.time()
                img = self.camera.grab()
                if img is not None:
                    self.img, self.t = img, t
                    self.said = False
            except Exception as e:  # noqa: BLE001  without it: the depth camera alone, as before
                if not self.said:
                    self.log("Front camera: {!r}".format(e))
                self.said = True
                time.sleep(3)
            time.sleep(max(.01, self.PERIOD - (time.monotonic() - t0)))


class FaceEyes:
    """Pictures for the face recognition: the camera that looks up first, then the front camera, in turns."""

    def __init__(self, top=None, front=None):
        self.top, self.front, self.t, self.turn = top, front, {}, 0

    def grab(self):
        for _ in range(2):
            self.turn ^= 1
            img = None
            if self.turn and self.top is not None:
                img, _, t = self.top.latest()
            elif not self.turn and self.front is not None:
                self.front.want()
                img, t = self.front.latest()
            if img is not None and t != self.t.get(self.turn) and time.time() - t < .6:
                self.t[self.turn] = t
                return img
        return None
