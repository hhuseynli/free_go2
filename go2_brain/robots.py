"""Is that a person or a humanoid robot (or a shop dummy)? YOLO takes them for people. A robot gets no greeting, no card and no
question about its face, and the app shows it as a robot. For that only: whatever keeps him careful near people (following,
obstacles, "persons" in camera_worker) counts a robot as somebody, as before.

Two looks, both learned from openly licensed pictures (robots.json; numbers in README):
  every picture    how sure YOLO is of eyes and nose, skin colour of head and hands
  now and then     what SFace, the face recogniser that is on the robot anyway, makes of the "face". A visor or a dummy's head gives it
                   little to go by. 0.13 s of CPU, own thread, only while it is not decided. The 128 numbers are used once and forgotten
Several looks at the same place are put together. Not decided yet, for example somebody who shows only his back: no greeting yet.

A raised hand, a wave or calling "Neo" always counts as a person, whatever the looks say."""
import json
import math
import os
import threading
import time

import cv2
import numpy as np

import gestures

HERE = os.path.dirname(os.path.abspath(__file__))


def head_box(kp):
    """A square around the head: from the joints of the face, else above the shoulders. None: no head in the picture."""
    k = np.asarray(kp, float)
    f, sh = k[:5][k[:5, 2] > .3], k[5:7]
    wide = abs(sh[0, 0] - sh[1, 0]) if sh[:, 2].min() > .5 else 0.0
    if len(f) >= 2:
        c, s = f[:, :2].mean(0), max(2.2 * np.ptp(f[:, 0]), .6 * wide, 1.6 * np.ptp(f[:, 1]))
    elif wide:
        c, s = np.array([sh[:, 0].mean(), sh[:, 1].mean() - .55 * wide]), .7 * wide
    else:
        return None
    s = max(s, 12.0)
    return c[0] - .65 * s, c[1] - .7 * s, c[0] + .65 * s, c[1] + .6 * s


def _cut(img, box, n):
    x1, y1, x2, y2 = [int(v) for v in box]
    c = img[max(0, y1):max(0, y2), max(0, x1):max(0, x2)]
    return cv2.resize(c, (n, n), interpolation=cv2.INTER_AREA) if min(c.shape[:2]) >= 6 else None


def _skin(bgr):
    """(share of skin colour, how red, how blue): the same for light and dark skin, a visor and white plastic have none."""
    q = cv2.cvtColor(bgr, cv2.COLOR_BGR2YCrCb).reshape(-1, 3).astype(float)
    y, r, b = q[:, 0], q[:, 1], q[:, 2]
    return ((r > 135) & (r < 180) & (b > 80) & (b < 128) & (y > 25)).mean(), (r.mean() - 128) / 20, (b.mean() - 128) / 20, y.std() / 20


def features(img, kp):
    """17 numbers of one picture, or None without a head."""
    k = np.asarray(kp, float)
    box = head_box(k)
    c = _cut(img, box, 32) if box is not None else None
    if c is None:
        return None
    hsv = cv2.cvtColor(c, cv2.COLOR_BGR2HSV).reshape(-1, 3).astype(float)
    hands = []
    for wrist, elbow in ((9, 7), (10, 8)):
        if k[wrist, 2] > .6 and k[elbow, 2] > .5:                  # the hand is a little further than the wrist
            d = k[wrist, :2] - k[elbow, :2]
            q, r = k[wrist, :2] + .25 * d, max(6, .22 * math.hypot(*d))
            p = _cut(img, (q[0] - r, q[1] - r, q[0] + r, q[1] + r), 16)
            hands += [_skin(p)[0]] if p is not None else []
    return np.r_[k[:5, 2], k[:5, 2].mean(), k[:3, 2].min(), _skin(c[6:26, 6:26]), hsv[:, 1].mean() / 100, hsv[:, 1].std() / 50,
                 hsv[:, 2].mean() / 100, hsv[:, 2].std() / 50, max(hands) if hands else 0.0, float(bool(hands))]


def face_of(img, kp, eyes=10.0, sure=.3):
    """The face upright, 112 x 112, or None. Less strict than faces.py: a robot's head only looks a little like a face."""
    from faces import PLACE
    p = np.asarray(kp, float)[[2, 1, 0]]                           # right eye, left eye, nose
    if p[:, 2].min() < sure or math.hypot(*(p[1, :2] - p[0, :2])) < eyes:
        return None
    A = np.concatenate([[[x, -y, 1, 0], [y, x, 0, 1]] for x, y, _ in p])
    a, b, tx, ty = np.linalg.lstsq(A, PLACE.ravel(), rcond=None)[0]
    return cv2.warpAffine(img, np.array([[a, -b, tx], [b, a, ty]], np.float32), (112, 112))


class One:
    """Somebody at a place, and what the looks said so far. + person, - robot."""
    DOUBT_S = 2.5                    # not clear after so long in view: greeted anyway. A visitor who is ignored is worse than a greeted dummy (the user, 2026-12-24)
    HAND_S, SIGN_S = 0.65, 90.0      # longer than one picture of the front camera counts / long enough for a greeting with card and introduction

    def __init__(self, x, y, now):
        self.x, self.y, self.t, self.since = x, y, now, now
        self.c, self.n, self.f, self.m = 0.0, 0, 0.0, 0            # mean and number of looks: every picture / the face
        self.kind, self.asked = None, -1e9
        self.up_t, self.wave, self.sign_t = None, gestures.Wave(), -1e9      # a hand is up since; when this one last did what only a person does

    def saw(self, score):
        self.n = min(self.n + 1, 15)
        self.c += (score - self.c) / self.n

    def saw_face(self, score):
        self.m = min(self.m + 1, 8)
        self.f += (score - self.f) / self.m

    def decide(self):
        s = self.f + .5 * self.c
        if self.m >= 2 and (s > .5 or self.m >= 5 and s > 0):
            self.kind = "person"
        elif self.m >= 2 and (s < -1 or self.m >= 5 and s < -.5) or not self.m and self.n >= 6 and self.c < -1.5 and self.kind is None:
            self.kind = "robot"
        elif self.m < 2 and self.n >= 12 and self.c > .3 and self.kind is None:
            self.kind = "person"                                   # no face to see (from behind, a mask), but nothing speaks for a robot
        return self.kind

    def sign(self, now, up, arms):
        """A hand that is up for a moment (one odd picture is none), or a wave."""
        self.up_t = (now if self.up_t is None else self.up_t) if up else None
        if self.wave.look(now, arms) or up and now - self.up_t >= self.HAND_S:
            self.sign_t = now

    def what(self, now):
        if now - self.sign_t < self.SIGN_S or self.kind is None and (self.up_t is not None or self.t - self.since >= self.DOUBT_S):
            return "person"
        return self.kind

    def again(self, now):
        """He comes back to it: what he sees now counts more than what he saw then. Somebody else may stand there."""
        self.since = now
        self.n, self.m = min(self.n, 3), min(self.m, 1)


class Kinds:
    FACE_S, SURE_S = 0.35, 5.0       # a look at the face of the same one this often, once decided this often
    PERSON_S, ROBOT_S = 8.0, 120.0   # so long he remembers who stood there. A robot not longer: a visitor may stand there next
    CALL_S = 8.0                     # after "Neo": so long he looks who called

    def __init__(self, log=print, embed=None, model=os.path.join(HERE, "robots.json")):
        """embed: face -> 128 numbers (faces.Embed). Without its model only a sure robot is a robot, and everybody else a person, as before."""
        self.log, self.embed, self.strict = log, embed, True
        self.lock, self.all, self.job, self.wake, self.at = threading.Lock(), [], None, threading.Event(), (None, -1e9)
        with open(model) as f:
            d = json.load(f)
        self.call_t = -1e9
        self.w = {k: np.array(d[k], float) for k in ("picture", "face")}
        threading.Thread(target=self._run, name="robots", daemon=True).start()

    def mark(self, img, p):
        """What one picture says about one body: (score or None, face or None). About a millisecond."""
        x = features(img, p["kp"])
        return None if x is None else float(x @ self.w["picture"][:-1] + self.w["picture"][-1]), face_of(img, p["kp"])

    def face_score(self, v):
        v = np.r_[v, np.linalg.norm(v)]
        return float(v @ self.w["face"][:-1] + self.w["face"][-1])

    @staticmethod
    def _place(pose, a, d):
        """On the map; without a distance somewhere in that direction."""
        x, y, yaw = pose if pose is not None else (0.0, 0.0, 0.0)
        d = 1.8 if d is None else d
        f, l = .3 + d, d * math.tan(a)
        return x + math.cos(yaw) * f - math.sin(yaw) * l, y + math.sin(yaw) * f + math.cos(yaw) * l

    def judge(self, now, pose, people):
        """people: [(direction, distance or None, [marks], a hand is up, gestures.read)], the last two may be left out. -> ["person", "robot" or None (not decided yet)]"""
        pose = tuple(pose[:3]) if pose is not None else None
        with self.lock:
            old, t = self.at
            if (pose is None) != (old is None) or pose is not None and now - t < 1.0 and math.hypot(pose[0] - old[0], pose[1] - old[1]) > 1.5:
                self.all = []                                      # another map: the places mean nothing any more
            self.at = pose, now
            self.all = [o for o in self.all if now - o.t < (self.ROBOT_S if o.kind == "robot" else self.PERSON_S) or now - o.sign_t < o.SIGN_S]
            at = [self._place(pose, q[0], q[1]) for q in people]
            far = sorted((math.hypot(o.x - x, o.y - y), i, j) for i, (x, y) in enumerate(at) for j, o in enumerate(self.all))
            who, used = {}, set()
            for m, i, j in far:
                o = self.all[j]
                if i in who or j in used or m > (1.0 if people[i][1] is None else .7 if now - o.t < 1.5 else .45):
                    continue
                who[i] = o
                used.add(j)
            here = []
            for i, (x, y) in enumerate(at):
                o = who.get(i)
                if o is None:
                    o = One(x, y, now)
                    self.all.append(o)
                elif now - o.t > 3.0:
                    o.again(now)
                k = 1.0 if people[i][1] is not None and now - o.t > .5 else .4
                o.x, o.y, o.t = o.x + k * (x - o.x), o.y + k * (y - o.y), now
                for q in people[i][2]:
                    if q is None:
                        continue
                    if q[0] is not None:
                        o.saw(q[0])
                    if q[1] is not None and self.strict and self.job is None and now - o.asked > (self.SURE_S if o.kind and o.m >= 5 else self.FACE_S):
                        o.asked, self.job = now, (o, q[1])
                        self.wake.set()
                o.sign(now, *(tuple(people[i][3:5]) or (False, None)))
                self._decide(o, now)
                here.append(o)
            if here and now - self.call_t < self.CALL_S:
                self._who_called(now, here, people)
            return [self._say(o, now) for o in here]

    def name_heard(self, now):
        """Somebody said "Neo". now: time.time(). Called from other threads."""
        self.call_t = now

    def _who_called(self, now, here, people):
        """From where is not known. Whoever is not decided yet may be the one; if nobody else is there, the nearest "robot" is none."""
        for o in here:
            if o.what(now) is None:
                o.sign_t = now
        if not any(self._say(o, now) == "person" for o in here):
            n = min(range(len(here)), key=lambda i: 9.0 if people[i][1] is None else people[i][1])
            here[n].sign_t = now

    def _decide(self, o, now):
        old = o.kind
        if o.decide() != old and o.kind == "robot" and o.what(now) == "robot":
            self.log("Robot, not a person (%.1f, %.1f): no greeting" % (o.f, o.c))

    def _say(self, o, now):
        return o.what(now) or (None if self.strict else "person")

    def is_robot(self, pose, a, d):
        """Did he decide already that a robot stands there?"""
        x, y = self._place(tuple(pose[:3]) if pose is not None else None, a, d)
        with self.lock:
            near = min(self.all, key=lambda o: math.hypot(o.x - x, o.y - y), default=None)
            return near is not None and near.what(self.at[1]) == "robot" and math.hypot(near.x - x, near.y - y) < .6

    def _run(self):
        while True:
            self.wake.wait()
            self.wake.clear()
            job = self.job
            if job is None:
                continue
            try:
                if self.embed is None:
                    from faces import Embed
                    self.embed = Embed()
                s = self.face_score(self.embed(job[1]))
                with self.lock:
                    job[0].saw_face(s)
            except Exception as e:  # noqa: BLE001  no model: as it was before there was this file
                self.strict = False
                self.log("Person or robot: only by colour, {!r}".format(e))
            self.job = None
