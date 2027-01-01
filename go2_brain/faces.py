#!/usr/bin/env python3
"""
Known people. Runs on the Jetson CPU, needs no network. Never moves the robot.

Only people who agreed in writing are stored (name, how to greet them, date, 128 numbers per picture; up to three small photos only if they agreed to that too).
They stand in front of him, or pictures are uploaded in the app: those are never kept. Everybody else is "new": the app shows them for FORGET_S so that somebody can
give them a name (they agree in writing first). Until then they are in memory only (Strangers), never in a file, a log or the status. YOLO (the pose model that finds people) finds eyes and nose, SFace (Apache 2.0, OpenCV zoo) tells who it is.

    python3 faces.py --get-models                       # once, needs internet
    python3 faces.py --enroll "Leyla" --consent         # stands 1-1.5 m in front of the robot's nose, looks at it
    python3 faces.py --list
    python3 faces.py --delete "Leyla"
    python3 faces.py --watch                            # who does it see? for tuning
"""
import argparse
import base64
import json
import os
import secrets
import threading
import time
import urllib.request

import numpy as np

import figures

HERE = os.path.dirname(os.path.abspath(__file__))
MODELS = os.path.join(HERE, "models")
BOOK = os.path.join(HERE, "faces", "people.json")
REC = "face_recognition_sface_2021dec.onnx"
URLS = {REC: "https://huggingface.co/opencv/face_recognition_sface/resolve/main/" + REC}
SAME = 0.46              # cosine. 20 known people, 898 strangers (LFW, small faces): 0 strangers taken for somebody; at 0.40 it was 10
MIN_EYES = 20.0          # pixels between the eyes; smaller faces cannot be told apart (front camera: about 3.5 m)
SURE = 0.5               # YOLO must see both eyes and the nose: no faces from the side
PHOTOS, NUMBERS = 3, 24   # kept for one person: small photos (about 5 kB each), and faces as numbers. The uploaded pictures are never stored
UPLOAD, BYTES, SIDE = 6, 1500000, 4000      # pictures at once, size of one, longest side in pixels. The phone sends 1280 pixels, 0.2-0.6 MB
WORK = 1280              # pixels: bigger pictures are made smaller at once
# People he does not know, until somebody names them. In memory only
FORGET_S, STRANGERS = 1800.0, 12         # after he last saw them; at most so many, oldest out first
SETS, SHOWN = 12, 3      # faces as numbers and small pictures of one of them
OTHER = 0.35             # cosine to the mean: below it two pictures show different people. LFW, faces 22 pixels wide: 0.1 % of others pass, 0.5 % of the same do not
JOIN = 0.54              # cosine of the means: the same new face again. LFW small, 10 kinds of made-up light, 12 people met 3 times: shown too often
                         # 0.15 times each, 4 wrong joins in 10800 looks; before (0.50 to the three best sets, every picture above OTHER) 0.37 and 2. The app can join the rest by hand
# He gets better at people he knows, by himself
LEARN, CLEAR = 0.60, 0.20                # so sure (0 of 48000 strangers in LFW), and so far above the second best
LEARNED, AT_ONCE = 8, 2  # sets kept for one person besides those given at the start; new ones from one meeting
TWIN = 0.85              # so much like a set he has: nothing new in it
ALIKE = 0.30             # cosine: below it two uploaded pictures show different people
SHARP = 40.0             # variance of the Laplacian: 95 of 100 small LFW faces have more, no blurred one has (up to 30)
TELL_S = 3600.0          # at most one line in the log in this time about why he learned nothing
PLACE = np.array([[38.2946, 51.6963], [73.5318, 51.5014], [56.0252, 71.7366]])      # where SFace wants them


def unit(v):
    v = np.asarray(v, np.float32).ravel()
    return v / max(float(np.linalg.norm(v)), 1e-9)


def likeness(sets, v):
    """Of one face to the sets of one person: the three best count."""
    return float(np.sort(sets @ v)[-3:].mean())


def sharp(face):
    import cv2
    return float(cv2.Laplacian(face, cv2.CV_64F).var())


class Book:
    """The stored people. Readable for the owner of the file only."""

    def __init__(self, path=BOOK):
        self.path, self.people = path, {}
        self.lock = threading.RLock()            # the app and the thread of the faces both change it
        self.rev = str(time.time())              # another one after every change: the app asks for the photos only then
        try:
            with open(path) as f:
                self.people = {n: dict(consent=p["consent"], note=str(p.get("note", "")), call=str(p.get("call", "")), photos=list(p.get("photos") or [q for q in [p.get("photo")] if q]), joined=[q for q in p.get("joined") or [] if isinstance(q, str)] if isinstance(p.get("joined"), list) else [], v=np.array(p["v"], np.float32), learned=self._learned(p)) for n, p in json.load(f).items()}
        except (OSError, ValueError, KeyError):
            pass

    @staticmethod
    def _learned(p):
        """A list of its own in the file: an older version of the program reads "v", the sets given at the start, and does not see this one."""
        try:
            return np.array(p.get("learned") or [], np.float32).reshape(-1, len(p["v"][0]))
        except (ValueError, TypeError, IndexError):          # not worth losing the people for
            return np.zeros((0, 128), np.float32)

    @staticmethod
    def sets(p):
        return np.concatenate([p["v"], p["learned"]]) if len(p.get("learned", ())) else p["v"]

    def like(self, p, v):
        """Learned sets can only help, and only a face that is a little like those given at the start: they never let somebody else in by themselves."""
        own = likeness(p["v"], v)
        return max(own, likeness(self.sets(p), v)) if own >= OTHER else own

    def _save(self, seen=True):
        """seen: something changed that the app shows."""
        os.makedirs(os.path.dirname(self.path), exist_ok=True)
        tmp = self.path + ".tmp"
        with os.fdopen(os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600), "w") as f:
            json.dump({n: dict(consent=p["consent"], note=p.get("note", ""), call=p.get("call", ""), photos=p.get("photos", []), joined=p.get("joined", []), v=np.round(p["v"], 5).tolist(),
                              learned=np.round(p["learned"], 5).tolist()) for n, p in self.people.items()}, f)
        os.replace(tmp, self.path)
        if seen:
            self.rev = str(time.time())

    def add(self, name, vectors, consent, note="", photos=(), call=""):
        if not consent:
            raise ValueError("written consent is needed")
        v = np.array(vectors, np.float32)
        p = dict(consent=time.strftime("%Y-%m-%d"), note=note, call=call, photos=list(photos)[:PHOTOS], v=v / np.linalg.norm(v, axis=1, keepdims=True), learned=np.zeros((0, v.shape[1]), np.float32))
        with self.lock:
            self.people = {**self.people, name: p}           # a new dict: another thread may be reading the old one
            self._save()

    def more(self, name, vectors, photos=()):
        """More pictures of somebody he knows: the newest are kept. -> False: he does not know this name (any more)"""
        with self.lock:
            if name not in self.people:
                return False
            p, v = self.people[name], np.array(vectors, np.float32)
            v = np.concatenate([v / np.linalg.norm(v, axis=1, keepdims=True), p["v"]])[:NUMBERS]
            self.people = {**self.people, name: dict(p, v=v, learned=p["learned"][:NUMBERS - len(v)], photos=(list(photos) + p["photos"])[:PHOTOS])}
            self._fewer(name)
            self._save()
        return True

    def _fewer(self, name):
        """Pictures of joined faces only fill what the person's own ones leave free: nothing is kept that nobody sees."""
        p = self.people[name]
        self.people = {**self.people, name: dict(p, joined=p.get("joined", [])[:max(PHOTOS - len(p["photos"]), 0)])}

    def judge(self, name, v, got=()):
        """One picture of somebody he is sure of -> "new", or why there is nothing to learn from it: "unsure", "same"."""
        p = self.people[name]
        own = likeness(p["v"], v)
        second = max((self.like(q, v) for n, q in self.people.items() if n != name), default=0.0)
        if own < LEARN or own - second < CLEAR:
            return "unsure"
        return "new" if max(float(q @ v) for q in [*self.sets(p), *got]) < TWIN else "same"

    def learn(self, name, vectors, why=None):
        """Somebody he is sure of: what looks new is kept beside the sets given at the start. Only those count for being sure,
        so one learned set never opens the door for the next, further away. -> how many were kept. why: a dict that counts the reasons for the others"""
        with self.lock:
            p, got = self.people.get(name), []
            if p is None:
                return 0
            room = min(LEARNED, NUMBERS - len(p["v"]))
            for v in map(unit, vectors):
                if len(got) >= AT_ONCE:
                    break
                r = self.judge(name, v, got)
                if r == "new" and room < 1:
                    r = "full"
                if r == "new":
                    got.append(v)
                elif why is not None:
                    why[r] = why.get(r, 0) + 1
            if not got:
                return 0
            self.people = {**self.people, name: dict(p, learned=np.array([*got, *p["learned"]], np.float32)[:room])}
            self._save(seen=not len(p["learned"]))           # from now on the app offers to forget it
            return min(len(got), room)

    def join(self, name, sets, photos=()):
        """A new face that somebody in the app says is this person: kept like learned sets, so like() still asks for a face that resembles
        those given at the start. A wrong name can be taken back with unlearn(). photos: only if this person agreed to photos. -> error or None"""
        with self.lock:
            p = self.people.get(name)
            if p is None:
                return "He does not know %s" % name
            m = unit(np.mean(sets, 0))
            second, other = max(((self.like(q, m), n) for n, q in self.people.items() if n != name), default=(0.0, None))
            own = likeness(p["v"], m)
            if second >= SAME or second > own and own >= OTHER:
                return "This face looks more like %s. Nothing was added" % other
            good = [v for v in map(unit, sets) if likeness(p["v"], v) >= OTHER]
            if own < OTHER or not good:                      # like() would never use it
                return "This face looks too different from %s. Nothing was added. If it is %s, open %s and add photos" % (name, name, name)
            room = min(LEARNED, NUMBERS - len(p["v"]))
            if room < 1:
                return "He has as many pictures of %s as he can use. Nothing was added" % name
            got = [good.pop(int(np.argmax([v @ m for v in good])))]                  # the most usual one, then what differs most from it
            while good and len(got) < min(AT_ONCE, room):
                got.append(good.pop(int(np.argmin([max(q @ v for q in got) for v in good]))))
            self.people = {**self.people, name: dict(p, learned=np.array([*got, *p["learned"]], np.float32)[:room], joined=(list(photos) if p["photos"] else []) + p.get("joined", []))}
            self._fewer(name)
            self._save()

    def unlearn(self, name):
        """Back to what was given at the start: without the sets he learned by himself, the joined faces and their pictures. -> error or None"""
        with self.lock:
            p = self.people.get(name)
            if p is None:
                return "He does not know %s" % name
            self.people = {**self.people, name: dict(p, learned=p["learned"][:0], joined=[])}
            self._save()

    def delete(self, name):
        with self.lock:
            found = name in self.people
            if found:
                figures.Figures.beside(self.path).forget(name)
                self.people = {n: p for n, p in self.people.items() if n != name}
                self._save()
        return found

    def edit(self, name, new, note, call=None):
        """Other name, note or greeting, same face. call None: as it was. -> error or None"""
        with self.lock:
            if name not in self.people:
                return "He does not know %s" % name
            if new != name and new in self.people:
                return "There is a %s already" % new
            p = self.people[name]
            p = dict(p, note=note, call=p.get("call", "") if call is None else call)
            figures.Figures.beside(self.path).rename(name, new)
            self.people = {(new if n == name else n): (p if n == name else q) for n, q in self.people.items()}
            self._save()

    def views(self, p):
        """How many clearly different sets he has of one person: the same photo twice, or mirrored, is one."""
        got = []
        for v in self.sets(p):
            if all(float(q @ v) < TWIN for q in got):
                got.append(v)
        return len(got)

    def list(self):
        return [dict(name=n, views=self.views(p), note=p.get("note", ""), consent=p["consent"], call=p.get("call", ""), photos=p.get("photos", []) + p.get("joined", []), learned=len(p.get("learned", ())) > 0 or bool(p.get("joined"))) for n, p in sorted(self.people.items())]

    def match(self, v):
        """(name or None, likeness)"""
        v = unit(v)
        best = max(((self.like(p, v), n) for n, p in self.people.items()), default=(0.0, None))
        return (best[1], best[0]) if best[0] >= SAME else (None, best[0])


class Strangers:
    """People he met and does not know, for the page Faces. In memory only: nothing here may write a file or a log line."""

    def __init__(self):
        self.lock = threading.RLock()
        self.all = []                            # dicts: id, v (newest first), photos [(sharpness, JPEG)], t (last seen), times
        self.rev = str(time.time())

    def _changed(self, left):
        self.all, self.rev = left, secrets.token_hex(4)

    def tidy(self):
        """Forgets who was not seen for a while."""
        with self.lock:
            left = [c for c in self.all if time.monotonic() - c["t"] < FORGET_S]
            if len(left) < len(self.all):
                self._changed(left)

    def clear(self):
        with self.lock:
            if self.all:
                self._changed([])

    def forget(self, cid):
        with self.lock:
            left = [c for c in self.all if c["id"] != cid]
            if len(left) < len(self.all):
                self._changed(left)

    def get(self, cid):
        self.tidy()
        return next((c for c in self.all if c["id"] == cid), None)

    def merge(self, cid, other):
        """Two new faces are one person, somebody in the app says. -> error or None"""
        with self.lock:
            a, b = self.get(cid), self.get(other)
            if a is None or b is None or a is b:
                return "Neo has forgotten one of these faces by now"
            self._changed([self._one(a, b)] + [q for q in self.all if q is not a and q is not b])

    @staticmethod
    def _one(a, b):
        """Two candidates -> one, with the pictures of both in turn."""
        a, b = sorted((a, b), key=lambda c: -c["t"])
        n = SETS - min(len(b["v"]), SETS // 2)                   # room for both
        return dict(a, id=max((b, a), key=lambda c: c["times"])["id"], v=np.concatenate([a["v"][:n], b["v"][:SETS - len(a["v"][:n])]]), times=a["times"] + b["times"],
                    photos=sorted(a["photos"] + b["photos"], key=lambda q: -q[0])[:SHOWN])

    def list(self):
        """For the page. Never the numbers."""
        self.tidy()
        with self.lock:
            return dict(rev=self.rev, new=[dict(id=c["id"], ago=round(time.monotonic() - c["t"]), times=c["times"], photos=[q for _, q in c["photos"]])
                                           for c in sorted(self.all, key=lambda c: -c["t"])])

    def met(self, shots, book):
        """shots: [(numbers, 112 x 112 picture)] of one look that ended with "new". Two people in one look are kept apart."""
        groups = []
        for v, img in shots:
            g = max(groups, key=lambda g: float(np.mean([q[0] for q in g], 0) @ v), default=None)
            if g is None or float(np.mean([q[0] for q in g], 0) @ v) < OTHER:
                g = []
                groups.append(g)
            g.append((v, img))
        for g in groups:
            m = unit(np.mean([v for v, _ in g], 0))
            if len(g) > 1 and book.match(m)[0] is None:          # one picture alone: somebody walked through
                self._join(g, m)

    def _join(self, g, m):
        photos = [(sharp(img), small_photos([img])[0]) for _, img in g]
        with self.lock:
            self.tidy()
            c = max(self.all, key=lambda c: self._like(c, m), default=None)
            if c is not None and self._like(c, m) < JOIN:
                c = None
            old = c or dict(id=secrets.token_hex(4), v=np.zeros((0, len(m)), np.float32), photos=[], times=0)
            new = dict(old, v=np.concatenate([[v for v, _ in g], old["v"]])[:SETS].astype(np.float32), t=time.monotonic(), times=old["times"] + 1,
                       photos=sorted(photos + old["photos"], key=lambda q: -q[0])[:SHOWN])
            left = [q for q in self.all if q is not c]
            while left:                          # with these pictures it may be somebody else on the list too, met in other light
                q = max(left, key=lambda q: self._like(q, unit(new["v"].mean(0))))
                if self._like(q, unit(new["v"].mean(0))) < JOIN:
                    break
                new, left = self._one(new, q), [r for r in left if r is not q]
            self._changed([new] + sorted(left, key=lambda q: -q["t"])[:STRANGERS - 1])

    @staticmethod
    def _like(c, m):
        return float(unit(c["v"].mean(0)) @ m)

    def known(self, book):
        """Somebody was stored: he is not shown as new any more."""
        with self.lock:
            left = [c for c in self.all if book.match(c["v"].mean(0))[0] is None]
            if len(left) < len(self.all):
                self._changed(left)


def small_photos(shots, most=1):
    """The sharpest of the 112 x 112 faces -> JPEGs as base64, for the app. Kept in the same file as the numbers: gone when the person is removed."""
    import cv2
    best = sorted(shots, key=lambda q: -cv2.Laplacian(q, cv2.CV_64F).var())[:most]
    return [base64.b64encode(cv2.imencode(".jpg", q, [cv2.IMWRITE_JPEG_QUALITY, 88])[1].tobytes()).decode() for q in best]


def jpeg_size(b):
    """(width, height) from the head of the file, before anything is unpacked. None: not a JPEG."""
    if b[:2] != b"\xff\xd8":
        return None
    i = 2
    while i + 9 < len(b):
        if b[i] != 0xFF:
            return None
        m = b[i + 1]
        if m == 0xFF:
            i += 1
            continue
        if 0xC0 <= m <= 0xCF and m not in (0xC4, 0xC8, 0xCC):
            return b[i + 7] * 256 + b[i + 8], b[i + 5] * 256 + b[i + 6]
        i += 2 + b[i + 2] * 256 + b[i + 3]
    return None


def _bad(which):
    """(number, what is wrong) of pictures -> words for the app"""
    return "; ".join("picture %d: %s" % q for q in which)


def picture(text):
    """An uploaded picture (JPEG, base64) -> colour picture. ValueError with words for the app."""
    import cv2
    if not isinstance(text, str) or len(text) > BYTES * 4 // 3 + 4:
        raise ValueError("too big")
    try:
        b = base64.b64decode(text, validate=True)
    except ValueError:
        raise ValueError("cannot be opened")
    size = jpeg_size(b)
    if size is None:
        raise ValueError("cannot be opened")
    if min(size) < 60 or max(size) > SIDE:
        raise ValueError("too small" if min(size) < 60 else "too big")
    try:
        img = cv2.imdecode(np.frombuffer(b, np.uint8), cv2.IMREAD_COLOR)
    except cv2.error:
        img = None
    if img is None:
        raise ValueError("cannot be opened")
    k = WORK / max(img.shape[:2])
    return cv2.resize(img, None, fx=k, fy=k, interpolation=cv2.INTER_AREA) if k < 1 else img


def only_face(img, detector):
    """The face in an uploaded picture -> (112 x 112 picture, "") or (None, what is wrong with it)."""
    import cv2
    tiny = False
    for edge in (0, .6):                         # a portrait that is all face: with some room around it the model sees a person
        q = img if not edge else cv2.copyMakeBorder(img, *[int(edge * n) for n in (img.shape[0], img.shape[0], img.shape[1], img.shape[1])], borderType=cv2.BORDER_CONSTANT, value=(114, 114, 114))
        people = detector(q)
        eyes = sorted((a[1] for p in people for a in [align(q, p["kp"])] if a is not None), reverse=True)
        tiny = tiny or not eyes and any(np.asarray(p["kp"])[:3, 2].min() >= SURE for p in people)
        if len(eyes) > 1 and eyes[1] > .5 * eyes[0]:
            return None, "more than one person"
        face = find(q, people, detector) if eyes else None
        if face is not None:
            return face, ""
    return None, "the face is too small, take it from nearer" if tiny else "no clear face from the front"


def align(bgr, kp):
    """The face, turned upright and scaled as SFace wants it. kp: (17, 3) key points from YOLO pose. -> (112 x 112 picture, pixels between the eyes) or None."""
    import cv2
    p = np.asarray(kp, np.float64)[[2, 1, 0]]                    # his right eye, his left eye, nose
    if p[:, 2].min() < SURE:
        return None
    eyes = float(np.hypot(*(p[1, :2] - p[0, :2])))
    if eyes < MIN_EYES:
        return None
    A = np.concatenate([[[x, -y, 1, 0], [y, x, 0, 1]] for x, y, _ in p])
    a, b, tx, ty = np.linalg.lstsq(A, PLACE.ravel(), rcond=None)[0]
    return cv2.warpAffine(bgr, np.array([[a, -b, tx], [b, a, ty]], np.float32), (112, 112)), eyes


def find(bgr, people, detector, size=False):
    """The biggest face of the people YOLO found -> 112 x 112 picture or None; size: (picture or None, pixels between the eyes).
    A second look at the head alone places the eyes better: for a face 2-3 m away 98 instead of 95 of 100 were recognised (LFW, see README)."""
    best = max(((q[1], p) for p in people for q in [align(bgr, p["kp"])] if q is not None), key=lambda q: q[0], default=None)
    if best is None:
        return (None, 0.0) if size else None
    eyes, p = best
    face = None
    c = np.asarray(p["kp"])[:3, :2].mean(0)
    x0, y0 = np.maximum((c - 3 * eyes).astype(int), 0)
    x1, y1 = (c + 3 * eyes).astype(int)
    head = np.ascontiguousarray(bgr[y0:y1, x0:x1])
    if min(head.shape[:2]) > 20:
        near = max((q for q in (align(head, h["kp"]) for h in detector(head)) if q is not None), key=lambda q: q[1], default=None)
        if near is not None and .6 < near[1] / eyes < 1.6:
            face = near[0]
    if face is None:
        face = align(bgr, p["kp"])[0]
    return (face, eyes) if size else face


class Embed:
    """112 x 112 face -> 128 numbers. Runs with the old OpenCV of the Jetson (4.1): about 0.13 s, no graphics card."""

    def __init__(self, models=MODELS):
        import cv2
        self.net = cv2.dnn.readNetFromONNX(os.path.join(models, REC))

    def __call__(self, face):
        import cv2
        self.net.setInput(cv2.dnn.blobFromImage(face, 1.0, (112, 112), (0, 0, 0), True))
        return self.net.forward().ravel().copy()


class Eyes:
    """Faces from camera_worker: it runs YOLO on both cameras anyway."""

    def __init__(self, worker):
        self.worker, self.t, self.info = worker, {}, None        # camera -> time of the last picture used

    def study(self, img):
        """The face in an uploaded picture -> (face, "") or (None, why)."""
        return self.worker.study(img)

    def grab(self):
        """A face not seen yet, of either camera. Both have one: the bigger one first, the other at the next call."""
        self.worker.want_face()
        now = time.time()
        new = [(eyes, cam, t, face) for cam, (t, face, eyes) in list(self.worker.faces.items()) if t != self.t.get(cam) and now - t < .8]
        if not new:
            return None
        eyes, cam, self.t[cam], face = max(new, key=lambda q: q[0])
        self.info = cam, float(eyes)             # of the face just given, for look()
        return face


class FaceID:
    """Own thread, works only after ask(). answer(): "wait", ("known", name), "new" or "unclear"."""
    LOOKS, TIME_S = 3, 3.0   # so many pictures of one person: known at once
    MANY = 5                 # not "new" before so many pictures without a match. One match: he looks on until TIME_S, then all pictures together decide
    TOGETHER, TWO = 0.54, 0.48      # cosine of all pictures together: enough, and enough if two pictures alone say so too. Higher than SAME: a mean is above it more often, also of strangers.
                             # LFW, looks of 6 pictures in 10 kinds of made-up light: strangers taken for somebody 1 of 8184, as before (at SAME: up to 28)
    SETTLE_S = 0.4           # after a turn he leans back to look up: pictures until then are blurred. They can show somebody he knows, never somebody new
    still_t = -1e9           # when he stands still again (monotonic)
    SHOTS, ENROLL_S, GAP_S = 12, 45.0, 0.35
    saw = 0                  # good pictures of a face in the last look, taken while he stood still
    like = None              # how much the last face resembled somebody he knows, for the log
    job = None               # storing somebody new, started in the app: name, note, got, state (look, done, failed), text

    def __init__(self, log=print, book=None, reader=None, camera=None):
        self.log = log
        self.book = book or Book()
        self.reader, self.camera = reader, camera
        self.new = Strangers()
        self.seen = []                           # the last look: (numbers, picture, who)
        self.count, self.hour, self.told = self._zero(), self._zero(), time.monotonic()      # since the start, for the app; since the last line in the log
        self.wake = threading.Event()
        self.res, self.n = "unclear", 0
        threading.Thread(target=self._run, name="faces", daemon=True).start()

    def ask(self):
        self.n += 1
        self.res, self.saw = "wait", 0
        self.wake.set()

    def answer(self):
        return self.res

    def moves(self):
        """Called again and again while he turns towards somebody."""
        self.still_t = time.monotonic() + self.SETTLE_S

    odd, ODD_S = None, 120.0      # (job, sets, photos, time): looked at for somebody he knows, but not much like them. In memory, until somebody says yes
    imgs = (None, [])        # (job, uploaded pictures), waiting for the own thread
    changed = staticmethod(lambda: None)         # somebody was added: greetings by name

    def enroll(self, name, note="", photo=False, call="", more=False):
        """Somebody who agreed in writing stands in front of him. more: somebody he knows, for more pictures from his own cameras.
        -> error or None. The work is done in the own thread."""
        if self.job is not None and self.job["state"] == "look":
            return "He is still looking at %s" % self.job["name"]
        if more != (name in self.book.people):
            return ("He does not know %s" if more else "There is a %s already") % name
        self.odd = None
        self.job = dict(name=name, note=note, photo=photo, call=call, more=more, of=self.SHOTS, got=0, state="look", text="")
        self.wake.set()

    def upload(self, name, note, call, texts, photo=False, more=False):
        """Pictures from the phone, of somebody new or (more) of somebody he knows. photo: small ones may be shown in the app.
        -> error or None. The work is done in the own thread."""
        if self.job is not None and self.job["state"] == "look":
            return "He is still looking at %s" % self.job["name"]
        if more != (name in self.book.people):
            return ("He does not know %s" if more else "There is a %s already") % name
        if not isinstance(texts, list) or not 1 <= len(texts) <= UPLOAD:
            return "1 to %d pictures at a time" % UPLOAD
        imgs = []
        for t in texts:                          # one that cannot be used does not stop the others: words instead of a picture. None: the phone could not open it
            try:
                imgs.append(picture(t) if t is not None else "this phone cannot open it, save it as JPEG first")
            except ValueError as e:
                imgs.append(str(e))
        if all(isinstance(q, str) for q in imgs):
            return "Nothing was stored. " + _bad(enumerate(imgs, 1))
        j = dict(name=name, note=note, call=call, photo=photo, more=more, got=0, state="look", text="", of=len(imgs), upload=True)
        self.imgs = (j, imgs)
        self.job = j
        self.wake.set()

    def name_new(self, cid, name, note, call, photo=False):
        """Somebody he met agreed in writing and gets a name. -> error or None"""
        if self.job is not None and self.job["state"] == "look":
            return "He is still looking at %s" % self.job["name"]
        with self.new.lock, self.book.lock:      # two phones at once
            c = self.new.get(cid)
            if c is None:
                return "Neo has forgotten this face by now. He has to meet this person again"
            if name in self.book.people:
                return "There is a %s already" % name
            who = self.book.match(c["v"].mean(0))[0]
            if who is not None:
                return "He knows this face already: %s" % who
            self.book.add(name, c["v"], True, note, [q for _, q in c["photos"]] if photo else [], call)
            self.new.forget(cid)
            self.new.known(self.book)
        self.log("Faces: somebody new was stored")
        self.changed()

    def join_new(self, cid, name):
        """A new face is somebody he knows and did not recognise. -> error or None"""
        if self.job is not None and self.job["state"] == "look":
            return "He is still looking at %s" % self.job["name"]
        with self.new.lock, self.book.lock:
            c = self.new.get(cid)
            if c is None:
                return "Neo has forgotten this face by now. He has to meet this person again"
            err = self.book.join(name, c["v"], [q for _, q in c["photos"]])
            if err is not None:
                return err
            self.new.forget(cid)
            self.new.known(self.book)
        self.log("Faces: a new face was added to somebody he knows")

    @staticmethod
    def _zero():
        """Looks at one person he knows, sets learned; pictures not used: too blurred (and nothing else wrong), nothing new, not sure enough, no room. blur: how sharp the blurred ones were."""
        return dict(looks=0, learned=0, blurred=0, same=0, unsure=0, full=0, blur=[])

    def _learn(self, name, seen):
        n = dict(self._zero(), looks=1)
        if any(who != name for _, _, who in seen):           # somebody else in the picture, or he was not sure every time
            n["unsure"] = len(seen)
        else:
            clear = []
            for v, img, _ in seen:
                s = sharp(img)
                if s >= SHARP:
                    clear.append(v)
                    continue
                with self.book.lock:
                    r = self.book.judge(name, v) if name in self.book.people else "unsure"
                r = "blurred" if r == "new" else r           # only what the limit SHARP alone kept out
                n[r] += 1
                if r == "blurred":
                    n["blur"].append(round(s, 1))
            n["learned"] = self.book.learn(name, clear, n)
        for a in ("count", "hour"):                          # new dicts: the web server may be reading the old one
            old = getattr(self, a)
            setattr(self, a, {k: (old[k] + n[k])[-200:] if k == "blur" else old[k] + n[k] for k in old})

    def learning(self):
        """For the app: numbers only, nobody's name."""
        n = self.count
        return dict({k: v for k, v in n.items() if k != "blur"}, best=max(n["blur"], default=None), needed=SHARP)

    def _tell(self):
        """How the learning goes, for the log: no names, at most one line in TELL_S."""
        n = self.hour
        if not n["looks"] or time.monotonic() - self.told < TELL_S:
            return
        self.told, self.hour = time.monotonic(), self._zero()
        blur = " (sharpness mostly %d, best %d, needed %d)" % (np.median(n["blur"]), max(n["blur"]), SHARP) if n["blur"] else ""
        self.log("Faces: %d looks at known people, %d new views learned. Pictures not used: %d not sharp%s, %d nothing new, %d not sure enough, %d no room"
                 % (n["looks"], n["learned"], n["blurred"], blur, n["same"], n["unsure"], n["full"]))

    def _after_look(self, res, seen):
        """The answer is out already: the greeting does not wait for this."""
        if res == "new":
            self.new.met([(v, img) for v, img, who in seen if who is None], self.book)
        elif isinstance(res, tuple):
            self._learn(res[1], seen)
        self._tell()

    @staticmethod
    def _same_person(got, own):
        """Which of the uploaded faces are one person. own: what he has of this person, or None for somebody new: then more than half have to agree. -> places in got"""
        got = np.array(got)
        like = got @ got.T >= ALIKE
        if own is None:
            fit = set(np.flatnonzero(like[int(like.sum(1).argmax())]).tolist())
            return sorted(fit) if 2 * len(fit) > len(got) else []
        fit = set(np.flatnonzero((got @ own.T).max(1) >= ALIKE).tolist())
        return sorted(fit | {i for i in range(len(got)) if fit and like[i, sorted(fit)].any()})

    def _upload(self, j):
        (owner, imgs), self.imgs = self.imgs, (None, [])
        if owner is not j:                       # stopped, and others were uploaded in the meantime
            return j.update(state="failed", text="Stopped, nothing was stored")
        got, faces, bad, p = [], [], {}, self.book.people.get(j["name"])        # got: (number of the picture, numbers)
        for k, img in enumerate(imgs, 1):
            if j["state"] != "look":
                break
            try:
                face, why = (None, img) if isinstance(img, str) else self.camera.study(img)
            except RuntimeError as e:            # the good ones are still used
                face, why = None, str(e)
            v = self.reader(face) if face is not None else None
            if v is None:
                bad[k] = why or "no clear face"
            else:
                got.append((k, unit(v)))
                faces.append(face)
            j["got"] = k
        if j["state"] != "look":
            return
        if not got:
            return j.update(state="failed", text="Nothing was stored. " + _bad(bad.items()))
        fit = self._same_person([v for _, v in got], p["v"] if p is not None else None)
        if not fit:
            return j.update(state="failed", text="Nothing was stored. " + ("This does not look like %s. If it is, remove %s and add the photos again as a new person" % (j["name"], j["name"]) if p is not None
                                                                           else "The photos show different people") + (". " + _bad(bad.items()) if bad else ""))
        bad.update({k: "shows somebody else" for i, (k, _) in enumerate(got) if i not in fit})
        got, faces = [got[i][1] for i in fit], [faces[i] for i in fit]
        note = ". Not used: " + _bad(sorted(bad.items())) if bad else ""
        who = self.book.match(np.mean(got, 0))[0]
        if who is not None and who != j["name"]:
            return j.update(state="failed", text="He knows this face already: %s. Nothing was stored" % who)
        small = small_photos(faces, PHOTOS) if j["photo"] or p is not None and p.get("photos") else []
        if j["more"]:
            if not self.book.more(j["name"], got, small):
                return j.update(state="failed", text="He does not know %s any more" % j["name"])
        else:
            self.book.add(j["name"], got, True, j["note"], small, j["call"])
        j.update(state="done", text="He knows %s now, from %d picture%s%s" % (j["name"], len(got), "" if len(got) == 1 else "s", note))
        self.log("Faces: stored from pictures")
        self.new.known(self.book)
        self.changed()

    def cancel(self):
        j = self.job
        if j is not None and j["state"] == "look":
            j.update(state="failed", text="Stopped, nothing was stored")
            self.imgs = (None, [])
        elif j is not None and j["state"] == "ask":
            self.odd = None
            j.update(state="failed", text="Nothing was stored")

    def sure(self, name):
        """The owner says: this is that person, although it does not look like it. -> error or None"""
        odd, self.odd = self.odd, None
        if odd is None or odd[0] is not self.job or odd[0]["name"] != name or time.monotonic() - odd[3] > self.ODD_S:
            return "Let him look at %s again" % name
        if not self.book.more(name, odd[1], odd[2]):
            return "He does not know %s any more" % name
        self._more_done(odd[0])

    def _more_done(self, j):
        j.update(state="done", text="He knows %s better now" % j["name"])
        self.log("Faces: more pictures of somebody he knows")
        self.new.known(self.book)

    def _enroll(self, j):
        got, shots, other, t0 = [], [], 0, time.monotonic()
        while len(got) < self.SHOTS:
            if j["state"] != "look":
                return
            if time.monotonic() - t0 > self.ENROLL_S:
                return j.update(state="failed", text="He did not see the face well enough. 1 to 1.5 m in front of his nose, with light on the face")
            img = self.camera.grab()
            v = self.reader(img) if img is not None else None
            if v is None:
                time.sleep(0.05)
                continue
            v = v / max(float(np.linalg.norm(v)), 1e-9)
            if got and float(np.mean(got, 0) @ v) < OTHER:
                other += 1
                if other > 4:
                    return j.update(state="failed", text="He sees two different people. One at a time, please")
                continue
            got.append(v)
            if j["photo"] or j["more"]:
                shots.append(img)
            j["got"] = len(got)
            time.sleep(self.GAP_S)
        who = self.book.match(np.mean(got, 0))[0]
        if who is not None and not (j["more"] and who == j["name"]):
            return j.update(state="failed", text="He knows this face already: %s" % who)
        if j["more"] and j["state"] == "look":
            p = self.book.people.get(j["name"])
            if p is None:
                return j.update(state="failed", text="He does not know %s any more" % j["name"])
            small = small_photos(shots) if j["photo"] or p["photos"] else []         # who agreed to photos in the app
            like = likeness(p["v"], unit(np.mean(got, 0)))
            if like < OTHER:
                self.odd = j, got, small, time.monotonic()
                return j.update(state="ask", text="This face does not look much like the photos of %s (%.2f, %.2f is needed)" % (j["name"], like, OTHER))
            self.book.more(j["name"], got, small)
            self._more_done(j)
        elif j["state"] == "look":
            self.book.add(j["name"], got, True, j["note"], small_photos(shots), j["call"])
            j.update(state="done", text="He knows %s now" % j["name"])
            self.log("Faces: somebody new was stored")
            self.new.known(self.book)
            self.changed()

    def look(self):
        """One question: several pictures must agree."""
        votes, t0, self.like, self.seen, n = [], time.monotonic(), None, [], self.n
        still, shots = [], []                    # the pictures (numbers, weight) since he stands; (camera, pixels between the eyes, sharpness) for the log
        while time.monotonic() - max(t0, self.still_t) < self.TIME_S and n == self.n:
            moving = time.monotonic() < self.still_t
            img = self.camera.grab()
            v = self.reader(img) if img is not None else None
            if v is None:
                time.sleep(0.05)
                continue
            who, like = self.book.match(v)
            self.like = max(like, self.like or 0.0)
            votes.append(who)
            self.seen.append((unit(v), img, who))
            shots.append(self._shot(img))
            if not moving:
                still.append((unit(v), self._weight(*shots[-1][1:])))
            if who is not None and votes.count(who) >= self.LOOKS:
                return self._looked(("known", who), votes, still, shots, t0)
            if len(still) >= self.MANY and not any(votes) and self._together(still)[0] is None:
                break
        names = {q for q in votes if q is not None}
        who = self._together(still)[0] if len(still) >= self.LOOKS else None
        if who is None and len(names) == 1 and votes.count(min(names)) > 1 and still:
            p = self.book.people.get(min(names))             # two pictures of one person, and the others do not speak against it
            if p is not None and self.book.like(p, unit(sum(w * v for v, w in still))) >= self.TWO:
                who = min(names)
        if who is not None and not names - {who}:
            res = ("known", who)
        else:
            res = "new" if not names and len(still) >= self.LOOKS else "unclear"
        return self._looked(res, votes, still, shots, t0)

    def _shot(self, img):
        info = getattr(self.camera, "info", None)
        try:
            s = sharp(img)
        except Exception:  # noqa: BLE001  only for the weight and the log
            s = SHARP
        return (info if isinstance(info, tuple) else ("camera", 0.0)) + (s,)

    @staticmethod
    def _weight(eyes, s):
        """A big and sharp face says more than a small and blurred one."""
        return float(np.clip(s / SHARP, .3, 2.0) * np.clip(eyes / MIN_EYES, 1.0, 2.0))

    def _together(self, still):
        """(name or None, likeness) of all pictures as one"""
        who, like = self.book.match(sum(w * v for v, w in still))
        return (who if like >= self.TOGETHER else None), like

    def _looked(self, res, votes, still, shots, t0):
        """One line in the log, without names: was it the camera, or does he have too few photos?"""
        self.saw = len(still)
        if shots:
            cams = [q[0] for q in shots]
            self.log("Faces: %s after %.1f s: %d pictures (%s; %d while he turned), eyes %d px apart, sharpness %d, best likeness %.2f, together %s, %.2f needed, votes %s and %d for nobody"
                     % (res if isinstance(res, str) else "known", time.monotonic() - t0, len(shots), ", ".join("%s %d" % (c, cams.count(c)) for c in sorted(set(cams))), len(shots) - len(still),
                        np.median([q[1] for q in shots]), np.median([q[2] for q in shots]), self.like or 0.0, "%.2f" % self._together(still)[1] if still else "-", SAME,
                        "+".join(str(votes.count(n)) for n in set(votes) - {None}) or "0", votes.count(None)))
        else:
            self.log("Faces: no picture of a face in %.1f s" % (time.monotonic() - t0))
        return res

    def _run(self):
        while True:
            if not self.wake.wait(20.0):
                self.new.tidy()                  # also while nobody looks at the page
                if self.odd is not None and time.monotonic() - self.odd[3] > self.ODD_S:
                    self.odd = None
                self._tell()
                continue
            self.wake.clear()
            n, j = self.n, self.job
            try:
                if self.reader is None:
                    self.reader = Embed()
                if j is not None and j["state"] == "look":
                    (self._upload if j.get("upload") else self._enroll)(j)
                if self.res != "wait":
                    continue
                res = self.look()
            except Exception as e:  # noqa: BLE001  no models, no camera: everybody is new, nothing stops
                self.log("Faces: {!r}".format(e))
                if j is not None and j["state"] == "look":
                    j.update(state="failed", text="That did not work: %s" % repr(e)[:80])
                res = "unclear"
            if n == self.n:
                self.res = res
            seen, self.seen = self.seen, []
            try:
                self._after_look(res, seen)
            except Exception as e:  # noqa: BLE001  a nicety. Only the kind of error: no picture, no numbers in the log
                self.log("Faces: %s after a look" % type(e).__name__)
            del seen


def main():
    ap = argparse.ArgumentParser(description="Known people (no robot motion)")
    ap.add_argument("--iface", default="eth0")
    ap.add_argument("--cam-up", type=float, default=45.0)
    ap.add_argument("--get-models", action="store_true")
    ap.add_argument("--enroll", metavar="NAME")
    ap.add_argument("--consent", action="store_true", help="this person agreed in writing")
    ap.add_argument("--delete", metavar="NAME")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--watch", action="store_true")
    ap.add_argument("--model", default=os.path.join(MODELS, "yolov8n-pose.engine"))
    a = ap.parse_args()
    book = Book()
    if a.get_models:
        os.makedirs(MODELS, exist_ok=True)
        for name, url in URLS.items():
            print("getting", name)
            urllib.request.urlretrieve(url, os.path.join(MODELS, name))
    if a.list:
        for n, p in sorted(book.people.items()):
            print("%-20s consent %s, %d pictures, %d learned" % (n, p["consent"], len(p["v"]), len(p["learned"])))
    if a.delete:
        print("deleted" if book.delete(a.delete) else "not found")
    if a.enroll and not a.consent:
        raise SystemExit("Ask for written consent first, then add --consent")
    if a.enroll or a.watch:
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize
        from dock_vision import FrontCamera
        ChannelFactoryInitialize(0, a.iface)
        from sight import FaceEyes, FrontEye
        top, front = None, FrontEye(print, FrontCamera())
        try:                                                # Neo recognises people with the camera that looks up: enrol with that one too
            from perception import Camera
            top = Camera(cam_up=a.cam_up)
        except Exception as e:  # noqa: BLE001
            print("Depth camera: %s. Stop wander.py first (./run_wander.sh stop). Going on with the front camera." % e)
        from perception import PoseDetector
        cam, yolo, embed, got = FaceEyes(top, front), PoseDetector(a.model), Embed(), []
        while a.watch or len(got) < 12:
            img = cam.grab()
            face = find(img, yolo(img), yolo) if img is not None else None
            v = embed(face) if face is not None else None
            if a.watch:
                print("no face" if v is None else "%s  %.2f" % book.match(v), flush=True)
            elif v is not None:
                got.append(v)
                print("%d/12 - turn the head a little" % len(got), flush=True)
            time.sleep(0.4)
        book.add(a.enroll, got, a.consent)
        print("stored:", a.enroll)


if __name__ == "__main__":
    main()
