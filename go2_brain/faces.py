#!/usr/bin/env python3
"""
Known people. Runs on the Jetson CPU, needs no network. Never moves the robot.

Only people who agreed in writing are stored (name, date, 128 numbers per picture; one small photo only if they agreed to that too). Everybody else is "new" and
nothing about their face is kept. YOLO (the pose model that finds people) finds eyes and nose, SFace (Apache 2.0, OpenCV zoo) tells who it is.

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
import threading
import time
import urllib.request

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MODELS = os.path.join(HERE, "models")
BOOK = os.path.join(HERE, "faces", "people.json")
REC = "face_recognition_sface_2021dec.onnx"
URLS = {REC: "https://huggingface.co/opencv/face_recognition_sface/resolve/main/" + REC}
SAME = 0.46              # cosine. 20 known people, 898 strangers (LFW, small faces): 0 strangers taken for somebody; at 0.40 it was 10
MIN_EYES = 20.0          # pixels between the eyes; smaller faces cannot be told apart (front camera: about 3.5 m)
SURE = 0.5               # YOLO must see both eyes and the nose: no faces from the side
PLACE = np.array([[38.2946, 51.6963], [73.5318, 51.5014], [56.0252, 71.7366]])      # where SFace wants them


class Book:
    """The stored people. Readable for the owner of the file only."""

    def __init__(self, path=BOOK):
        self.path, self.people = path, {}
        try:
            with open(path) as f:
                self.people = {n: dict(consent=p["consent"], note=str(p.get("note", "")), photo=str(p.get("photo", "")), v=np.array(p["v"], np.float32)) for n, p in json.load(f).items()}
        except (OSError, ValueError, KeyError):
            pass

    def _save(self):
        os.makedirs(os.path.dirname(self.path), exist_ok=True)
        tmp = self.path + ".tmp"
        with os.fdopen(os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600), "w") as f:
            json.dump({n: dict(consent=p["consent"], note=p.get("note", ""), photo=p.get("photo", ""), v=np.round(p["v"], 5).tolist()) for n, p in self.people.items()}, f)
        os.replace(tmp, self.path)

    def add(self, name, vectors, consent, note="", photo=""):
        if not consent:
            raise ValueError("written consent is needed")
        v = np.array(vectors, np.float32)
        p = dict(consent=time.strftime("%Y-%m-%d"), note=note, photo=photo, v=v / np.linalg.norm(v, axis=1, keepdims=True))
        self.people = {**self.people, name: p}               # a new dict: another thread may be reading the old one
        self._save()

    def delete(self, name):
        found = name in self.people
        if found:
            self.people = {n: p for n, p in self.people.items() if n != name}
            self._save()
        return found

    def edit(self, name, new, note):
        """Other name or note, same face. -> error or None"""
        if name not in self.people:
            return "He does not know %s" % name
        if new != name and new in self.people:
            return "There is a %s already" % new
        self.people = {(new if n == name else n): (dict(p, note=note) if n == name else p) for n, p in self.people.items()}
        self._save()

    def list(self):
        return [dict(name=n, note=p.get("note", ""), consent=p["consent"], photo=p.get("photo", "")) for n, p in sorted(self.people.items())]

    def match(self, v):
        """(name or None, likeness)"""
        v = np.asarray(v, np.float32).ravel()
        v = v / max(float(np.linalg.norm(v)), 1e-9)
        best = max(((float(np.sort(p["v"] @ v)[-3:].mean()), n) for n, p in self.people.items()), default=(0.0, None))
        return (best[1], best[0]) if best[0] >= SAME else (None, best[0])


def small_photo(shots):
    """The sharpest of the 112 x 112 faces -> JPEG as base64, for the app. Kept in the same file as the numbers: gone when the person is removed."""
    import cv2
    best = max(shots, key=lambda q: cv2.Laplacian(q, cv2.CV_64F).var(), default=None)
    ok, buf = cv2.imencode(".jpg", best, [cv2.IMWRITE_JPEG_QUALITY, 88]) if best is not None else (False, None)
    return base64.b64encode(buf.tobytes()).decode() if ok else ""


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


def find(bgr, people, detector):
    """The biggest face of the people YOLO found -> 112 x 112 picture or None. A second look at the head alone places the eyes better:
    for a face 2-3 m away 98 instead of 95 of 100 were recognised (LFW, see README)."""
    best = max(((q[1], p) for p in people for q in [align(bgr, p["kp"])] if q is not None), key=lambda q: q[0], default=None)
    if best is None:
        return None
    eyes, p = best
    c = np.asarray(p["kp"])[:3, :2].mean(0)
    x0, y0 = np.maximum((c - 3 * eyes).astype(int), 0)
    x1, y1 = (c + 3 * eyes).astype(int)
    head = np.ascontiguousarray(bgr[y0:y1, x0:x1])
    if min(head.shape[:2]) > 20:
        near = max((q for p in detector(head) for q in [align(head, p["kp"])] if q is not None), key=lambda q: q[1], default=None)
        if near is not None and .6 < near[1] / eyes < 1.6:
            return near[0]
    return align(bgr, p["kp"])[0]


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
        self.worker, self.t = worker, 0.0

    def grab(self):
        self.worker.want_face()
        t, face = self.worker.face
        if face is None or t == self.t or time.time() - t > .8:
            return None
        self.t = t
        return face


class FaceID:
    """Own thread, works only after ask(). answer(): "wait", ("known", name), "new" or "unclear"."""
    LOOKS, TIME_S = 3, 3.0
    SHOTS, ENROLL_S, GAP_S = 12, 45.0, 0.35
    like = None              # how much the last face resembled somebody he knows, for the log
    job = None               # storing somebody new, started in the app: name, note, got, state (look, done, failed), text

    def __init__(self, log=print, book=None, reader=None, camera=None):
        self.log = log
        self.book = book or Book()
        self.reader, self.camera = reader, camera
        self.wake = threading.Event()
        self.res, self.n = "unclear", 0
        threading.Thread(target=self._run, name="faces", daemon=True).start()

    def ask(self):
        self.n += 1
        self.res = "wait"
        self.wake.set()

    def answer(self):
        return self.res

    def enroll(self, name, note="", photo=False):
        """Somebody who agreed in writing stands in front of him. -> error or None. The work is done in the own thread."""
        if self.job is not None and self.job["state"] == "look":
            return "He is still looking at %s" % self.job["name"]
        if name in self.book.people:
            return "There is a %s already" % name
        self.job = dict(name=name, note=note, photo=photo, got=0, state="look", text="")
        self.wake.set()

    def cancel(self):
        j = self.job
        if j is not None and j["state"] == "look":
            j.update(state="failed", text="Stopped, nothing was stored")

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
            if got and float(np.mean(got, 0) @ v) < 0.35:
                other += 1
                if other > 4:
                    return j.update(state="failed", text="He sees two different people. One at a time, please")
                continue
            got.append(v)
            if j["photo"]:
                shots.append(img)
            j["got"] = len(got)
            time.sleep(self.GAP_S)
        who = self.book.match(np.mean(got, 0))[0]
        if who is not None:
            return j.update(state="failed", text="He knows this face already: %s" % who)
        if j["state"] == "look":
            self.book.add(j["name"], got, True, j["note"], small_photo(shots))
            j.update(state="done", text="He knows %s now" % j["name"])
            self.log("Faces: somebody new was stored")

    def look(self):
        """One question: several pictures must agree."""
        votes, t0, self.like = [], time.monotonic(), None
        while time.monotonic() - t0 < self.TIME_S:
            img = self.camera.grab()
            v = self.reader(img) if img is not None else None
            if v is None:
                time.sleep(0.05)
                continue
            who, like = self.book.match(v)
            self.like = max(like, self.like or 0.0)
            votes.append(who)
            for who in set(votes):
                if votes.count(who) >= self.LOOKS:
                    return ("known", who) if who is not None else "new"
        return "unclear"

    def _run(self):
        while True:
            self.wake.wait()
            self.wake.clear()
            n, j = self.n, self.job
            try:
                if self.reader is None:
                    self.reader = Embed()
                if j is not None and j["state"] == "look":
                    self._enroll(j)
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
            print("%-20s consent %s, %d pictures" % (n, p["consent"], len(p["v"])))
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
