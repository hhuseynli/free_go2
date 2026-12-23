#!/usr/bin/env python3
"""
Known people. Runs on the Jetson CPU, needs no network. Never moves the robot.

Only people who agreed in writing are stored (name, date, 128 numbers per picture; no pictures). Everybody else is "new" and
nothing about their face is kept. Models: YuNet (MIT) and SFace (Apache 2.0) from OpenCV; both may be used commercially.

    python3 faces.py --get-models                       # once, needs internet
    python3 faces.py --enroll "Leyla" --consent         # stands 1-1.5 m in front of the robot's nose, looks at it
    python3 faces.py --list
    python3 faces.py --delete "Leyla"
    python3 faces.py --watch                            # who does it see? for tuning
"""
import argparse
import json
import os
import threading
import time
import urllib.request

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
MODELS = os.path.join(HERE, "models")
BOOK = os.path.join(HERE, "faces", "people.json")
DET, REC = "face_detection_yunet_2023mar.onnx", "face_recognition_sface_2021dec.onnx"
URLS = {DET: "https://huggingface.co/opencv/face_detection_yunet/resolve/main/" + DET,
        REC: "https://huggingface.co/opencv/face_recognition_sface/resolve/main/" + REC}
SAME = 0.40              # cosine; OpenCV gives 0.363 for this model. Higher: rather "new" than the wrong name
MIN_PX = 55              # narrower faces cannot be told apart
MIN_PX_SMALL = 45        # the same for the 640 wide picture of the depth camera: sharper per pixel, and the face looks into it


class Book:
    """The stored people. Readable for the owner of the file only."""

    def __init__(self, path=BOOK):
        self.path, self.people = path, {}
        try:
            with open(path) as f:
                self.people = {n: dict(consent=p["consent"], v=np.array(p["v"], np.float32)) for n, p in json.load(f).items()}
        except (OSError, ValueError, KeyError):
            pass

    def _save(self):
        os.makedirs(os.path.dirname(self.path), exist_ok=True)
        tmp = self.path + ".tmp"
        with os.fdopen(os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600), "w") as f:
            json.dump({n: dict(consent=p["consent"], v=np.round(p["v"], 5).tolist()) for n, p in self.people.items()}, f)
        os.replace(tmp, self.path)

    def add(self, name, vectors, consent):
        if not consent:
            raise ValueError("written consent is needed")
        v = np.array(vectors, np.float32)
        self.people[name] = dict(consent=time.strftime("%Y-%m-%d"), v=v / np.linalg.norm(v, axis=1, keepdims=True))
        self._save()

    def delete(self, name):
        found = self.people.pop(name, None) is not None
        if found:
            self._save()
        return found

    def match(self, v):
        """(name or None, likeness)"""
        v = np.asarray(v, np.float32).ravel()
        v = v / max(float(np.linalg.norm(v)), 1e-9)
        best = max(((float(np.sort(p["v"] @ v)[-3:].mean()), n) for n, p in self.people.items()), default=(0.0, None))
        return (best[1], best[0]) if best[0] >= SAME else (None, best[0])


class Reader:
    """BGR picture -> face vector of the biggest face, or None."""

    def __init__(self, models=MODELS):
        import cv2
        self.det = getattr(cv2.FaceDetectorYN, "create", None) or cv2.FaceDetectorYN_create
        self.det = self.det(os.path.join(models, DET), "", (320, 320), 0.8)
        self.rec = getattr(cv2.FaceRecognizerSF, "create", None) or cv2.FaceRecognizerSF_create
        self.rec = self.rec(os.path.join(models, REC), "")

    def __call__(self, bgr):
        import cv2
        k = 960.0 / bgr.shape[1]                       # 1920 wide pictures: half size is enough to find faces
        small = cv2.resize(bgr, None, fx=k, fy=k) if k < 1 else bgr
        k = min(k, 1.0)
        self.det.setInputSize((small.shape[1], small.shape[0]))
        _, found = self.det.detect(small)
        if found is None:
            return None
        f = max(found, key=lambda q: q[2] * q[3]).copy()
        if f[2] / k < (MIN_PX if bgr.shape[1] > 1000 else MIN_PX_SMALL):
            return None
        f[:14] /= k
        return self.rec.feature(self.rec.alignCrop(bgr, f)).ravel()


class FaceID:
    """Own thread, works only after ask(). answer(): "wait", ("known", name), "new" or "unclear"."""
    LOOKS, TIME_S = 3, 3.0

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

    def look(self):
        """One question: several pictures must agree."""
        votes, t0 = [], time.monotonic()
        while time.monotonic() - t0 < self.TIME_S:
            img = self.camera.grab()
            v = self.reader(img) if img is not None else None
            if v is None:
                time.sleep(0.05)
                continue
            votes.append(self.book.match(v)[0])
            for who in set(votes):
                if votes.count(who) >= self.LOOKS:
                    return ("known", who) if who is not None else "new"
        return "unclear"

    def _run(self):
        while True:
            self.wake.wait()
            self.wake.clear()
            n = self.n
            try:
                if self.reader is None:
                    self.reader = Reader()
                if self.camera is None:
                    from dock_vision import FrontCamera
                    self.camera = FrontCamera()
                res = self.look()
            except Exception as e:  # noqa: BLE001  no models, no camera: everybody is new, nothing stops
                self.log("Faces: {!r}".format(e))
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
        cam, reader, got = FaceEyes(top, front), Reader(), []
        while a.watch or len(got) < 12:
            img = cam.grab()
            v = reader(img) if img is not None else None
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
