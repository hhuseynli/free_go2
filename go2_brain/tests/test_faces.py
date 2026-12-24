"""Known people, who gets a card, the introduction. No network, no robot, no models."""
import base64
import json
import os
import stat
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch

import numpy as np

import faces
import greet
import hello
from tests.test_greet import GreetTest as _G
from tests.test_neo import Base

rng = np.random.default_rng(1)
A, B, C = (rng.normal(size=128) for _ in range(3))
LEYLA = hello.key("Leyla xanım")


def near(v, s=.3):
    return v + rng.normal(size=128) * s


class BookTest(unittest.TestCase):
    def setUp(self):
        self.path = os.path.join(tempfile.mkdtemp(), "faces", "people.json")
        self.book = faces.Book(self.path)
        self.book.add("Leyla", [near(A) for _ in range(12)], True)
        self.book.add("Farid", [near(B) for _ in range(12)], True)

    def test_match_save_delete(self):
        b = faces.Book(self.path)
        self.assertEqual((b.match(near(A))[0], b.match(near(B))[0], b.match(C)[0]), ("Leyla", "Farid", None))
        self.assertEqual(stat.S_IMODE(os.stat(self.path).st_mode), 0o600)
        self.assertTrue(b.delete("Leyla"))
        self.assertIsNone(faces.Book(self.path).match(near(A))[0])
        self.assertIsNone(faces.Book("/nowhere/x").match(A)[0])

    def test_no_consent_no_entry(self):
        with self.assertRaises(ValueError):
            self.book.add("X", [C], False)

    def ident(self, seq):
        it = iter(seq)
        cam = Mock()
        cam.grab.side_effect = lambda: next(it, None)
        with patch.object(threading.Thread, "start"):
            f = faces.FaceID(Mock(), self.book, lambda v: v, cam)
        f.TIME_S = .3
        return f.look()

    def test_several_pictures_must_agree(self):
        self.assertEqual(self.ident([near(A), C, near(A), near(A)]), ("known", "Leyla"))
        self.assertEqual(self.ident([C, C, near(A), C]), "new")
        self.assertEqual(self.ident([near(A), C]), "unclear")

    def test_no_models_is_no_crash(self):
        f = faces.FaceID(Mock(), self.book, None, Mock())
        with patch.object(faces, "MODELS", "/nowhere"):
            f.reader = None
            f.ask()
            for _ in range(200):
                if f.answer() != "wait":
                    break
                threading.Event().wait(.02)
        self.assertEqual(f.answer(), "unclear")


class YoloFaceTest(unittest.TestCase):
    def person(self, eyes=40., turn=0., at=(300., 200.), sure=.9):
        """Key points of somebody whose head is tilted by turn."""
        k = np.zeros((17, 3))
        q = (faces.PLACE - faces.PLACE.mean(0)) * eyes / 35.24
        c, s = np.cos(turn), np.sin(turn)
        k[[2, 1, 0], :2] = q @ np.array([[c, s], [-s, c]]) + at
        k[:, 2] = sure
        return dict(kp=k, box=np.array([200., 100., 400., 470.]))

    def test_the_face_comes_out_upright(self):
        import cv2
        img = np.zeros((480, 640, 3), np.uint8)
        p = self.person(turn=.4)
        for i, col in ((2, (255, 0, 0)), (1, (0, 255, 0)), (0, (0, 0, 255))):
            cv2.circle(img, tuple(int(round(v)) for v in p["kp"][i, :2]), 5, col, -1)
        face, eyes = faces.align(img, p["kp"])
        self.assertAlmostEqual(eyes, 40, delta=.5)
        for (x, y), ch in zip(faces.PLACE, (0, 1, 2)):                     # right eye, left eye, nose where SFace wants them
            self.assertGreater(face[int(round(y)), int(round(x)), ch], 150)

    def test_too_small_or_from_the_side_is_no_face(self):
        img = np.zeros((480, 640, 3), np.uint8)
        self.assertIsNone(faces.align(img, self.person(eyes=15)["kp"]))
        self.assertIsNone(faces.align(img, self.person(sure=.3)["kp"]))
        self.assertIsNone(faces.find(img, [], None))

    def test_the_nearest_face_and_a_second_look_that_finds_nothing(self):
        img = np.zeros((480, 640, 3), np.uint8)
        img[:, 320:] = 200
        both = [self.person(25, at=(100., 200.)), self.person(60, at=(480., 200.))]
        self.assertGreater(faces.find(img, both, lambda q: []).mean(), 150)

    def test_the_worker_keeps_going_when_faces_fail(self):
        from camera_worker import CameraWorker
        w = CameraWorker.__new__(CameraWorker)
        w.log, w.detector, w.faces = Mock(), Mock(side_effect=RuntimeError("x")), {}
        w.want_face()
        w._keep_face(np.zeros((480, 640, 3), np.uint8), [self.person()], 1.)
        self.assertEqual((w.faces, w.log.call_count), ({}, 1))


class PeopleInTheAppTest(Base):
    def setUp(self):
        super().setUp()
        self.ctl, _ = self.world()
        self.path = os.path.join(tempfile.mkdtemp(), "faces", "people.json")
        self.shots = []
        cam = Mock()
        cam.grab.side_effect = lambda: self.shots.pop(0) if self.shots else None
        with patch.object(threading.Thread, "start"):
            self.f = self.ctl.faces = faces.FaceID(Mock(), faces.Book(self.path), lambda v: v, cam)
        self.f.GAP_S = 0
        self.ctl.auto = False

    def ask(self, **body):
        r = self.ctl.api("/api/people", body)
        return None if r["ok"] else r["error"]

    def add(self, name, shots, **kw):
        err = self.ask(do="add", name=name, consent=True, **kw)
        if err is None:
            self.shots = list(shots)
            with patch.object(self.f, "ENROLL_S", .3), patch("time.monotonic", time.perf_counter):
                self.f._enroll(self.f.job)
        return err

    def test_add_rename_remove(self):
        self.assertIsNone(self.add("Leyla  Əliyeva", [near(A) for _ in range(12)], note="sales"))
        d = self.ctl.people()
        self.assertEqual((d["job"]["state"], d["people"][0]["name"], d["people"][0]["note"]), ("done", "Leyla Əliyeva", "sales"))
        self.assertNotIn("v", d["people"][0])                                  # the face itself never leaves the robot
        self.assertIsNone(self.ask(do="edit", name="Leyla Əliyeva", new="Leyla", note=""))
        b = faces.Book(self.path)
        self.assertEqual(b.match(near(A))[0], "Leyla")
        self.assertIsNone(self.ask(do="remove", name="Leyla"))
        self.assertEqual(faces.Book(self.path).people, {})
        self.assertIn("does not know", self.ask(do="remove", name="Leyla"))

    def test_a_photo_only_with_consent_and_gone_with_the_person(self):
        with patch("faces.small_photos", lambda shots, most=1: ["JPEG"] if shots else []):
            self.add("Without", [near(A) for _ in range(12)])
            self.add("Wrong", [near(C) for _ in range(12)], photo="yes")
            self.add("With", [near(B) for _ in range(12)], photo=True)
        photo = lambda: {p["name"]: p["photos"] for p in faces.Book(self.path).list()}  # noqa: E731
        self.assertEqual(photo(), {"Without": [], "Wrong": [], "With": ["JPEG"]})
        self.ask(do="edit", name="With", new="Other", note="")
        self.assertEqual(photo()["Other"], ["JPEG"])
        self.ask(do="remove", name="Other")
        with open(self.path) as f:
            self.assertNotIn("JPEG", f.read())
        self.assertEqual(os.listdir(os.path.dirname(self.path)), ["people.json"])

    def test_the_photo_is_the_sharpest(self):
        import base64
        import cv2
        sharp = np.kron(np.indices((14, 14)).sum(0) % 2, np.ones((8, 8))).astype(np.uint8)[..., None].repeat(3, 2) * 200
        got, = faces.small_photos([cv2.GaussianBlur(sharp, (0, 0), 4), sharp, cv2.GaussianBlur(sharp, (0, 0), 2)])
        img = cv2.imdecode(np.frombuffer(base64.b64decode(got), np.uint8), 1)
        self.assertLess(np.abs(img.astype(int) - sharp).mean(), 12)
        self.assertLess(len(got), 14000)
        self.assertEqual(faces.small_photos([]), [])
        self.assertEqual(len(faces.small_photos([sharp] * 5, faces.PHOTOS)), 3)

    def test_an_older_book(self):
        """Files from before: no photo at all, or one under another name; no greeting."""
        v = [near(A).tolist()]
        for old, photos in (({}, []), ({"photo": ""}, []), ({"photo": "JPEG", "note": "sales"}, ["JPEG"])):
            os.makedirs(os.path.dirname(self.path), exist_ok=True)
            with open(self.path, "w") as f:
                json.dump({"Leyla": dict(consent="2026-12-23", v=v, **old)}, f)
            b = faces.Book(self.path)
            p, = b.list()
            self.assertEqual((p["photos"], p["call"], p["note"], b.match(near(A))[0]), (photos, "", old.get("note", ""), "Leyla"))
            self.assertIsNone(b.edit("Leyla", "Leyla", "x"))                        # and saved the new way
            self.assertEqual(faces.Book(self.path).list()[0]["photos"], photos)

    def test_what_is_refused(self):
        self.assertIn("in writing", self.ask(do="add", name="X"))
        self.assertIn("in writing", self.ask(do="add", name="X", consent="yes"))
        for bad in ("", "a" * 31, "<b>", "../x"):
            self.assertIn("letters", self.ask(do="add", name=bad, consent=True), bad)
        self.ctl.auto = True
        self.assertIn("STOP", self.ask(do="add", name="X", consent=True))
        self.ctl.auto, self.ctl.faces = False, None
        self.assertIn("not set up", self.ask(do="add", name="X", consent=True))
        self.assertEqual(self.ctl.people(), {"on": False, "people": [], "job": None, "rev": ""})

    def test_nothing_is_stored_when_it_goes_wrong(self):
        self.add("Two", [near(A) if k % 2 else near(B) for k in range(24)])
        self.assertIn("two different", self.f.job["text"])
        self.add("Nobody", [])
        self.assertIn("did not see", self.f.job["text"])
        self.assertIsNone(self.ask(do="add", name="Stopped", consent=True))
        self.assertIn("still looking", self.ask(do="add", name="Other", consent=True))
        self.ask(do="cancel")
        self.f._enroll(self.f.job)
        self.assertEqual(self.f.book.people, {})
        self.add("Leyla", [near(A) for _ in range(12)])
        self.add("Again", [near(A) for _ in range(12)])
        self.assertIn("already: Leyla", self.f.job["text"])
        self.assertEqual(list(self.f.book.people), ["Leyla"])


def jpeg(w=200, h=160, value=0):
    import cv2
    return base64.b64encode(cv2.imencode(".jpg", np.full((h, w, 3), value, np.uint8))[1].tobytes()).decode()


class UploadTest(PeopleInTheAppTest):
    """Pictures from the phone. The camera thread is a stand-in: each picture has a grey value that says what is in it."""
    WHAT = {10: A, 50: B, 100: C}

    def setUp(self):
        super().setUp()
        self.f.camera.study.side_effect = lambda img: (int(img[0, 0, 0]), "") if min(abs(int(img[0, 0, 0]) - k) for k in self.WHAT) < 5 else (None, "more than one person")
        self.f.changed = Mock()

    def up(self, name, values, **kw):
        err = self.ask(do="upload", name=name, pictures=[jpeg(value=v) for v in values], **kw)
        if err is None:
            with patch("faces.small_photos", lambda shots, most=1: ["p%d" % q for q in shots][:most]), \
                    patch.object(self.f, "reader", lambda q: near(self.WHAT[min(self.WHAT, key=lambda k: abs(k - q))])):
                self.f._upload(self.f.job)
        return err or self.f.job["text"]

    def test_somebody_new_from_pictures(self):
        self.assertIn("He knows Kamran now, from 2 pictures (picture 2: more than one person)", self.up("Kamran", [10, 200, 10], consent=True, photo=True, call="Kamran  bəy", note="boss"))
        b = faces.Book(self.path)
        p, = b.list()
        self.assertEqual((p["name"], p["call"], p["note"], len(p["photos"]), b.match(near(A))[0]), ("Kamran", "Kamran bəy", "boss", 2, "Kamran"))
        self.f.changed.assert_called_once()
        self.assertEqual(self.f.imgs, (None, []))                                 # the pictures themselves are gone
        self.assertEqual(os.listdir(os.path.dirname(self.path)), ["people.json"])
        self.assertLess(os.path.getsize(self.path), 6000)

    def test_photos_only_for_who_agreed_to_them(self):
        self.up("Kamran", [10], consent=True)
        self.assertEqual(self.f.book.list()[0]["photos"], [])
        self.up("Kamran", [10], more=True)
        self.assertEqual(self.f.book.list()[0]["photos"], [])
        self.up("Kamran", [10], more=True, photo=True)
        for _ in range(5):
            self.up("Kamran", [10] * 6, more=True)
        p = self.f.book.people["Kamran"]
        self.assertEqual((len(p["photos"]), len(p["v"])), (faces.PHOTOS, faces.NUMBERS))      # never more, however much is uploaded

    def test_what_is_refused_from_pictures(self):
        self.assertIn("in writing", self.up("X", [10]))
        self.assertIn("does not know", self.up("X", [10], more=True))
        self.assertIn("1 to 6", self.up("X", [], consent=True))
        self.assertIn("1 to 6", self.up("X", [10] * 7, consent=True))
        self.assertIn("up to 30", self.up("X", [10], consent=True, call="<b>"))
        for bad in ("", "x", 5, None, "@@@@", base64.b64encode(b"\x89PNG" + b"0" * 99).decode(), jpeg()[:200], jpeg(40, 40), jpeg(faces.SIDE + 8, 60), "A" * (faces.BYTES * 4 // 3 + 8)):
            self.assertIn("picture", self.ask(do="upload", name="X", consent=True, pictures=[bad]), str(bad)[:20])
        self.assertIsNone(self.f.job)
        self.ctl.auto = True
        self.assertIn("STOP", self.up("X", [10], consent=True))
        self.assertEqual(self.f.book.people, {})

    def test_wrong_people_are_not_mixed_up(self):
        self.up("Kamran", [10], consent=True)
        self.assertIn("There is a Kamran already", self.up("Kamran", [50], consent=True))
        self.assertIn("does not look like Kamran", self.up("Kamran", [50], more=True))
        self.assertIn("already: Kamran", self.up("Other", [10], consent=True))
        self.assertIn("Picture 2 shows somebody else", self.up("Other", [50, 100], consent=True))
        self.assertIn("No face he can use", self.up("Other", [200], consent=True))
        self.assertEqual([len(p["v"]) for p in self.f.book.people.values()], [1])

    def test_removed_or_stopped_in_between(self):
        self.up("Kamran", [10], consent=True)
        self.f.reader = lambda q: near(self.WHAT[10])
        self.assertIsNone(self.ask(do="upload", name="Kamran", more=True, pictures=[jpeg(value=10)]))
        self.ask(do="remove", name="Kamran")
        self.f._upload(self.f.job)
        self.assertEqual((self.f.job["state"], self.f.book.people), ("failed", {}))
        self.assertIsNone(self.ask(do="upload", name="B", consent=True, pictures=[jpeg(value=50)]))
        self.assertIn("still looking", self.ask(do="upload", name="C", consent=True, pictures=[jpeg(value=50)]))
        self.ask(do="cancel")
        self.f._upload(self.f.job)
        self.assertEqual((self.f.imgs, self.f.book.people), ((None, []), {}))

    def test_a_camera_that_does_not_answer(self):
        self.f.camera.study.side_effect = RuntimeError("The camera does not answer")
        self.assertEqual(self.up("X", [10], consent=True), "The camera does not answer. Nothing was stored")

    def test_the_own_thread_does_the_work(self):
        self.f.reader = lambda q: near(A)
        threading.Thread(target=self.f._run, daemon=True).start()
        self.assertIsNone(self.ask(do="upload", name="Kamran", consent=True, pictures=[jpeg(value=10)]))
        for _ in range(200):
            if self.f.job["state"] != "look":
                break
            threading.Event().wait(.02)
        self.assertEqual((self.f.job["state"], list(self.f.book.people)), ("done", ["Kamran"]))

    def test_how_he_greets_is_used_as_it_is_and_can_be_changed(self):
        self.up("Kamran", [10], consent=True, call="Kamran")
        self.assertEqual(self.f.book.list()[0]["call"], "Kamran")                      # nothing is added
        self.ask(do="edit", name="Kamran", new="Kamran", note="", call="Kamran bəy")
        self.assertEqual((self.f.book.list()[0]["call"], self.f.changed.call_count), ("Kamran bəy", 2))
        self.ask(do="edit", name="Kamran", new="Kamran", note="x")                       # an older app does not send it
        self.assertEqual(self.f.book.list()[0]["call"], "Kamran bəy")
        self.ask(do="remove", name="Kamran")
        self.assertEqual(self.f.changed.call_count, 4)

    def test_the_app_sees_when_something_changed(self):
        a = self.ctl.people(short=True)
        self.assertNotIn("people", a)
        self.up("Kamran", [10], consent=True)
        d = self.ctl.people()
        self.assertNotEqual(a["rev"], d["rev"])
        self.assertNotIn("v", d["people"][0])
        json.dumps(d)


class HelloTest(unittest.TestCase):
    def setUp(self):
        self.dir = os.path.join(tempfile.mkdtemp(), "hello")
        self.audio = Mock(files={"hi_neo": "x"})
        self.said = []

        def speak(texts):
            self.said.append(texts)
            t = np.arange(16000) / 16000.
            return [np.zeros(100) if "Bad" in q else np.sin(1200 * t) * np.sin(9 * t) ** 2 for q in texts]
        with patch.object(threading.Thread, "start"):
            self.h = hello.Hellos(self.dir, self.audio, Mock(), speak)

    def test_makes_what_is_missing_and_deletes_only_its_own(self):
        self.h.want(["Kamran  bəy", "", "Kamran bəy", "Leyla xanım"])
        self.h.once()
        k, m = hello.key("Kamran bəy"), hello.key("Leyla xanım")
        self.assertEqual(self.said, [["Salam, Kamran bəy!", "Salam, Leyla xanım!"]])
        self.assertEqual(set(self.audio.files), {"hi_neo", k, m})
        self.assertEqual(stat.S_IMODE(os.stat(self.h.path("Kamran bəy")).st_mode), 0o600)
        others = ["people.json", "hello_leyla.wav", "hello_0123456789ab.wav.txt", "hi_neo.wav", "xhello_0123456789ab.wav"]
        for f in others + ["hello_0123456789ab.wav.tmp"]:
            open(os.path.join(self.dir, f), "w").close()
        os.mkdir(os.path.join(self.dir, "hello_0123456789ab.wav"))
        self.h.want(["Leyla xanım"])
        self.h.once()
        self.assertEqual(sorted(os.listdir(self.dir)), sorted(others + ["hello_0123456789ab.wav", m + ".wav"]))
        self.assertEqual((set(self.audio.files), len(self.said)), ({"hi_neo", m}, 1))             # not spoken again

    def test_one_that_cannot_be_spoken_does_not_stop_the_others(self):
        self.h.want(["Bad", "Leyla xanım"])
        self.h.once()
        self.assertEqual(set(self.audio.files), {"hi_neo", hello.key("Leyla xanım")})

    def test_without_the_speech_program(self):
        with self.assertRaises(OSError):
            hello.speak(["x"], "/nowhere")

    def test_never_in_git(self):
        import subprocess
        import wander
        r = subprocess.run(["git", "check-ignore", "faces/hello/%s.wav" % LEYLA, "faces/people.json"], cwd=wander.HERE, stdout=subprocess.PIPE)
        if r.returncode == 128:
            self.skipTest("no git here")
        self.assertEqual(len(r.stdout.split()), 2)


class BothCamerasTest(unittest.TestCase):
    """From the pictures of both cameras to the votes."""

    def worker(self):
        from camera_worker import CameraWorker
        w = CameraWorker.__new__(CameraWorker)
        w.log, w.faces, w.cam, w.detector, w.study_lock = Mock(), {}, Mock(), lambda q: [], threading.Lock()
        return w

    def put(self, w, cam, t, eyes, face):
        with patch("faces.find", lambda *a, size: (face, eyes)):
            w._keep_face(None, [dict(kp=np.ones((17, 3)))], t, cam)

    def test_a_face_of_one_camera_does_not_replace_one_of_the_other(self):
        w, t = self.worker(), time.time()
        e = faces.Eyes(w)
        self.assertIsNone(e.grab())                                               # and now he wants faces
        self.put(w, "top", t, 60, "good")
        self.put(w, "front", t, 22, "far")                                        # a moment later, in the same round
        self.assertEqual([e.grab(), e.grab(), e.grab()], ["good", "far", None])   # each once, the bigger one first
        self.put(w, "front", t + .01, 70, "near")
        self.put(w, "top", t + .01, None, None)
        self.assertEqual([e.grab(), e.grab()], ["near", None])
        self.put(w, "top", t - 5, 60, "old")
        self.assertIsNone(e.grab())

    def test_votes_of_both_count(self):
        w = self.worker()
        w.want_face()
        t = time.time()
        book = faces.Book("/nowhere/x")
        book.people = {"Leyla": dict(v=np.array([A / np.linalg.norm(A)], np.float32))}
        with patch.object(threading.Thread, "start"):
            f = faces.FaceID(Mock(), book, None, faces.Eyes(w))
        read = []

        def reader(face):
            read.append(face)
            if len(read) == 2:
                self.put(w, "top", t + .1, 60, "top")                              # its second picture
            return near(A)
        f.reader = reader
        self.put(w, "top", t, 60, "top")
        self.put(w, "front", t, 40, "front")
        self.assertEqual(f.look(), ("known", "Leyla"))
        self.assertEqual(read, ["top", "front", "top"])

    def test_both_pictures_go_through_the_worker(self):
        """_process with a face in each camera."""
        import types
        import sight
        w, t = self.worker(), time.time()
        kp = np.zeros((17, 3))
        kp[:, 2] = .9
        w.lock, w.tracking, w.viewers, w.seek, w._reset_req, w.watch_t, w._watched = threading.Lock(), False, 0, False, False, -1e9, 0.
        w.det_ms, w._near_box, w.cam_x, w.front_t, w.front_people, w.tracker = 0., None, .3, 0., [], types.SimpleNamespace(state="WAIT", msg="")
        w.scan, w.stand = lambda: None, lambda: (0.0, sight.FRONT_H)
        w.cam = types.SimpleNamespace(bearing=lambda b: 0., points_ground=lambda d: np.zeros((0, 3), np.float32), depth_at_box=lambda d, b: None, ahead=lambda *a: None)
        w.front = types.SimpleNamespace(want=lambda: None, latest=lambda: (np.zeros((1080, 1920, 3), np.uint8), t))
        w.detector = lambda p: [dict(box=np.array([10., 10., 200., 400.]), score=.9, kp=kp)]
        w.want_face()
        with patch("faces.find", lambda img, *a, size: ("%d wide" % img.shape[1], img.shape[1] / 20)):
            w._process(np.zeros((480, 640, 3), np.uint8), np.zeros((480, 640), np.float32), t, False)
        e = faces.Eyes(w)
        self.assertEqual([e.grab(), e.grab()], ["1920 wide", "640 wide"])

    def test_uploaded_pictures_use_the_detector_in_the_camera_thread(self):
        w, seen, stop = self.worker(), [], threading.Event()

        def camera():
            while not stop.is_set():
                w._study()
                stop.wait(.01)
        with patch("faces.only_face", lambda img, det: seen.append(threading.current_thread().name) or ("face", "")):
            th = threading.Thread(target=camera, name="camera", daemon=True)
            th.start()
            self.assertEqual((w.study("img"), seen), (("face", ""), ["camera"]))
            stop.set()
            th.join()
        t0 = time.perf_counter()
        with self.assertRaisesRegex(RuntimeError, "does not answer"):
            w.study("img", wait=.05)
        self.assertLess(time.perf_counter() - t0, 1)
        self.assertIsNone(w.study_q)                                              # and nobody works on it later
        job = w.study_q = dict(img="x", done=threading.Event())
        with patch("faces.only_face", Mock(side_effect=ValueError("x"))):
            w._study()
        self.assertTrue(job["done"].is_set() and "error" in job)
        w.detector = None
        with self.assertRaisesRegex(RuntimeError, "not running"):
            w.study("img")


class WhoGetsACardTest(Base):
    meet = _G.meet
    sounds = _G.sounds

    def test_somebody_he_just_greeted_is_left_in_peace(self):
        K, L = ("known", "Leyla"), ("known", "Farid")
        for up, who, ago, hi in ((0, K, 100., 0), (0, K, 700., 1), (0, L, 100., 1), (0, "new", 100., 1), (0, "unclear", 100., 1), (1, K, 100., 1)):
            def prepare(ctl):
                ctl.faces = Mock()
                ctl.faces.answer.return_value = who
                ctl.audio.status.return_value = {"names": ["hi_1", "happy_1", LEYLA], "playing": False}
                ctl.faces.book.people = {"Leyla": {"call": "Leyla xanım"}, "Farid": {"call": ""}}
                ctl.greeted = {"Leyla": self.clock.t - ago}
            ctl, r = self.meet(up, prepare=prepare)
            t0 = self.clock.t
            self.go(ctl, 40, lambda: ctl.state != "GREET")
            self.assertNotEqual(ctl.state, "GREET")
            self.assertEqual(sum(q in ("hi_1", LEYLA) for q in self.sounds(ctl)), hi, (up, who, ago))         # once, by name or the usual one
            if not hi:
                self.assertEqual(self.sounds(ctl), [])
                self.assertLess(self.clock.t - t0, 9.)                 # and he does not stand there waiting to be stroked

    def run_one(self, up, who, new=True, call="Leyla xanım", sound=LEYLA):
        def prepare(ctl):
            ctl.args.card_for_new = new
            ctl.faces = Mock()
            ctl.faces.answer.return_value = who
            ctl._like = lambda a, b: 1.0
            ctl.faces.book.people = {"Leyla": {"call": call}}
            ctl.audio.status.return_value = {"names": ["hi_1", "happy_1", "intro_en", sound], "playing": False}
        ctl, r = self.meet(up, prepare=prepare)
        self.go(ctl, 30, lambda: ctl.state != "GREET")
        return ctl.disp.give_card.call_count, self.sounds(ctl)

    def test_rules(self):
        self.assertEqual(self.run_one(0, "new"), (1, ["hi_1", "intro_en", "happy_1"]))
        self.assertEqual(self.run_one(0, "unclear"), (1, ["hi_1", "intro_en", "happy_1"]))
        self.assertEqual(self.run_one(0, "new", new=False), (0, ["hi_1", "happy_1"]))

    def test_somebody_he_knows_gets_a_greeting_by_name_and_no_card(self):
        """Since 2026-12-24. Before, a raised hand got a known person one card a day, and the name came after the usual greeting."""
        for up in (0, 1):
            self.assertEqual(self.run_one(up, ("known", "Leyla")), (0, [LEYLA, "happy_1"]))

    def test_without_a_greeting_by_name_the_usual_one(self):
        self.assertEqual(self.run_one(1, ("known", "Leyla"), call=""), (0, ["hi_1", "happy_1"]))
        self.assertEqual(self.run_one(1, ("known", "Leyla"), sound="hello_other"), (0, ["hi_1", "happy_1"]))      # not spoken yet

    def test_he_looks_first_but_is_not_silent_for_long(self):
        K = ("known", "Leyla")
        for stored, answers, lo, hi, sound in ((True, ["wait"], 1.8, 2.4, "hi_1"), (True, ["wait"] * 8 + [K], .5, 1.2, LEYLA),
                                               (True, ["unclear", "wait", "wait", K], 0., .8, LEYLA), (True, ["unclear"], 0., .4, "hi_1"), (False, ["wait"], -.2, .2, "hi_1")):
            def prepare(ctl):
                ctl.faces, seq = Mock(), []
                ctl.faces.book.people = {"Leyla": {"call": "Leyla xanım"}} if stored else {}

                def answer():
                    if ctl.greet.phase == "turn":
                        return answers[0]
                    seq.append(1)
                    return answers[min(len(seq), len(answers)) - 1]
                ctl.faces.answer.side_effect = answer
                ctl.audio.status.return_value = {"names": ["hi_1", "happy_1", LEYLA], "playing": False}
            ctl, r = self.meet(0, prepare=prepare)
            self.go(ctl, 9, lambda: ctl.greet.phase != "turn")
            t0 = self.clock.t
            self.go(ctl, 9, lambda: self.sounds(ctl))
            self.assertEqual(self.sounds(ctl), [sound])
            self.assertTrue(lo <= self.clock.t - t0 <= hi, (answers, self.clock.t - t0))
            self.assertLessEqual(ctl.faces.ask.call_count, 2)

    def test_recognised_too_late_still_no_card_and_no_second_greeting(self):
        def prepare(ctl):
            ctl.args.card_for_new, ctl.faces = True, Mock()
            ctl.faces.book.people = {"Leyla": {"call": "Leyla xanım"}}
            ctl.faces.answer.side_effect = lambda: ("known", "Leyla") if ctl.greet.phase == "look" else "wait"
            ctl.audio.status.return_value = {"names": ["hi_1", "happy_1", LEYLA], "playing": False}
        ctl, r = self.meet(1, prepare=prepare)
        self.go(ctl, 30, lambda: ctl.state != "GREET")
        self.assertEqual((ctl.disp.give_card.call_count, self.sounds(ctl)), (0, ["hi_1", "happy_1"]))

    def test_the_sounds_in_the_status_do_not_tell_who_was_greeted(self):
        ctl, r = self.world()
        ctl.audio.status.return_value = {"names": ["hi_1", LEYLA], "last": LEYLA, "playing": False}
        self.go(ctl, 1)
        self.assertEqual(ctl.status["audio"]["names"], ["hi_1"])
        self.assertNotIn(LEYLA, json.dumps(ctl.status["audio"]))
        self.assertNotIn("eyla", LEYLA)

    def test_no_second_card(self):
        c = greet.Cards(lambda a, b: float(a == b))
        c.gave(0., "red")
        self.assertTrue(c.had(600., "red"))
        self.assertFalse(c.had(600., "blue") or c.had(600., None) or c.had(1300., "red"))


if __name__ == "__main__":
    unittest.main()
