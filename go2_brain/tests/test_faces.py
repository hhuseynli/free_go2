"""Known people, who gets a card, the introduction. No network, no robot, no models."""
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
from tests.test_greet import GreetTest as _G
from tests.test_neo import Base

rng = np.random.default_rng(1)
A, B, C = (rng.normal(size=128) for _ in range(3))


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
        w.log, w.detector = Mock(), Mock(side_effect=RuntimeError("x"))
        w.want_face()
        w._keep_face(np.zeros((480, 640, 3), np.uint8), [self.person()], 1.)
        self.assertEqual((w.face[1], w.log.call_count), (None, 1))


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
        with patch("faces.small_photo", lambda shots: "JPEG" if shots else ""):
            self.add("Without", [near(A) for _ in range(12)])
            self.add("Wrong", [near(C) for _ in range(12)], photo="yes")
            self.add("With", [near(B) for _ in range(12)], photo=True)
        photo = lambda: {p["name"]: p["photo"] for p in faces.Book(self.path).list()}  # noqa: E731
        self.assertEqual(photo(), {"Without": "", "Wrong": "", "With": "JPEG"})
        self.ask(do="edit", name="With", new="Other", note="")
        self.assertEqual(photo()["Other"], "JPEG")
        self.ask(do="remove", name="Other")
        with open(self.path) as f:
            self.assertNotIn("JPEG", f.read())
        self.assertEqual(os.listdir(os.path.dirname(self.path)), ["people.json"])

    def test_the_photo_is_the_sharpest(self):
        import base64
        import cv2
        sharp = np.kron(np.indices((14, 14)).sum(0) % 2, np.ones((8, 8))).astype(np.uint8)[..., None].repeat(3, 2) * 200
        got = faces.small_photo([cv2.GaussianBlur(sharp, (0, 0), 4), sharp, cv2.GaussianBlur(sharp, (0, 0), 2)])
        img = cv2.imdecode(np.frombuffer(base64.b64decode(got), np.uint8), 1)
        self.assertLess(np.abs(img.astype(int) - sharp).mean(), 12)
        self.assertLess(len(got), 14000)
        self.assertEqual(faces.small_photo([]), "")

    def test_an_older_book_without_photos(self):
        self.add("Leyla", [near(A) for _ in range(12)])
        import json
        with open(self.path) as f:
            d = json.load(f)
        del d["Leyla"]["photo"]
        with open(self.path, "w") as f:
            json.dump(d, f)
        b = faces.Book(self.path)
        self.assertEqual((b.list()[0]["photo"], b.match(near(A))[0]), ("", "Leyla"))

    def test_what_is_refused(self):
        self.assertIn("in writing", self.ask(do="add", name="X"))
        self.assertIn("in writing", self.ask(do="add", name="X", consent="yes"))
        for bad in ("", "a" * 31, "<b>", "../x"):
            self.assertIn("letters", self.ask(do="add", name=bad, consent=True), bad)
        self.ctl.auto = True
        self.assertIn("STOP", self.ask(do="add", name="X", consent=True))
        self.ctl.auto, self.ctl.faces = False, None
        self.assertIn("not set up", self.ask(do="add", name="X", consent=True))
        self.assertEqual(self.ctl.people(), {"on": False, "people": [], "job": None})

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


class WhoGetsACardTest(Base):
    meet = _G.meet
    sounds = _G.sounds

    def test_somebody_he_just_greeted_is_left_in_peace(self):
        K, L = ("known", "Leyla"), ("known", "Farid")
        for up, who, ago, hi in ((0, K, 100., 0), (0, K, 700., 1), (0, L, 100., 1), (0, "new", 100., 1), (0, "unclear", 100., 1), (1, K, 100., 1)):
            def prepare(ctl):
                ctl.faces = Mock()
                ctl.faces.answer.return_value = who
                ctl.audio.status.return_value = {"names": ["hi_1", "happy_1", "hello_leyla"], "playing": False}
                ctl.greeted = {"Leyla": self.clock.t - ago}
            ctl, r = self.meet(up, prepare=prepare)
            t0 = self.clock.t
            self.go(ctl, 40, lambda: ctl.state != "GREET")
            self.assertNotEqual(ctl.state, "GREET")
            self.assertEqual(self.sounds(ctl).count("hi_1"), hi, (up, who, ago))
            if not hi:
                self.assertEqual(self.sounds(ctl), [])
                self.assertLess(self.clock.t - t0, 9.)                 # and he does not stand there waiting to be stroked

    def run_one(self, up, who, new=True, had=False):
        def prepare(ctl):
            ctl.args.card_for_new = new
            ctl.faces = Mock()
            ctl.faces.answer.return_value = who
            ctl._like = lambda a, b: 1.0
            ctl.audio.status.return_value = {"names": ["hi_1", "happy_1", "intro_en", "hello_leyla"], "playing": False}
            if had:
                ctl.cards.gave(self.clock.t, "Leyla")
        ctl, r = self.meet(up, prepare=prepare)
        self.go(ctl, 30, lambda: ctl.state != "GREET")
        return ctl.disp.give_card.call_count, self.sounds(ctl)

    def test_rules(self):
        self.assertEqual(self.run_one(0, "new"), (1, ["hi_1", "intro_en", "happy_1"]))
        self.assertEqual(self.run_one(0, "unclear"), (1, ["hi_1", "intro_en", "happy_1"]))
        self.assertEqual(self.run_one(0, "new", new=False), (0, ["hi_1", "happy_1"]))
        self.assertEqual(self.run_one(0, ("known", "Leyla")), (0, ["hi_1", "hello_leyla"]))
        self.assertEqual(self.run_one(1, ("known", "Leyla")), (1, ["hi_1", "hello_leyla"]))
        self.assertEqual(self.run_one(1, ("known", "Leyla"), had=True)[0], 0)

    def test_no_second_card(self):
        c = greet.Cards(lambda a, b: float(a == b))
        c.gave(0., None, "red")
        self.assertTrue(c.had(600., None, "red"))
        self.assertFalse(c.had(600., None, "blue") or c.had(600., None, None) or c.had(1300., None, "red"))
        c.gave(0., "Leyla", "red")
        self.assertTrue(c.had(3600., "Leyla"))
        self.assertFalse(c.had(13 * 3600., "Leyla"))


if __name__ == "__main__":
    unittest.main()
