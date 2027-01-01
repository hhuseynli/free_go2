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
        self.assertEqual(self.ident([C, C, C]), "new")
        self.assertEqual(self.ident([near(A), C]), "unclear")

    def look(self, seq, moving=0, info=("front", 25.0)):
        """-> (answer, pictures used, the line in the log). moving: he still turns during so many pictures"""
        cam, it, used = Mock(info=info), iter(seq), []
        with patch.object(threading.Thread, "start"):
            f = faces.FaceID(Mock(), self.book, lambda v: v, cam)

        def grab():
            v = next(it, None)
            f.still_t = 1e12 if len(used) < moving else -1e9
            if v is not None:
                used.append(v)
            return v
        cam.grab.side_effect = grab
        f.TIME_S = .2
        res = f.look()
        return res, len(used), f.log.call_args[0][0]

    def test_one_match_keeps_him_from_saying_new(self):
        self.assertEqual(self.look([C] * 9)[:2], ("new", 5))                          # not after three any more
        self.assertEqual(self.look([C, C, C, near(A), C, C, C])[:2], ("unclear", 7))  # he looked on, and does not call them new
        self.assertEqual(self.look([C, near(A), C, near(A), C])[:2], (("known", "Leyla"), 5))
        self.assertEqual(self.look([C, near(A), C, near(A), near(B)])[0], "unclear")  # a match of somebody else
        self.assertEqual(self.look([near(A)] * 3 + [C])[:2], (("known", "Leyla"), 3))
        self.assertEqual(self.look([near(A)])[0], "unclear")                          # one picture is never enough
        self.assertEqual(self.look([])[0::2], ("unclear", "Faces: no picture of a face in 0.2 s"))

    def test_pictures_too_poor_alone_are_enough_together(self):
        a, noise = faces.unit(A), [faces.unit(q - (q @ faces.unit(A)) * faces.unit(A)) for q in rng.normal(size=(5, 128))]
        poor = [.40 * a + (1 - .16) ** .5 * q for q in noise]
        self.assertTrue(all(self.book.match(q)[0] is None for q in poor))
        self.assertEqual(self.look(poor)[0], ("known", "Leyla"))
        self.assertEqual(self.look(poor[:2])[0], "unclear")
        self.assertEqual(self.look([poor[0]] * 5)[0], "new")                          # the same picture again adds nothing

    def test_pictures_taken_while_he_turns(self):
        self.assertEqual(self.look([C] * 9, moving=4)[:2], ("new", 9))                # they do not count for "new"
        self.assertEqual(self.look([near(A)] * 9, moving=9)[:2], (("known", "Leyla"), 3))     # but he may know somebody by them

    def test_a_look_in_the_log_without_names(self):
        line = self.look([C, near(A), C, near(A), C])[2]
        for q in ("known after", "5 pictures (front 5; 0 while he turned)", "eyes 25 px", "sharpness", "best likeness 0.9", "0.46 needed", "votes 2 and 3 for nobody"):
            self.assertIn(q, line)
        self.assertNotIn("Leyla", line)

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

    def test_an_uploaded_picture_says_too_small_or_no_face(self):
        img = np.zeros((480, 640, 3), np.uint8)
        self.assertIn("too small", faces.only_face(img, lambda q: [self.person(eyes=12)])[1])
        self.assertIn("no clear face", faces.only_face(img, lambda q: [self.person(sure=.2)])[1])
        self.assertIn("no clear face", faces.only_face(img, lambda q: [])[1])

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


class LookAtTest(PeopleInTheAppTest):
    """More pictures of somebody he knows, from his own cameras."""

    def start(self, v, **kw):
        err = self.ask(do="add", name="Leyla", more=True, **kw)
        self.assertIsNone(err)
        self.shots = [(faces.unit(near(v, .05)), drawn(k)) for k in range(12)]
        self.f.reader = lambda q: q[0]
        with patch.object(faces, "small_photos", lambda s, most=1: ["new"][:most]):
            self.f._enroll(self.f.job)
        return self.f.job["state"], self.f.job["text"]

    def setUp(self):
        super().setUp()
        a, b = faces.unit(A), faces.unit(B)
        self.mix = lambda k: k * a + (1 - k * k) ** .5 * faces.unit(b - (b @ a) * a)
        self.f.book.add("Leyla", [a, near(a, .02)], True, "", ["old"], "Leyla xanım")

    def n(self):
        return len(faces.Book(self.path).people["Leyla"]["v"])

    def test_one_photo_and_its_mirror_are_too_little(self):
        self.assertEqual(self.ctl.people()["people"][0]["views"], 1)
        self.f.book.more("Leyla", [self.mix(.6), self.mix(-.1)])
        self.assertEqual(self.ctl.people()["people"][0]["views"], 3)

    def test_what_looks_like_her_is_added_and_the_rest_stays(self):
        self.assertIsNone(self.f.book.match(self.mix(.42))[0])
        self.assertEqual(self.start(self.mix(.42)), ("done", "He knows Leyla better now"))
        p = faces.Book(self.path).people["Leyla"]
        self.assertEqual((len(p["v"]), p["photos"], p["call"], self.f.book.match(self.mix(.42))[0]), (14, ["new", "old"], "Leyla xanım", "Leyla"))

    def test_what_does_not_is_asked_first(self):
        state, text = self.start(self.mix(.1))
        self.assertEqual((state, self.n()), ("ask", 2))
        self.assertIn("does not look much like the photos of Leyla", text)
        json.dumps(self.ctl.people())
        self.assertIn("again", self.ask(do="sure", name="Other"))
        self.assertIn("again", self.ask(do="sure", name="Leyla"))                     # one wrong answer, and it is gone
        self.start(self.mix(.1))
        self.clock.t += self.f.ODD_S + 1
        self.assertIn("again", self.ask(do="sure", name="Leyla"))
        self.start(self.mix(.1))
        self.ask(do="cancel")
        self.assertIn("again", self.ask(do="sure", name="Leyla"))
        self.assertEqual(self.n(), 2)
        self.start(self.mix(.1))
        self.assertIsNone(self.ask(do="sure", name="Leyla"))
        self.assertEqual((self.n(), self.f.odd, self.f.job["state"]), (14, None, "done"))

    def test_somebody_else_he_knows_is_never_added(self):
        self.f.book.add("Farid", [self.mix(.1)] * 3, True)
        state, text = self.start(self.mix(.1))
        self.assertEqual((state, self.n()), ("failed", 2))
        self.assertIn("already: Farid", text)
        self.assertIn("does not know", self.ask(do="add", name="Nobody", more=True))
        self.ctl.auto = True
        self.assertIn("STOP", self.ask(do="add", name="Leyla", more=True))


for _n in [n for n in dir(PeopleInTheAppTest) if n.startswith("test_")]:               # only its helpers: those tests ran already
    setattr(LookAtTest, _n, None)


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
        self.assertIn("He knows Kamran now, from 2 pictures. Not used: picture 2: more than one person", self.up("Kamran", [10, 200, 10], consent=True, photo=True, call="Kamran  bəy", note="boss"))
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
        self.assertIn("different people", self.up("Other", [50, 100], consent=True))
        self.assertIn("Nothing was stored. picture 1: more than one person", self.up("Other", [200], consent=True))
        self.assertEqual([len(p["v"]) for p in self.f.book.people.values()], [1])

    def test_the_good_ones_are_stored_and_each_bad_one_has_its_reason(self):
        text = self.up("Kamran", [50, 10, 10, 200, 10], consent=True)                  # the first one is the wrong person: more than half decide
        self.assertIn("from 3 pictures. Not used: picture 1: shows somebody else; picture 4: more than one person", text)
        with patch.object(self.ctl.faces, "upload", wraps=self.f.upload) as up, patch.object(self.f, "reader", lambda q: near(A)):
            self.assertIsNone(self.ask(do="upload", name="Kamran", more=True, pictures=[None, jpeg(40, 40), jpeg(faces.SIDE + 8, 60), "@@", jpeg(value=10), jpeg(value=10)[:200]]))
            self.f._upload(self.f.job)
        up.assert_called_once()
        text = self.f.job["text"]
        for k, why in ((1, "this phone cannot open it"), (2, "too small"), (3, "too big"), (4, "cannot be opened"), (6, "cannot be opened")):
            self.assertIn("picture %d: %s" % (k, why), text)
        self.assertEqual((self.f.job["state"], len(self.f.book.people["Kamran"]["v"])), ("done", 4))
        self.assertIn("from 1 picture. Not used: picture 1: shows somebody else", self.up("Kamran", [50, 10], more=True))
        self.assertEqual(len(self.f.book.people["Kamran"]["v"]), 5)

    def test_one_that_the_camera_did_not_search_does_not_lose_the_others(self):
        self.f.camera.study.side_effect = [(10, ""), RuntimeError("The camera does not answer"), (10, "")]
        self.assertIn("from 2 pictures. Not used: picture 2: The camera does not answer", self.up("Kamran", [10] * 3, consent=True))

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
        self.assertEqual(self.up("X", [10], consent=True), "Nothing was stored. picture 1: The camera does not answer")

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


def drawn(k=0):
    """A sharp made-up picture: bars, nobody's face."""
    return (np.kron(np.indices((14, 14)).sum(0) % 2, np.ones((8, 8))) * (90 + 40 * (k % 4))).astype(np.uint8)[..., None].repeat(3, 2)


def look_of(v, s=.3, n=3):
    return [(faces.unit(near(v, s)), drawn()) for _ in range(n)]


class NewFacesTest(PeopleInTheAppTest):
    """Whom he met and does not know. A picture here is (numbers, drawing); the reader takes the numbers."""

    def setUp(self):
        super().setUp()
        self.f.changed = Mock()
        self.f.reader = lambda q: q[0] if isinstance(q, tuple) else q
        self.dir = os.path.dirname(os.path.dirname(self.path))

    def meet(self, *sets, img=None):
        """One look, through the real thread's round. -> the answer"""
        self.shots = [(v, drawn() if img is None else img) for v in sets]
        with patch.object(self.f, "TIME_S", .3), patch("time.monotonic", lambda c=time.perf_counter, t=self.clock.t, z=time.perf_counter(): t + c() - z), \
                patch.object(faces, "sharp", lambda q, r=faces.sharp: r(q[1])), patch.object(faces, "small_photos", lambda s, most=1, r=faces.small_photos: r([q[1] for q in s], most)):
            res = self.f.look()
            self.f._after_look(res, self.f.seen)
        return res

    def new(self):
        return self.ctl.new_faces()["new"]

    def test_a_stranger_is_kept_and_joins_himself(self):
        r0 = self.ctl.people(short=True)["new_rev"]
        self.assertEqual(self.meet(*[near(A) for _ in range(3)]), "new")
        self.assertNotEqual(self.ctl.people(short=True)["new_rev"], r0)
        r1 = self.ctl.new_faces()["rev"]
        self.assertEqual(self.ctl.new_faces()["rev"], r1)                             # nothing changed: the app does not ask again
        first, = self.new()
        for _ in range(8):
            self.meet(*[near(A) for _ in range(3)])
        c, = self.new()
        self.assertEqual((c["id"], c["times"], len(c["photos"]), len(self.f.new.all[0]["v"])), (first["id"], 9, faces.SHOWN, faces.SETS))
        self.assertEqual(set(c), {"id", "ago", "times", "photos"})                    # never the numbers
        json.dumps(self.ctl.new_faces())

    def test_two_people_are_never_mixed(self):
        self.meet(near(A), near(B), near(A), near(B))                                 # three of four in one look; one alone is no candidate
        self.meet(*[near(B) for _ in range(3)])
        self.meet(*[near(C) for _ in range(3)])
        for c in self.f.new.all:
            self.assertGreater((c["v"] @ c["v"].T).min(), .5)
        self.assertEqual(len(self.f.new.all), 3)
        self.f.new.clear()
        self.f.new.met(look_of(A) + look_of(B), self.f.book)
        self.assertEqual([len(c["v"]) for c in self.f.new.all], [3, 3])

    def test_somebody_a_little_like_him_is_another_one(self):
        a, b = faces.unit(A), faces.unit(B)
        b = faces.unit(b - (b @ a) * a)
        for like, n in ((.35, 2), (.46, 2), (.6, 1)):                                 # below, SAME is not enough either, clearly above
            self.f.new.clear()
            self.f.new.met(look_of(a, 0), self.f.book)
            self.f.new.met(look_of(like * a + (1 - like ** 2) ** .5 * b, 0), self.f.book)
            self.assertEqual(len(self.f.new.all), n, like)

    def test_one_picture_unclear_or_known_is_no_new_face(self):
        self.assertEqual(self.meet(near(A), near(A)), "unclear")
        self.f.new.met(look_of(A, n=1), self.f.book)
        self.add("Leyla", [near(A) for _ in range(12)])
        self.assertEqual(self.meet(*[near(A) for _ in range(3)]), ("known", "Leyla"))
        self.f.new.met(look_of(A), self.f.book)
        self.assertEqual(self.new(), [])

    def test_one_person_in_other_light_is_one_face(self):
        a, b, c = np.linalg.qr(np.array([A, B, C]).T)[0].T
        lamp, window = .7 * a + .714 * b, .7 * a + .714 * c                           # alike 0.49: too little
        for v in (lamp, window):
            self.f.new.met(look_of(v, .005), self.f.book)
        self.assertEqual(len(self.f.new.all), 2)
        first = self.f.new.all[1]["id"]
        self.f.new.met(look_of(lamp, .005), self.f.book)
        self.f.new.met(look_of(faces.unit(a + .3 * b + .3 * c), .005), self.f.book)   # what is between them joins them
        q, = self.f.new.all
        self.assertEqual((q["id"], q["times"], len(q["v"])), (first, 4, 12))
        self.f.new.clear()
        self.f.new.met(look_of(a, .005)[:2] + look_of(.3 * a + .954 * b, .005)[:1] + look_of(a, .005), self.f.book)
        self.f.new.met(look_of(a, .005) + [(faces.unit(.4 * a + .917 * b), drawn())], self.f.book)      # one bad picture in a look does not make a second person
        self.assertEqual(len(self.f.new.all), 1)

    def test_two_new_faces_become_one_by_hand(self):
        for v in (A, B, C):
            self.f.new.met(look_of(v), self.f.book)
        c, b, a = [q["id"] for q in self.f.new.all]
        self.assertIn("forgotten", self.ask(do="same", id=a, **{"with": "x"}))
        self.assertIn("forgotten", self.ask(do="same", id=a, **{"with": a}))
        self.assertIsNone(self.ask(do="same", id=a, **{"with": b}))
        q = next(q for q in self.f.new.all if q["id"] != c)
        self.assertEqual((len(self.new()), len(q["v"]), q["times"], len(q["photos"])), (2, 6, 2, faces.SHOWN))
        self.assertIsNone(self.name(q["id"], "Leyla"))
        self.assertEqual([self.f.book.match(near(v))[0] for v in (A, B, C)], ["Leyla", "Leyla", None])

    def test_forgotten_by_time_by_hand_and_when_there_are_too_many(self):
        self.meet(*[near(A) for _ in range(3)])
        self.clock.t += faces.FORGET_S - 60
        self.meet(*[near(B) for _ in range(3)])
        self.assertEqual([c["ago"] // 60 for c in self.new()], [0, 29])
        rev = self.ctl.people(short=True)["new_rev"]
        self.clock.t += 61
        self.assertNotEqual(self.ctl.people(short=True)["new_rev"], rev)              # an open page hears of it
        self.assertEqual(len(self.f.new.all), 1)                                      # really gone, not only hidden
        self.assertIsNone(self.ask(do="forget", id=self.new()[0]["id"]))
        self.assertEqual(self.f.new.all, [])
        for k in range(faces.STRANGERS + 3):
            self.clock.t += 1
            self.f.new.met(look_of(rng.normal(size=128), .1), self.f.book)
            first = self.f.new.all[0]["id"] if k == 0 else first
        self.assertEqual(len(self.new()), faces.STRANGERS)
        self.assertNotIn(first, [c["id"] for c in self.new()])

    def test_the_own_thread_forgets_without_the_app(self):
        self.f.new.met(look_of(A), self.f.book)
        self.clock.t += faces.FORGET_S + 1
        self.f.wake = Mock(wait=Mock(side_effect=[False, SystemExit]))
        with self.assertRaises(SystemExit):
            self.f._run()
        self.assertEqual(self.f.new.all, [])

    def test_forgotten_at_the_end_of_the_working_hours(self):
        self.f.new.met(look_of(A), self.f.book)
        with patch.object(self.ctl.work, "off", return_value=False):
            self.go(self.ctl, .3)
        self.assertEqual(len(self.new()), 1)
        with patch.object(self.ctl.work, "off", return_value=True):
            self.go(self.ctl, .3)
        self.assertEqual(self.new(), [])

    def files(self):
        return [os.path.join(d, f) for d, _, fs in os.walk(self.dir) for f in fs]

    def test_nothing_on_disk_in_the_log_or_the_status_and_gone_after_a_restart(self):
        self.meet(*[near(A) for _ in range(3)])
        c = self.new()[0]
        self.assertEqual(self.files(), [])
        self.add("Farid", [near(B) for _ in range(12)])                               # a file is written now, for somebody else
        self.meet(*[near(A) for _ in range(3)])
        marks = [c["id"], c["photos"][0][:60], json.dumps(np.round(self.f.new.all[0]["v"][0], 5).tolist()[:4])[1:-1]]
        for path in self.files():
            with open(path) as f:
                text = f.read()
            for m in marks:
                self.assertNotIn(m, text, path)
        out = json.dumps(self.ctl.api("/api/status", {})) + json.dumps(self.ctl.people()) + json.dumps(self.ctl.people(short=True)) + repr(self.f.log.mock_calls) + repr(self.ctl.events)
        for m in marks:
            self.assertNotIn(m, out)
        with patch.object(threading.Thread, "start"):
            g = faces.FaceID(Mock(), faces.Book(self.path), lambda v: v, Mock())
        self.assertEqual((g.new.all, list(g.book.people)), ([], ["Farid"]))

    def test_what_goes_wrong_after_the_look_is_logged_without_the_face(self):
        self.f.log.reset_mock()
        self.f.wake = Mock(wait=Mock(side_effect=[True, SystemExit]))
        self.f.res = "wait"
        with patch.object(self.f, "look", return_value="new"), patch.object(self.f.new, "met", side_effect=ValueError("SECRET")), self.assertRaises(SystemExit):
            self.f._run()
        self.assertEqual(self.f.answer(), "new")                                      # the greeting has its answer
        self.assertNotIn("SECRET", repr(self.f.log.mock_calls))

    def test_the_greeting_has_its_answer_before_the_face_is_kept(self):
        self.f.wake = Mock(wait=Mock(side_effect=[True, SystemExit]))
        self.f.res, had = "wait", []
        with patch.object(self.f, "look", return_value="new"), patch.object(self.f, "_after_look", lambda *a: had.append(self.f.answer())), self.assertRaises(SystemExit):
            self.f._run()
        self.assertEqual(had, ["new"])

    def name(self, cid, name, **kw):
        return self.ask(**dict(dict(do="name", id=cid, name=name, consent=True), **kw))

    def test_a_name_needs_consent_and_makes_him_known(self):
        self.meet(*[near(A) for _ in range(3)])
        c = self.new()[0]["id"]
        for bad in (None, False, "yes", 1):
            self.assertIn("in writing", self.name(c, "Leyla", consent=bad))
        self.assertIn("letters", self.name(c, "<b>"))
        self.assertEqual((self.files(), len(self.new())), ([], 1))
        self.ctl.auto = True                                                          # he may walk on: no camera is needed
        self.assertIsNone(self.name(c, "Leyla", call="Leyla  xanım", note="sales"))
        p, = faces.Book(self.path).list()
        self.assertEqual((p["name"], p["call"], p["note"], p["photos"], self.new()), ("Leyla", "Leyla xanım", "sales", [], []))
        self.f.changed.assert_called_once()                                           # the greeting is made
        self.assertEqual(self.meet(*[near(A) for _ in range(3)]), ("known", "Leyla"))
        self.assertIn("forgotten", self.name(c, "Other"))

    def test_photos_only_with_their_own_yes(self):
        self.meet(*[near(A) for _ in range(3)])
        self.assertIsNone(self.name(self.new()[0]["id"], "Leyla", photo=True))
        self.assertEqual(len(self.f.book.list()[0]["photos"]), 3)

    def test_a_name_that_is_taken_or_a_face_he_knows(self):
        self.meet(*[near(A) for _ in range(3)])
        self.add("Farid", [near(B) for _ in range(12)])
        c = self.new()[0]["id"]
        self.assertIn("There is a Farid already", self.name(c, "Farid"))
        self.assertEqual(self.f.book.match(near(B))[0], "Farid")
        self.assertEqual(len(self.new()), 1)
        self.add("Leyla", [near(A) for _ in range(12)])
        self.assertEqual(self.new(), [])                                              # stored another way: not new any more


class JoinTest(NewFacesTest):
    """A new face is somebody he knows, and did not recognise."""

    def setUp(self):
        super().setUp()
        self.a = faces.unit(A)
        b, c = faces.unit(B), faces.unit(C)
        self.b = faces.unit(b - (b @ self.a) * self.a)
        self.c = faces.unit(c - (c @ self.a) * self.a - (c @ self.b) * self.b)

    def known(self, name="Leyla", v=None, photos=(), n=3):
        self.f.book.add(name, [self.a if v is None else v] * n, True, "", photos, name)

    def odd(self, like=.41):
        """Leyla in bad light: too little like her for SAME."""
        return like * self.a + (1 - like ** 2) ** .5 * self.c

    def met(self, v, s=.02):
        self.f.new.met(look_of(v, s), self.f.book)
        return self.new()[0]["id"]

    def join(self, cid, name="Leyla"):
        return self.ask(do="join", id=cid, name=name)

    def test_he_is_recognised_afterwards_and_nothing_else_changes(self):
        self.known()
        self.known("Farid", self.b)
        cid = self.met(self.odd())
        self.ctl.auto = True                                                          # no camera needed
        self.assertIsNone(self.join(cid))
        self.assertEqual((self.new(), self.f.book.match(self.odd())[0], self.f.book.match(self.b)[0]), ([], "Leyla", "Farid"))
        p = faces.Book(self.path).people["Leyla"]
        self.assertEqual((len(p["v"]), len(p["learned"]), p["photos"], p["joined"]), (3, faces.AT_ONCE, [], []))        # she did not agree to photos
        self.assertEqual([q["learned"] for q in self.ctl.people()["people"]], [False, True])
        self.assertIsNone(self.f.book.match(self.c)[0])                               # what is only like the joined face stays outside
        self.assertIn("forgotten", self.join(cid))
        self.assertNotIn("Leyla", repr(self.f.log.mock_calls))

    def test_what_is_refused_changes_nothing(self):
        self.known()
        self.known("Farid", self.b)
        cid = self.met(self.odd(.2))
        with open(self.path) as f:
            before = f.read()
        self.assertIn("too different from Leyla", self.join(cid))                     # it would never count
        self.assertIn("does not know", self.join(cid, "Nobody"))
        self.assertIn("does not know", self.join(cid, ""))
        self.assertIn("forgotten", self.join("x"))
        self.f.new.clear()
        cid = self.met(.4 * self.a + .44 * self.b + .8 * self.c, .005)
        self.assertIn("more like Farid", self.join(cid))
        self.f.job = dict(name="X", state="look")
        self.assertIn("still looking", self.join(cid))
        with open(self.path) as f:
            self.assertEqual(f.read(), before)
        self.assertEqual(len(self.new()), 1)

    def test_the_limits_hold(self):
        self.known(n=faces.NUMBERS - 1)
        cid = self.met(self.odd())
        self.assertIsNone(self.join(cid))
        self.assertEqual(len(self.f.book.people["Leyla"]["learned"]), 1)
        self.known(n=faces.NUMBERS)
        self.assertIn("as many", self.join(self.met(self.odd())))
        self.known(n=2)
        for _ in range(faces.LEARNED):
            self.assertIsNone(self.f.book.join("Leyla", [self.odd()] * 3))
        self.assertEqual(len(self.f.book.people["Leyla"]["learned"]), faces.LEARNED)

    def test_the_wrong_person_can_be_taken_back(self):
        own = faces.small_photos([drawn()])
        self.known(photos=own)
        self.assertIsNone(self.join(self.met(self.odd())))
        self.assertEqual(len(self.f.book.list()[0]["photos"]), faces.PHOTOS)          # she agreed to photos: they fill the free places
        self.assertEqual(self.f.book.list()[0]["photos"][0], own[0])
        self.assertEqual(self.f.book.learn("Leyla", [self.odd()]), 0)                 # a wrong one does not pull others in
        self.assertIsNone(self.ask(do="unlearn", name="Leyla"))
        for b in (self.f.book, faces.Book(self.path)):
            p = b.people["Leyla"]
            self.assertEqual((len(p["v"]), len(p["learned"]), p["photos"], p["joined"], b.match(self.odd())[0], b.match(self.a)[0]), (3, 0, own, [], None, "Leyla"))
        self.assertFalse(self.ctl.people()["people"][0]["learned"])
        self.assertIsNone(self.ask(do="unlearn", name="Leyla"))
        self.assertIn("does not know", self.ask(do="unlearn", name="Nobody"))
        self.f.new.met(look_of(self.odd(), .02), self.f.book)
        self.assertEqual(len(self.new()), 1)                                          # and is a new face again

    def test_own_photos_are_never_pushed_out(self):
        own = [faces.small_photos([drawn(k)])[0] for k in range(3)]
        self.known(photos=own[:2])
        self.assertIsNone(self.join(self.met(self.odd())))
        self.assertEqual(self.f.book.list()[0]["photos"][:2], own[:2])
        self.f.book.more("Leyla", [self.a], own[2:])
        self.assertEqual((self.f.book.list()[0]["photos"], self.f.book.people["Leyla"]["joined"]), (own[2:] + own[:2], []))


for _n in [n for n in dir(NewFacesTest) if n.startswith("test_")]:                     # only its helpers: those tests ran already
    setattr(JoinTest, _n, None)


class LearningTest(unittest.TestCase):
    def setUp(self):
        self.path = os.path.join(tempfile.mkdtemp(), "people.json")
        self.book = faces.Book(self.path)
        self.a = faces.unit(A)
        b = faces.unit(B)
        self.b = faces.unit(b - (b @ self.a) * self.a)
        self.book.add("Leyla", [self.a, self.a], True)
        self.book.add("Farid", [self.b, self.b], True)

    def mix(self, like):
        return like * self.a + (1 - like ** 2) ** .5 * self.b

    def other(self, like):
        """So much like Leyla, the rest like nobody."""
        r = rng.normal(size=128)
        r = faces.unit(r - (r @ self.a) * self.a - (r @ self.b) * self.b)
        return like * self.a + (1 - like ** 2) ** .5 * r

    def test_only_when_sure_and_only_what_is_new(self):
        for v in (self.other(.58), self.other(.95), self.mix(.7), self.b):            # not sure, nothing new, as much like Farid
            self.assertEqual(self.book.learn("Leyla", [v]), 0)
        self.assertEqual(self.book.learn("Nobody", [self.a]), 0)
        rev = self.book.rev
        self.assertEqual(self.book.learn("Leyla", [self.other(.75) for _ in range(5)]), faces.AT_ONCE)
        self.assertNotEqual(self.book.rev, rev)                                       # the app offers to forget it now
        rev = self.book.rev
        self.book.learn("Leyla", [self.other(.75)])
        self.assertEqual(self.book.rev, rev)                                          # nothing the app shows
        for _ in range(10):
            self.book.learn("Leyla", [self.other(.75) for _ in range(5)])
        p = faces.Book(self.path).people["Leyla"]
        self.assertEqual((len(p["v"]), len(p["learned"])), (2, faces.LEARNED))
        np.testing.assert_allclose(p["v"], [self.a, self.a], atol=1e-4)               # what was given at the start stays

    def test_it_never_moves_towards_somebody_else(self):
        for like in np.linspace(1, 0, 200):                                           # a slow walk from Leyla to Farid
            self.book.learn("Leyla", [self.mix(like)])
            self.book.learn("Farid", [self.mix(1 - like)])
        self.assertTrue(len(self.book.people["Leyla"]["learned"]))
        for v in self.book.people["Leyla"]["learned"]:
            self.assertGreater(v @ self.a - v @ self.b, faces.CLEAR - .01)
        self.assertEqual((self.book.match(self.a)[0], self.book.match(self.b)[0]), ("Leyla", "Farid"))

    def test_a_learned_set_does_not_open_the_door_for_the_next(self):
        q, _ = np.linalg.qr(np.stack([self.a, self.b] + [rng.normal(size=128) for _ in range(4)], 1))
        a, _, c, *r = q.T * np.sign(q.T @ self.a + 1e-9)[:, None]                      # c: a stranger, nothing like Leyla
        for k in r:
            self.assertEqual(self.book.learn("Leyla", [.75 * a + .661 * (.75 * c + .661 * k)]), 1)
        half = .5 * a + .866 * c                                                      # like the learned ones, too little like Leyla herself
        self.assertGreater(faces.likeness(self.book.people["Leyla"]["learned"], half), .75)
        self.assertEqual(self.book.learn("Leyla", [half]), 0)
        self.assertGreater(faces.likeness(self.book.people["Leyla"]["learned"], c), faces.SAME)      # and what they have in common is a stranger:
        self.assertIsNone(self.book.match(c)[0])                                      # still not Leyla
        self.assertEqual(self.book.match(.75 * a + .661 * r[0])[0], "Leyla")

    def test_never_more_numbers_than_the_limit(self):
        self.book.learn("Leyla", [self.other(.75), self.other(.75)])
        self.book.more("Leyla", [self.other(.9) for _ in range(faces.NUMBERS - 3)])
        p = self.book.people["Leyla"]
        self.assertEqual((len(p["v"]), len(p["learned"])), (faces.NUMBERS - 1, 1))     # given ones first
        self.book.more("Leyla", [self.other(.9)] * 6)
        p = self.book.people["Leyla"]
        self.assertEqual((len(p["v"]), len(p["learned"])), (faces.NUMBERS, 0))
        self.assertEqual(self.book.learn("Leyla", [self.other(.75)]), 0)

    def test_old_and_new_files(self):
        self.book.learn("Leyla", [self.other(.75)])
        self.book.edit("Leyla", "Leyla", "x")
        with open(self.path) as f:
            d = json.load(f)
        self.assertEqual((len(d["Leyla"]["v"]), len(d["Leyla"]["learned"])), (2, 1))   # an older version reads "v" and nothing else
        for bad in ("gone", None, "x", [[1, 2]], 5):
            if bad == "gone":
                del d["Leyla"]["learned"]
            else:
                d["Leyla"]["learned"] = d["Leyla"]["joined"] = bad
            with open(self.path, "w") as f:
                json.dump(d, f)
            b = faces.Book(self.path)
            self.assertEqual((b.match(self.a)[0], b.match(self.b)[0], len(b.people["Leyla"]["learned"])), ("Leyla", "Farid", 0))
            self.assertEqual(b.learn("Leyla", [self.other(.75)]), 1)

    def look(self, votes):
        with patch.object(threading.Thread, "start"):
            f = faces.FaceID(Mock(), self.book, None, Mock())
        f._after_look(("known", "Leyla"), votes)
        return len(self.book.people["Leyla"]["learned"])

    def test_only_sharp_pictures_and_only_when_nobody_else_was_seen(self):
        import cv2
        v, blurred = self.other(.75), cv2.GaussianBlur(drawn(), (0, 0), 9)
        self.assertEqual(self.look([(v, blurred, "Leyla")] * 3), 0)
        self.assertEqual(self.look([(v, drawn(), "Leyla")] * 3 + [(self.b, drawn(), None)]), 0)
        self.assertEqual(self.look([(v, drawn(), "Leyla")] * 3), 1)                    # three times the same: kept once

    def test_why_he_learned_nothing_is_counted_and_told_once_an_hour_without_names(self):
        import cv2
        log, clock = Mock(), Mock(return_value=100.)
        with patch.object(threading.Thread, "start"), patch("time.monotonic", clock):
            f = faces.FaceID(log, self.book, None, Mock())
            blurred, v = cv2.GaussianBlur(drawn(), (0, 0), 9), self.other(.75)
            look = lambda *q: f._after_look(("known", "Leyla"), list(q))
            look(*[(v, blurred, "Leyla")] * 3)                                         # only the limit for sharpness kept these out
            look((self.a, blurred, "Leyla"), (self.other(.5), blurred, "Leyla"))       # these are of no use, sharp or not
            look((v, drawn(), "Leyla"), (self.a, drawn(), "Leyla"), (self.other(.5), drawn(), "Leyla"))
            look((self.a, drawn(), "Leyla"), (self.b, drawn(), None))
            n = f.learning()
            self.assertEqual([n[k] for k in ("looks", "learned", "blurred", "same", "unsure", "full")], [4, 1, 3, 2, 4, 0])
            self.assertLess(n["best"], n["needed"])
            json.dumps(n)
            log.assert_not_called()
            clock.return_value += faces.TELL_S
            look((self.a, drawn(), "Leyla"))
            look((self.a, drawn(), "Leyla"))
            line, = [c[0][0] for c in log.call_args_list]
            self.assertIn("5 looks at known people, 1 new views", line)
            self.assertIn("3 not sharp (sharpness mostly", line)
            self.assertNotIn("Leyla", line)
            clock.return_value += faces.TELL_S
            f._tell()                                                                  # nobody came since: also told, by the idle thread
            f._tell()
            self.assertEqual(log.call_count, 2)
            clock.return_value += faces.TELL_S
            f._tell()
            self.assertEqual((log.call_count, f.learning()["looks"]), (2, 6))          # nothing to tell

    def test_no_room_is_counted(self):
        self.book.more("Leyla", [self.other(.9) for _ in range(faces.NUMBERS)])
        why = {}
        self.assertEqual(self.book.learn("Leyla", [self.other(.7)], why), 0)
        self.assertEqual(why, {"full": 1})


class HelloTest(unittest.TestCase):
    def setUp(self):
        self.dir = os.path.join(tempfile.mkdtemp(), "hello")
        self.audio = Mock(files={"hi_pat_1": "x"})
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
        self.assertEqual(set(self.audio.files), {"hi_pat_1", k, m})
        self.assertEqual(stat.S_IMODE(os.stat(self.h.path("Kamran bəy")).st_mode), 0o600)
        others = ["people.json", "hello_leyla.wav", "hello_0123456789ab.wav.txt", "hi_pat_1.wav", "xhello_0123456789ab.wav"]
        for f in others + ["hello_0123456789ab.wav.tmp"]:
            open(os.path.join(self.dir, f), "w").close()
        os.mkdir(os.path.join(self.dir, "hello_0123456789ab.wav"))
        self.h.want(["Leyla xanım"])
        self.h.once()
        self.assertEqual(sorted(os.listdir(self.dir)), sorted(others + ["hello_0123456789ab.wav", m + ".wav"]))
        self.assertEqual((set(self.audio.files), len(self.said)), ({"hi_pat_1", m}, 1))             # not spoken again

    def test_one_that_cannot_be_spoken_does_not_stop_the_others(self):
        self.h.want(["Bad", "Leyla xanım"])
        self.h.once()
        self.assertEqual(set(self.audio.files), {"hi_pat_1", hello.key("Leyla xanım")})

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
                ctl.faces = Mock(saw=3)
                ctl.faces.answer.return_value = who
                ctl.audio.status.return_value = {"names": ["hi_1", "happy_1", LEYLA], "playing": False}
                ctl.faces.book.people = {"Leyla": {"call": "Leyla xanım"}, "Farid": {"call": ""}}
                ctl.greeted = {"Leyla": self.clock.t - ago}
            ctl, r = self.meet(up, prepare=prepare)
            t0 = self.clock.t
            self.go(ctl, 40, lambda: ctl.state != "GREET")
            self.assertNotEqual(ctl.state, "GREET")
            self.assertTrue(ctl.faces.moves.called)                    # while he turned
            self.assertEqual(sum(q in ("hi_1", LEYLA) for q in self.sounds(ctl)), hi, (up, who, ago))         # once, by name or the usual one
            if not hi:
                self.assertEqual(self.sounds(ctl), [])
                self.assertLess(self.clock.t - t0, 9.)                 # and he does not stand there waiting to be stroked

    def run_one(self, up, who, new=True, call="Leyla xanım", sound=LEYLA, saw=3):
        def prepare(ctl):
            ctl.args.card_for_new = new
            ctl.faces = Mock(saw=saw)
            ctl.faces.answer.return_value = who
            ctl._like = lambda a, b: 1.0
            ctl.faces.book.people = {"Leyla": {"call": call}}
            ctl.audio.status.return_value = {"names": ["hi_1", "happy_1", "intro_en", sound], "playing": False}
        ctl, r = self.meet(up, prepare=prepare)
        self.go(ctl, 30, lambda: ctl.state != "GREET")
        self.ctl = ctl
        return ctl.disp.give_card.call_count, self.sounds(ctl)

    def test_rules(self):
        self.assertEqual(self.run_one(0, "new"), (1, ["hi_1", "intro_en", "happy_1"]))
        self.assertEqual(self.run_one(0, "unclear"), (1, ["hi_1", "intro_en", "happy_1"]))
        self.assertEqual(self.run_one(0, "new", new=False), (0, ["hi_1", "happy_1"]))

    def test_no_face_no_greeting(self):
        """The owner, 2026-12-28: he greeted somebody, or the humanoid robot, of whom he had two bad pictures (eyes 30 pixels apart)."""
        for up in (0, 1):
            for who, saw in (("unclear", 0), ("unclear", 2), ("wait", 0)):
                self.assertEqual(self.run_one(up, who, saw=saw), (0, []), (up, who, saw))
                self.assertEqual(self.ctl.met.people, [])                       # not greeted, so he may try again when the face shows
                self.assertNotEqual(self.ctl.state, "PLAY")

    def test_somebody_he_knows_gets_a_greeting_by_name_and_no_card(self):
        """Since 2026-12-24. Before, a raised hand got a known person one card a day, and the name came after the usual greeting."""
        for up in (0, 1):
            self.assertEqual(self.run_one(up, ("known", "Leyla")), (0, [LEYLA, "happy_1"]))

    def test_without_a_greeting_by_name_the_usual_one(self):
        self.assertEqual(self.run_one(1, ("known", "Leyla"), call=""), (0, ["hi_1", "happy_1"]))
        self.assertEqual(self.run_one(1, ("known", "Leyla"), sound="hello_other"), (0, ["hi_1", "happy_1"]))      # not spoken yet

    def test_he_looks_first_but_is_not_silent_for_long(self):
        K = ("known", "Leyla")
        for stored, answers, lo, hi, sound in ((True, ["wait"] * 8 + [K], .5, 1.2, LEYLA),
                                               (True, ["unclear", "wait", "wait", K], 0., .8, LEYLA), (True, ["unclear"], 0., .4, "hi_1"), (False, ["wait"] * 8 + ["new"], .5, 1.2, "hi_1")):
            def prepare(ctl):
                ctl.faces, seq = Mock(saw=3), []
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
            ctl.args.card_for_new, ctl.faces = True, Mock(saw=3)
            ctl.faces.book.people = {"Leyla": {"call": "Leyla xanım"}}
            ctl.faces.answer.side_effect = lambda: ("known", "Leyla") if ctl.greet.phase == "look" else "unclear"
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
