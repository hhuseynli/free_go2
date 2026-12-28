"""Own 3D figures of people he knows, and whose name the picture in the app shows. Invented people and shapes only."""
import gzip
import json
import math
import os
import shutil
import stat
import struct
import subprocess
import tempfile
import unittest
from unittest.mock import Mock

import numpy as np

import faces
import figures
import scene
import wander
from tests.test_greet import GreetTest as _G
from tests.test_login import PW, WebTest as _W
from tests.test_neo import Base


def shape(n=3):
    head = json.dumps({"parts": {"skin": {}}}).encode()
    return struct.pack("<I", len(head)) + head + bytes(range(n))


def figure(*names, n=3):
    return figures.pack(names or ("Leyla",), {"skin": "#808080"}, shape(n))


def book(*names):
    b = faces.Book(os.path.join(tempfile.mkdtemp(), "faces", "people.json"))
    for i, n in enumerate(names):
        b.add(n, np.eye(8, dtype=np.float32)[i:i + 1], True)
    return b


class FileTest(unittest.TestCase):
    def test_there_and_back(self):
        names, look, s = figures.unpack(figure("Leyla", "Leyla xanım"))
        self.assertEqual((names, look, s), (["Leyla", "Leyla xanım"], {"skin": "#808080"}, shape()))

    def test_what_is_no_figure(self):
        good = figure()
        for bad in (b"", b"x", good[:40], gzip.compress(b"FIG1"), gzip.compress(b"NONE" + gzip.decompress(good)[4:]), gzip.compress(b"FIG1\xff\xff\xff\x7f{}"), b"0" * (figures.MOST + 1), gzip.compress(bytes(4 * figures.MOST + 2))):
            with self.assertRaises(ValueError):
                figures.unpack(bad)
            f = figures.Figures(tempfile.mkdtemp())
            with self.assertRaises(ValueError):
                f.put("Leyla", bad)
            self.assertIsNone(f.key("Leyla"))

    def test_whose_it_is(self):
        P = ["Leyla", "Farid müəllim", "Farid", "Nigar A", "Nigar B"]
        for names, who in ((["leyla"], "Leyla"), (["Farid"], "Farid"), (["Nigar"], None), (["Orxan"], None), (["X", "Farid müəllim"], "Farid müəllim")):
            self.assertEqual(figures.whose(names, P), who, names)
        self.assertEqual(figures.whose(["Farid"], P[:2]), "Farid müəllim")

    def test_only_he_reads_it_and_no_name_outside(self):
        b = book("Leyla")
        f = figures.Figures.beside(b.path)
        f.put("Leyla", figure())
        self.assertEqual(f.folder, os.path.join(os.path.dirname(b.path), "figures"))
        self.assertEqual(stat.S_IMODE(os.stat(f.folder).st_mode), 0o700)
        for q in os.listdir(f.folder):
            self.assertEqual(stat.S_IMODE(os.stat(os.path.join(f.folder, q)).st_mode), 0o600)
            self.assertNotIn("eyla", q)
        k = f.key("Leyla")
        self.assertEqual(f.get(k, b.people), figure())
        self.assertIsNone(f.get(k, []))                          # not stored any more
        self.assertIsNone(f.get("../people.json", b.people))
        f.put("Leyla", figure(n=9))
        self.assertNotEqual(f.key("Leyla"), k)

    def test_it_goes_with_the_person(self):
        b = book("Leyla", "Farid")
        f = figures.Figures.beside(b.path)
        f.put("Leyla", figure())
        self.assertIsNone(b.edit("Leyla", "Leyla xanım", ""))
        self.assertIsNone(f.key("Leyla"))
        self.assertEqual(f.get(f.key("Leyla xanım"), b.people), figure())
        self.assertTrue(b.delete("Farid"))
        self.assertTrue(b.delete("Leyla xanım"))
        self.assertEqual(os.listdir(f.folder), [])
        b.add("Leyla xanım", np.eye(8, dtype=np.float32)[:1], True)      # somebody else of the same name
        self.assertIsNone(f.key("Leyla xanım"))

    def test_never_in_git(self):
        if not shutil.which("git"):
            self.skipTest("git")
        r = subprocess.run(["git", "check-ignore", "-q", "faces/figures/x.fig"], cwd=wander.HERE)
        if r.returncode == 128:
            self.skipTest("no repository here")
        self.assertEqual(r.returncode, 0)

    def test_the_drawing_is_valid(self):
        if not shutil.which("node"):
            self.skipTest("node")
        for n in ("figure", "twin"):
            with open(os.path.join(wander.HERE, "phone", n + ".js"), "rb") as f:
                r = subprocess.run(["node", "--input-type=module", "--check"], stdin=f, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=60)
            self.assertEqual(r.returncode, 0, r.stdout.decode())


class NameTest(unittest.TestCase):
    pose, none = (0.0, 0.0, 0.0), np.zeros((0, 2))

    def setUp(self):
        self.p, self.t = scene.People(), 0.0

    def see(self, *at, n=4):
        for _ in range(n):
            self.t += .15
            self.p.update(self.t, self.pose, [q + (False,) + q[2:] if len(q) == 2 else (q[0], q[1], False, q[2]) for q in at], True, self.none)
        return [q.get("name") for q in self.p.show()]

    def test_the_one_who_is_there(self):
        self.see((2, 0))
        self.assertTrue(self.p.name(self.t, "Leyla", 2.1, .1))
        self.assertEqual(self.see((2, 0), n=40), ["Leyla"])

    def test_nobody_there_or_not_sure(self):
        self.assertFalse(self.p.name(0, "Leyla", 2, 0))
        self.see((2, 0), n=1)
        self.assertFalse(self.p.name(self.t, "Leyla", 2, 0))              # seen once: can be a mistake
        self.see((2, 0))
        self.assertFalse(self.p.name(self.t, "Leyla", 3.2, 0))            # somewhere else
        self.assertEqual(self.see((2, 0), (2, 1.0)), [None, None])
        self.assertFalse(self.p.name(self.t, "Leyla", 2, 0))              # two close together
        self.assertFalse(self.p.name(self.t + 1, "Leyla", 2, 0))

    def test_a_robot_has_no_name(self):
        self.see((2, 0, True))
        self.assertFalse(self.p.name(self.t, "Leyla", 2, 0))

    def test_somebody_comes_close(self):
        self.see((2, 0), (2, 2.5))
        self.assertTrue(self.p.name(self.t, "Leyla", 2, 0))
        self.assertEqual(self.see((2, 0), (2, 2.5)), ["Leyla", None])
        for k in range(12):
            self.see((2, 0), (2, 2.5 - .15 * k), n=2)
        self.assertEqual(set(self.see((2, 0), (2, 2.5))), {None})         # and it does not come back by itself

    def test_gone_from_the_picture(self):
        self.see((2, 0))
        self.p.name(self.t, "Leyla", 2, 0)
        legs = np.array([[2 + .05 * k, .02 * k] for k in range(-3, 4)])
        names = []
        for k in range(25):                                               # behind him the LiDAR keeps the place, not the name
            self.t += .15
            self.p.update(self.t, (0, 0, math.pi), [], True, legs)
            names.append([q.get("name") for q in self.p.show()])
        self.assertEqual((names[2], names[-1]), (["Leyla"], [None]))

    def test_a_jump_is_somebody_else(self):
        self.see((2, 0))
        self.p.name(self.t, "Leyla", 2, 0)
        self.assertEqual(self.see((2, .8), n=1), [None])

    def test_a_name_is_there_once(self):
        self.see((2, -1.5), (2, 1.5))
        self.p.name(self.t, "Leyla", 2, -1.5)
        self.p.name(self.t, "Leyla", 2, 1.5)
        self.assertEqual(sorted(self.see((2, -1.5), (2, 1.5)), key=str), ["Leyla", None])


class GreetingTest(Base):
    meet = _G.meet

    def met(self, who=("known", "Leyla"), other=None, own=True, up=0):
        b = book("Leyla", "Farid")
        if own:
            figures.Figures.beside(b.path).put("Leyla", figure())
        self.n = 0

        def prepare(ctl):
            f = ctl.faces = Mock(book=b, saw=3)
            ctl.args.sim = False                              # the camera of the test, not the visitor of the simulator
            f.answer.side_effect = lambda: "wait" if ctl.greet.phase == "turn" else who
            ctl.audio.status.return_value = {"names": ["hi_1", "happy_1"], "playing": False}
            latest = ctl.cam.latest

            def more():
                s = latest()[0]
                self.n += 1
                s["persons"] = s["persons"] + ([other + (0,)] if other else [])
                s.update(t=float(self.n), seen=[(a, d, False, False) for a, d, _ in s["persons"]])
                return s, 0.
            ctl.cam.latest = more
        ctl, r = self.meet(up, prepare=prepare)
        return ctl

    def look(self, ctl, secs):
        out, t0 = [], self.clock.t
        while self.clock.t - t0 < secs:
            self.go(ctl, .05)
            d = json.loads(json.dumps(ctl.scene_json()))
            out.append(([(p.get("name"), "fig" in p) for p in d["people"]], d.get("hi", {}).get("name")))
        return out

    def test_he_greets_somebody_he_knows(self):
        ctl = self.met()
        out = self.look(ctl, 6)
        self.assertIn(([("Leyla", True)], "Leyla"), out)
        self.assertIn("hi", ctl.scene_json(me=True))
        self.assertEqual(ctl.figure(ctl.scene_json(me=True)["hi"]["fig"]), figure())
        self.go(ctl, ctl.HI_S)
        self.assertNotIn("hi", ctl.scene_json(me=True))

    def test_without_an_own_figure(self):
        self.assertIn(([("Leyla", False)], "Leyla"), self.look(self.met(own=False), 6))

    def test_strangers_have_no_name(self):
        for who in ("new", "unclear"):
            for people, hi in self.look(self.met(who), 6):
                self.assertTrue(all(q == (None, False) for q in people) and hi is None)

    def test_two_people_nobody_gets_the_name(self):
        out = self.look(self.met(other=(-.5, 2.5)), 6)
        self.assertTrue(any(len(p) == 2 for p, _ in out))
        self.assertTrue(all(q == (None, False) for p, _ in out for q in p))

    def test_deleted_is_gone_at_once(self):
        ctl = self.met()
        self.assertIn(([("Leyla", True)], "Leyla"), self.look(ctl, 3))
        key = ctl.scene_json()["hi"]["fig"]
        self.assertIsNone(ctl._people({"do": "remove", "name": "Leyla"}))
        d = ctl.scene_json()
        self.assertTrue(d["people"])
        self.assertNotIn("Leyla", json.dumps(d))
        self.assertNotIn("fig", json.dumps(d))
        self.assertIsNone(ctl.figure(key))
        self.assertNotIn("hi", ctl.scene_json(me=True))
        self.assertFalse(ctl.scene.named())

    def test_another_name(self):
        ctl = self.met()
        self.look(ctl, 3)
        self.assertIsNone(ctl._people({"do": "edit", "name": "Leyla", "new": "Leyla A", "note": ""}))
        self.assertEqual([(p["name"], "fig" in p) for p in ctl.scene_json()["people"]], [("Leyla A", True)])

    def test_nobody_has_the_app_open(self):
        """The picture is kept up to date by himself then, and only as long as there is a name."""
        ctl = self.met()
        for _ in range(40):
            self.go(ctl, .05)
            self.assertTrue(ctl._names_open())
        self.assertEqual([p["name"] for p in ctl.scene.json(0)["people"] if "name" in p], ["Leyla"])
        ctl.greet, ctl.cam.latest = None, lambda: None
        self.clock.t += 3
        ctl._names_open()
        self.assertFalse(ctl._names_open())

    def test_the_status_has_no_names(self):
        ctl = self.met()
        self.look(ctl, 3)
        self.assertNotIn("fig", json.dumps(ctl.scene_json(me=True).get("people", "")))


del _G


class WebTest(_W):
    def test_only_who_is_logged_in(self):
        b = book("Leyla")
        figs = figures.Figures.beside(b.path)
        figs.put("Leyla", figure())
        key = figs.key("Leyla")
        self.ctl.figure.side_effect = lambda k: figs.get(k, b.people)
        self.assertEqual(self.ask("/api/figure?of=" + key)[0], 401)
        me = self.ctl.login.ask({"password": PW}, "127.0.0.2", None)[1]
        self.assertIsNotNone(me)
        code, *_, data = self.ask("/api/figure?of=" + key, key=me)
        self.assertEqual((code, data), (200, figure()))
        for bad in ("", "x", "../people.json", "%2e%2e/people.json"):
            self.assertEqual(self.ask("/api/figure?of=" + bad, key=me)[0], 404, bad)
        b.delete("Leyla")
        self.assertEqual(self.ask("/api/figure?of=" + key, key=me)[0], 404)


for n in [n for n in dir(_W) if n.startswith("test_")]:                   # those run in test_login
    setattr(WebTest, n, None)
del _W

if __name__ == "__main__":
    unittest.main()
