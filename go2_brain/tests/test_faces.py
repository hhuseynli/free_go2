"""Known people, who gets a card, the introduction. No network, no robot, no models."""
import os
import stat
import tempfile
import threading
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


class WhoGetsACardTest(Base):
    meet = _G.meet
    sounds = _G.sounds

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
