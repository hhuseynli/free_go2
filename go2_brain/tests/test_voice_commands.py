import io
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import voice_commands as vc  # noqa: E402


class PhraseTest(unittest.TestCase):
    def test_normalize_and_match(self):
        self.assertEqual(vc.phrase_to_intent("Robot, STOP!"), "stop")
        self.assertEqual(vc.phrase_to_intent("robot  follow me"), "follow")
        self.assertIsNone(vc.phrase_to_intent("stop"))  # prefix required
        self.assertIsNone(vc.phrase_to_intent("robot dance"))
        self.assertIsNone(vc.phrase_to_intent(""))

    def test_no_dangerous_commands(self):
        for phrase, (intent, _) in vc.COMMANDS.items():
            self.assertTrue(phrase.startswith("robot "))
            for bad in ("flip", "jump", "pounce", "handstand", "dance"):
                self.assertNotIn(bad, intent)

    def test_keywords_file(self):
        kw = vc.keywords_file().splitlines()
        self.assertIn("ROBOT STOP", kw)
        self.assertEqual(len(kw), len(vc.COMMANDS))


class MapperTest(unittest.TestCase):
    def test_stop_accepted_on_first_hit(self):
        m = vc.CommandMapper()
        d = m.heard(1.0, "robot stop")
        self.assertTrue(d.accepted)
        self.assertEqual(d.intent, "stop")

    def test_other_commands_need_confirmation(self):
        m = vc.CommandMapper()
        self.assertIsNone(m.heard(1.0, "robot follow me"))
        d = m.heard(1.6, "robot follow me")
        self.assertTrue(d.accepted)
        self.assertEqual(d.intent, "follow")

    def test_two_hits_same_window_do_not_confirm(self):
        m = vc.CommandMapper()
        self.assertIsNone(m.heard(1.0, "robot sit"))
        self.assertIsNone(m.heard(1.1, "robot sit"))

    def test_hits_too_far_apart_do_not_confirm(self):
        m = vc.CommandMapper()
        self.assertIsNone(m.heard(1.0, "robot sit"))
        self.assertIsNone(m.heard(3.0, "robot sit"))  # 4 windows later

    def test_cooldown(self):
        m = vc.CommandMapper()
        self.assertTrue(m.heard(1.0, "robot stop").accepted)
        self.assertIsNone(m.heard(2.0, "robot stop"))
        self.assertTrue(m.heard(4.5, "robot stop").accepted)

    def test_quiet_refuses_all_but_stop(self):
        m = vc.CommandMapper(quiet=lambda t: "quiet hours")
        m.heard(1.0, "robot say hello")
        d = m.heard(1.5, "robot say hello")
        self.assertFalse(d.accepted)
        self.assertEqual(d.reason, "quiet hours")
        self.assertTrue(m.heard(2.0, "robot stop").accepted)

    def test_stop_cancels_pending(self):
        m = vc.CommandMapper()
        self.assertIsNone(m.heard(1.0, "robot go charge"))
        self.assertTrue(m.heard(1.2, "robot stop").accepted)
        self.assertIsNone(m.heard(1.6, "robot go charge"))

    def test_unknown_text_ignored(self):
        self.assertIsNone(vc.CommandMapper().heard(1.0, "good morning"))


class FileTest(unittest.TestCase):
    def test_run_from_file_and_cli(self):
        with tempfile.NamedTemporaryFile("w", suffix=".tsv", delete=False) as f:
            f.write("# test\n0.1\trobot follow me\n0.7\trobot follow me\n5.0\trobot stop\n"
                    "6.0\trobot sit\n6.6\trobot sit\n")
            path = f.name
        try:
            out = io.StringIO()
            ds = vc.run(vc.TextFileSpotter(path), vc.CommandMapper(), out=out)
            self.assertEqual([d.intent for d in ds], ["follow", "stop", "sit"])
            self.assertTrue(all(d.accepted for d in ds))
            self.assertEqual(vc.main(["--file", path, "--quiet-from", "6", "--quiet-to", "7"]), 0)
        finally:
            os.unlink(path)

    def test_bad_line(self):
        with tempfile.NamedTemporaryFile("w", suffix=".tsv", delete=False) as f:
            f.write("nonsense\n")
            path = f.name
        try:
            with self.assertRaises(ValueError):
                list(vc.TextFileSpotter(path).hits())
        finally:
            os.unlink(path)


if __name__ == "__main__":
    unittest.main()
