"""Unit tests for announce.py. Run: cd go2_brain && python3 -m unittest discover -s tests"""
import datetime as dt
import json
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from announce import Announcer, CommandPlayer, Entry, LogPlayer, load_schedule, parse_days  # noqa: E402

MON = dt.datetime(2026, 12, 7)   # a Monday
SAT = dt.datetime(2026, 12, 12)


def at(day, hh, mm, ss=0):
    return day.replace(hour=hh, minute=mm, second=ss)


class Rec(LogPlayer):
    def __init__(self, ok=True):
        super().__init__(lambda m: None)
        self.played = []
        self.ok = ok

    def play(self, entry):
        if self.ok:
            self.played.append(entry.text)
        return self.ok


class TestParse(unittest.TestCase):
    def test_days(self):
        self.assertEqual(parse_days("daily"), set(range(7)))
        self.assertEqual(parse_days("mon-fri"), {0, 1, 2, 3, 4})
        self.assertEqual(parse_days("sat,sun"), {5, 6})
        self.assertEqual(parse_days("fri-mon"), {4, 5, 6, 0})
        self.assertEqual(parse_days("Monday, Wed"), {0, 2})

    def test_bad_entries(self):
        with self.assertRaises(ValueError):
            Entry("25:00", text="x")
        with self.assertRaises(ValueError):
            Entry("10:00")
        with self.assertRaises(ValueError):
            parse_days("funday")

    def test_load_relative_file(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "s.json")
            with open(p, "w") as f:
                json.dump([{"time": "13:00", "file": "audio/a.mp3"}, {"time": "9:05", "text": "hi"}], f)
            es = load_schedule(p)
            self.assertEqual(es[0].file, os.path.join(d, "audio/a.mp3"))
            self.assertEqual(es[1].time, dt.time(9, 5))


class TestAnnouncer(unittest.TestCase):
    def make(self, ok=True, **kw):
        rec = Rec(ok)
        a = Announcer([Entry("13:00", "mon-fri", "lunch"), Entry("17:45", "daily", "close")],
                      rec, log=lambda m: None, **kw)
        return a, rec

    def test_plays_once_when_due_and_idle(self):
        a, rec = self.make()
        a.tick(at(MON, 12, 59, 59), True)
        self.assertEqual(rec.played, [])
        a.tick(at(MON, 13, 0, 0), True)
        a.tick(at(MON, 13, 0, 1), True)
        a.tick(at(MON, 13, 5), True)
        self.assertEqual(rec.played, ["lunch"])

    def test_waits_while_busy_then_plays(self):
        a, rec = self.make()
        a.tick(at(MON, 13, 0), False)
        a.tick(at(MON, 13, 6), False)
        self.assertEqual(rec.played, [])
        a.tick(at(MON, 13, 7), True)
        self.assertEqual(rec.played, ["lunch"])

    def test_missed_after_grace(self):
        a, rec = self.make()
        a.tick(at(MON, 13, 0), False)
        a.tick(at(MON, 13, 10, 1), False)
        a.tick(at(MON, 13, 11), True)
        self.assertEqual(rec.played, [])
        self.assertIn("missed", a.last)

    def test_blocked_skips(self):
        a, rec = self.make()
        a.tick(at(MON, 17, 45), True, blocked="quiet hours")
        a.tick(at(MON, 17, 56), True, blocked="quiet hours")
        self.assertEqual(rec.played, [])
        self.assertIn("quiet hours", a.last)

    def test_day_filter_and_next_day(self):
        a, rec = self.make()
        a.tick(at(SAT, 13, 0), True)
        self.assertEqual(rec.played, [])        # mon-fri only
        a.tick(at(SAT, 17, 45), True)
        self.assertEqual(rec.played, ["close"])
        a.tick(at(SAT + dt.timedelta(days=1), 17, 45), True)
        self.assertEqual(rec.played, ["close", "close"])

    def test_start_after_grace_does_not_play_old(self):
        a, rec = self.make()
        a.tick(at(MON, 15, 0), True)
        self.assertEqual(rec.played, [])

    def test_player_busy_retries(self):
        a, rec = self.make(ok=False)
        a.tick(at(MON, 13, 0), True)
        rec.ok = True
        a.tick(at(MON, 13, 0, 5), True)
        self.assertEqual(rec.played, ["lunch"])

    def test_next_entry(self):
        a, _ = self.make()
        t, e = a.next_entry(at(MON, 12, 0))
        self.assertEqual((e.text, t.hour), ("lunch", 13))
        a.tick(at(MON, 13, 0), True)
        t, e = a.next_entry(at(MON, 13, 0, 1))
        self.assertEqual(e.text, "close")
        t, e = a.next_entry(at(SAT, 18, 0))
        self.assertEqual((e.text, t.date()), ("close", (SAT + dt.timedelta(days=1)).date()))
        self.assertIn("close", a.status(at(SAT, 18, 0))["next"])


class FakeProc:
    def __init__(self):
        self.running = True

    def poll(self):
        return None if self.running else 0


class TestCommandPlayer(unittest.TestCase):
    def test_argv_without_shell_and_busy(self):
        calls = []

        def popen(argv, **kw):
            calls.append(argv)
            return FakeProc()
        with tempfile.NamedTemporaryFile(suffix=".mp3") as f:
            p = CommandPlayer("mpg123 -q {file}", "espeak-ng {text}", log=lambda m: None, popen=popen)
            self.assertTrue(p.play(Entry("10:00", text="a; rm -rf /", file=f.name)))
            self.assertEqual(calls[0], ["mpg123", "-q", f.name])
            self.assertFalse(p.play(Entry("10:00", text="b")))    # still playing
            p.proc.running = False
            self.assertTrue(p.play(Entry("10:00", text="hello; reboot")))
            self.assertEqual(calls[1], ["espeak-ng", "hello; reboot"])

    def test_missing_file_is_handled(self):
        logs = []
        p = CommandPlayer("mpg123 {file}", log=logs.append, popen=lambda *a, **k: FakeProc())
        self.assertTrue(p.play(Entry("10:00", file="/nope/x.mp3")))
        self.assertIn("missing", logs[0])


if __name__ == "__main__":
    unittest.main()
