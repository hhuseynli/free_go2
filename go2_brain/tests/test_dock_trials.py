import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import dock_trials as dt  # noqa: E402


class DockTrialsTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.csv = os.path.join(self.tmp.name, "logs", "t.csv")

    def tearDown(self):
        self.tmp.cleanup()

    def add(self, **kw):
        trials = dt.load(self.csv)
        kw.setdefault("start", "2m straight")
        kw.setdefault("attempts", 1)
        t = dt.Trial(trial=dt.next_trial_number(trials), **kw)
        dt.append(self.csv, t)
        return t

    def test_roundtrip(self):
        self.add(result="charging", seconds=40.5, note="ok")
        self.add(result="failed", attempts=3, reason="TIMEOUT_DETECT")
        rows = dt.load(self.csv)
        self.assertEqual([r.trial for r in rows], [1, 2])
        self.assertEqual(rows[0].seconds, 40.5)
        self.assertIsNone(rows[1].seconds)
        self.assertEqual(rows[1].reason, "TIMEOUT_DETECT")

    def test_success_rules(self):
        self.assertTrue(dt.Trial(1, "a", 1, "charging", seconds=90).success())
        self.assertFalse(dt.Trial(1, "a", 1, "charging", seconds=91).success())
        self.assertFalse(dt.Trial(1, "a", 1, "charging", seconds=30, dry_run=True).success())
        self.assertFalse(dt.Trial(1, "a", 1, "failed", reason="x").success())

    def test_validation(self):
        with self.assertRaises(ValueError):
            dt.validate(dt.Trial(1, "a", 1, "charging"))  # no seconds
        with self.assertRaises(ValueError):
            dt.validate(dt.Trial(1, "a", 2, "failed"))  # no reason
        with self.assertRaises(ValueError):
            dt.validate(dt.Trial(1, "a", 4, "charging", seconds=10))  # too many attempts
        with self.assertRaises(ValueError):
            dt.validate(dt.Trial(1, "a", 1, "maybe", seconds=10))

    def test_target_met(self):
        for _ in range(9):
            self.add(result="charging", seconds=50)
        self.add(result="failed", attempts=3, reason="TIMEOUT_CONNECT_POWER")
        s = dt.summarize(dt.load(self.csv))
        self.assertEqual(s["last10_successes"], 9)
        self.assertTrue(s["target_met"])
        self.assertEqual(s["failure_reasons"], {"TIMEOUT_CONNECT_POWER": 1})

    def test_target_needs_ten_live(self):
        for _ in range(9):
            self.add(result="charging", seconds=50)
        self.add(result="charging", seconds=50, dry_run=True)
        s = dt.summarize(dt.load(self.csv))
        self.assertEqual(s["dry_run_trials"], 1)
        self.assertFalse(s["target_met"])

    def test_last_ten_window(self):
        for _ in range(3):
            self.add(result="failed", attempts=3, reason="TIMEOUT_DETECT")
        for _ in range(10):
            self.add(result="charging", seconds=30)
        s = dt.summarize(dt.load(self.csv))
        self.assertTrue(s["target_met"])
        self.assertEqual(s["successes"], 10)

    def test_slow_counts_as_failure(self):
        self.add(result="charging", seconds=120)
        s = dt.summarize(dt.load(self.csv))
        self.assertEqual(s["successes"], 0)
        self.assertIn("slow (>90s)", "".join(s["failure_reasons"]))

    def test_median(self):
        for sec in (30, 50, 40, 60):
            self.add(result="charging", seconds=sec)
        self.assertEqual(dt.summarize(dt.load(self.csv))["median_seconds"], 45)

    def test_cli_add_uses_plan_and_rejects_bad(self):
        self.assertEqual(dt.main(["--csv", self.csv, "add", "--attempts", "1", "--seconds", "33", "--result", "charging"]), 0)
        self.assertEqual(dt.load(self.csv)[0].start, dt.PLAN[0])
        self.assertEqual(dt.main(["--csv", self.csv, "add", "--attempts", "1", "--result", "failed"]), 2)
        self.assertEqual(len(dt.load(self.csv)), 1)
        self.assertEqual(dt.main(["--csv", self.csv, "summary"]), 0)
        self.assertEqual(dt.main(["--csv", self.csv, "plan"]), 0)


if __name__ == "__main__":
    unittest.main()
