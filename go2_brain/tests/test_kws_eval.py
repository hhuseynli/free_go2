import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import kws_eval as ke  # noqa: E402


def takes(*rows):
    return [ke.Take(s, e, p) for s, e, p in rows]


class KeywordsTest(unittest.TestCase):
    def test_stop_is_easiest(self):
        sb, st = ke.KEYWORDS["robot stop"]
        for p, (b, t) in ke.KEYWORDS.items():
            if p != "robot stop":
                self.assertGreater(sb, b)
                self.assertLess(st, t)

    def test_line_format(self):
        lines = ke.keyword_lines({"robot stop": (2.0, 0.2)})
        self.assertEqual(lines, ["ROBOT STOP :2.0 #0.20"])


class ParseTest(unittest.TestCase):
    def test_parse_truth_and_hits(self):
        t = ke.parse_truth(["# header\n", "1.0\t2.5\tRobot, Stop!\n", "\n"])
        self.assertEqual(t[0].phrase, "robot stop")
        h = ke.parse_hits(["5.0\trobot sit\n", "1.2\tROBOT STOP\n"])
        self.assertEqual(h, [(1.2, "robot stop"), (5.0, "robot sit")])

    def test_bad_lines(self):
        with self.assertRaises(ValueError):
            ke.parse_truth(["1.0\trobot stop\n"])
        with self.assertRaises(ValueError):
            ke.parse_truth(["3\t1\trobot stop\n"])
        with self.assertRaises(ValueError):
            ke.parse_hits(["no tab here\n"])


class ScoreTest(unittest.TestCase):
    def test_detect_duplicate_and_false_accept(self):
        tk = takes((10, 11, "robot stop"), (20, 21.5, "robot sit"))
        hits = [(10.6, "robot stop"), (10.9, "robot stop"),   # detect + duplicate
                (21.8, "robot sit"),                         # inside tolerance
                (300, "robot follow me"),                    # false accept
                (400, "hello there")]                        # unknown
        rep = ke.score(tk, hits, hours=0.5)
        stop, sit, follow = (rep.per_phrase[p] for p in ("robot stop", "robot sit", "robot follow me"))
        self.assertEqual((stop.detected, stop.duplicates, stop.recall), (1, 1, 1.0))
        self.assertEqual(sit.detected, 1)
        self.assertEqual(follow.false_accepts, 1)
        self.assertEqual(rep.unknown_hits, 1)
        self.assertAlmostEqual(rep.other_fa_per_hour, 2.0)

    def test_wrong_phrase_inside_take_is_false_accept(self):
        rep = ke.score(takes((10, 11, "robot stop")), [(10.5, "robot sit")], hours=1)
        self.assertEqual(rep.per_phrase["robot stop"].detected, 0)
        self.assertEqual(rep.per_phrase["robot sit"].false_accepts, 1)

    def test_hit_outside_tolerance(self):
        rep = ke.score(takes((10, 11, "robot sit")), [(13.0, "robot sit")], hours=1, tolerance=1.0)
        self.assertEqual(rep.per_phrase["robot sit"].false_accepts, 1)

    def test_hours_default_from_last_timestamp(self):
        rep = ke.score(takes((0, 1, "robot stop")), [(1800, "robot sit")])
        self.assertAlmostEqual(rep.hours, 0.5)


class GateTest(unittest.TestCase):
    def test_pass(self):
        rep = ke.score(takes((1, 2, "robot stop")), [(1.5, "robot stop")], hours=1)
        self.assertEqual(ke.gate(rep), [])

    def test_missed_stop_fails(self):
        tk = takes(*[(i * 10, i * 10 + 1, "robot stop") for i in range(10)])
        hits = [(i * 10 + 0.5, "robot stop") for i in range(9)]
        fails = ke.gate(ke.score(tk, hits, hours=1))
        self.assertTrue(any("stop recall" in f for f in fails))

    def test_false_stop_does_not_count_against_gate(self):
        tk = takes((1, 2, "robot stop"))
        hits = [(1.5, "robot stop")] + [(100 + i, "robot stop") for i in range(5)]
        self.assertEqual(ke.gate(ke.score(tk, hits, hours=1)), [])

    def test_too_many_false_accepts_fails(self):
        tk = takes((1, 2, "robot stop"))
        hits = [(1.5, "robot stop"), (100, "robot sit"), (200, "robot say hello")]
        fails = ke.gate(ke.score(tk, hits, hours=1))
        self.assertTrue(any("false accepts" in f for f in fails))

    def test_no_stop_takes_fails(self):
        self.assertTrue(ke.gate(ke.score([], [], hours=1)))


class MainTest(unittest.TestCase):
    def test_score_cli(self):
        with tempfile.TemporaryDirectory() as d:
            truth, hits = os.path.join(d, "said.tsv"), os.path.join(d, "heard.tsv")
            with open(truth, "w") as f:
                f.write("1\t2\trobot stop\n5\t6\trobot sit\n")
            with open(hits, "w") as f:
                f.write("1.5\trobot stop\n5.5\trobot sit\n")
            self.assertEqual(ke.main(["score", "--truth", truth, "--hits", hits, "--hours", "1"]), 0)
            self.assertEqual(ke.main(["score", "--truth", truth, "--hits", os.path.join(d, "missing.tsv")]), 2)
        self.assertEqual(ke.main(["keywords"]), 0)


if __name__ == "__main__":
    unittest.main()
