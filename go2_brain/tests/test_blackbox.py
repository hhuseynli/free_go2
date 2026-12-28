import gzip
import json
import os
import sys
import tempfile
import time
import unittest
from unittest import mock

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
import blackbox  # noqa: E402
import walls  # noqa: E402


class ClockInThePast(unittest.TestCase):
    """After a power cut the Jetson starts with an old time: the names made from it exist already (2026-12-28)."""

    def test_the_recorder_starts_a_new_file(self):
        with tempfile.TemporaryDirectory() as d, mock.patch("time.strftime", return_value="run_20261226_012103.jsonl.gz"):
            cut = os.path.join(d, "run_20261226_012103.jsonl.gz")
            with open(cut, "wb") as f:
                f.write(gzip.compress(b'{"t": 1}\n' * 500)[:-12])          # what a power cut leaves
            before = open(cut, "rb").read()
            box = blackbox.BlackBox(d)
            self.assertEqual(os.path.basename(box.path), "run_20261226_012103_2.jsonl.gz")
            for i in range(100):
                box.put({"i": i})
            got, end = b"", time.time() + 5
            while time.time() < end and got.count(b"\n") < 100:
                time.sleep(.05)
                try:
                    with gzip.open(box.path) as f:
                        got = b"".join(iter(lambda: f.read1(4096), b""))
                except (OSError, EOFError):
                    with open(box.path, "rb") as f:
                        import zlib
                        got = zlib.decompressobj(31).decompress(f.read())
            self.assertEqual(json.loads(got.splitlines()[0])["i"], 0)
            self.assertEqual(open(cut, "rb").read(), before)

    def test_names_go_on_counting(self):
        with tempfile.TemporaryDirectory() as d:
            p = os.path.join(d, "old_1_walls.json")
            for want in ("old_1_walls.json", "old_1_walls_2.json", "old_1_walls_3.json"):
                q = blackbox.unused(p)
                self.assertEqual(os.path.basename(q), want)
                open(q, "w").close()

    def test_an_archived_wall_file_is_not_overwritten(self):
        with tempfile.TemporaryDirectory() as d, mock.patch("walls.time.strftime", return_value="old_1_walls.json"):
            for name, text in (("old_1_walls.json", "first"), ("walls.json", "second")):
                with open(os.path.join(d, name), "w") as f:
                    f.write(text)
            w = walls.Walls(os.path.join(d, "walls.json"))
            w.fresh = True
            w.save()
            self.assertEqual(open(os.path.join(d, "old_1_walls.json")).read(), "first")
            self.assertEqual(open(os.path.join(d, "old_1_walls_2.json")).read(), "second")


if __name__ == "__main__":
    unittest.main()
