"""The map must not slide away under a robot that stands (2026-12-28: 1 m in five minutes, walls "fitting" all the time)."""
import math
import unittest

import numpy as np

import gridnav


class Grid:
    ground_z, ox, oy, version, n = 0.0, -10.0, -10.0, 1, 400


def lock():
    lk = gridnav.MapLock(Grid(), lambda m: None)
    lk.old, lk.snap_t = object(), 1e9                    # a reference is there; none of these calls gets as far as reading it
    return lk


class SlideTest(unittest.TestCase):
    def test_raw_is_the_way_back(self):
        lk = lock()
        lk.fix = (0.7, -1.3, -0.4)
        for a, b in zip(lk._raw(*lk.pose((-2.2, 0.5, 0.6))), (-2.2, 0.5, 0.6)):
            self.assertAlmostEqual(a, b)

    def test_a_correction_is_not_a_step(self):
        lk, few = lock(), np.zeros((0, 3), np.float32)
        raw = (-2.2, -1.4, 2.0)
        lk.update(few, lk.pose(raw), 1.0)
        self.assertEqual(lk.t, 1.0)
        lk.fix = (0.3, 0.1, 0.0)                         # what a correction does
        lk.update(few, lk.pose(raw), 5.0)
        self.assertEqual(lk.t, 1.0)                      # he stands: no new look
        lk.update(few, lk.pose((-2.1, -1.4, 2.0)), 9.0)
        self.assertEqual(lk.t, 9.0)                      # a real step

    def test_standing_he_cannot_slide_far(self):
        lk, got = lock(), 0.0
        for k in range(600):                             # five minutes, always the same wish
            got += lk._allowed(0.0, 0.05, 0.5 * k)[1]
        self.assertLess(got, 0.20 + 0.06 * 5 + 0.01)

    def test_real_drift_is_followed(self):
        lk, off = lock(), 0.0
        for k in range(1200):                            # ten minutes at 0.3 m/s, 2 cm of drift for every metre
            off += 0.3 * 0.5 * 0.02
            lk.way += 0.15
            off -= lk._allowed(0.5 * off, 0.0, 0.5 * k)[0]
        self.assertLess(abs(off), 0.05)

    def test_back_and_forth_is_free(self):
        lk = lock()
        for k in range(100):
            d = 0.05 if k % 2 else -0.05
            self.assertAlmostEqual(lk._allowed(d, 0.0, 0.5 * k)[0], d, places=6)


if __name__ == "__main__":
    unittest.main()
