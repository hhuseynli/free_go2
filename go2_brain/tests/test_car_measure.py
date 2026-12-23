"""The measuring tool on made-up points. No robot."""
import unittest

import numpy as np

import car_measure
import gridnav


def frames(car):
    """Neo at 0,0 looking along x. car: list of (distance from the LiDAR, height) that return points."""
    g, out = np.random.default_rng(1), []
    for _ in range(40):
        fl = np.column_stack([g.uniform(.4, 4.5, 3000), g.uniform(-2, 2, 3000), g.normal(0, .01, 3000)])
        body = [np.column_stack([np.full(60, d + gridnav.LIDAR_X), g.uniform(-.8, .8, 60), np.full(60, h)]) for d, h in car]
        out.append((np.concatenate([fl] + body).astype(np.float32), (0., 0., 0., "lidar")))
    return out


class MeasureTest(unittest.TestCase):
    def test_a_car_that_returns_nothing(self):
        t = car_measure.text(car_measure.analyse(frames([])))
        self.assertIn("does NOT protect", t)

    def test_a_car_seen_only_at_the_bumper(self):
        r = car_measure.analyse(frames([(1.5, .4), (1.52, .5)]))
        self.assertAlmostEqual(r["bands"][3]["near"], 1.5, 1)
        self.assertIn("blocked from 1.5 m", car_measure.text(r))


if __name__ == "__main__":
    unittest.main()
