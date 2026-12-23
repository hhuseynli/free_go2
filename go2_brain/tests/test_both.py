"""One picture out of two cameras (both.py)."""
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock

import cv2
import numpy as np

import both
import dock


def cam(age=0.0, top=None):
    top = np.full((480, 640, 3), 90, np.uint8) if top is None else top
    return SimpleNamespace(W=640, H=480, fx=615., fy=615., cx=320., cy=240., latest=lambda: (top, None, time.time() - age))


def sensors():
    s = dock.DockSensors.__new__(dock.DockSensors)
    s.lock = threading.Lock()
    s.raw, s.raw_n = np.full((1080, 1920, 3), 100, np.uint8), 1
    return s


class BothTest(unittest.TestCase):
    def test_a_point_is_in_the_same_place_in_both(self):
        b = both.Both((1920, 1080), (640, 480), 615., 615., 320., 240.)
        ray = np.array([0., -np.sin(np.radians(23.5)), np.cos(np.radians(23.5))])     # in the strip both cameras see
        import dock_vision as dv
        y = ray[1] / ray[2]
        front = np.zeros((1080, 1920, 3), np.uint8)
        cv2.circle(front, (960, int(540 + y * (1 + dv.LENS_K1 * y * y) * dv.LENS_F)), 14, (255, 255, 255), -1)
        q = ray.dot(both._rot(both.UP, both.SIDE, both.ROLL))
        top = np.zeros((480, 640, 3), np.uint8)
        cv2.circle(top, (int(q[0] / q[2] * 615 + 320), int(q[1] / q[2] * 615 + 240)), 7, (255, 255, 255), -1)

        def middle(maps, img):
            m = cv2.moments(cv2.remap(img, maps[0], maps[1], cv2.INTER_LINEAR)[..., 0])
            return np.array([m["m10"], m["m01"]]) / m["m00"]
        self.assertLess(np.abs(middle(b.front, front) - middle(b.top, top)).max(), 2.5)

    def test_picture(self):
        s, c = sensors(), cam()
        img = cv2.imdecode(np.frombuffer(both.BothStream(s, c).latest()[0], np.uint8), 1)
        self.assertEqual(img.shape, (both.H, both.W, 3))
        self.assertGreater(img[560, 224].min(), 80)                                    # legs
        self.assertGreater(img[160, 224].min(), 70)                                    # face

    def test_an_old_or_missing_upper_picture_is_left_out(self):
        for c in (cam(age=5), SimpleNamespace(W=640, H=480, fx=615., fy=615., cx=320., cy=240., latest=lambda: (None, None, 0.))):
            img = cv2.imdecode(np.frombuffer(both.BothStream(sensors(), c).latest()[0], np.uint8), 1)
            self.assertLess(img[160, 224].max(), 40)
            self.assertGreater(img[560, 224].min(), 80)

    def test_the_camera_rests_when_nobody_watches(self):
        s = sensors()
        g = both.BothStream(s, cam()).frames()
        self.assertTrue(next(g).startswith(b"\xff\xd8"))
        self.assertEqual(s.raw_viewers, 1)
        g.close()
        self.assertEqual(s.raw_viewers, 0)

    def test_two_phones_cost_one_picture(self):
        s = both.BothStream(sensors(), cam())
        s.latest()
        s.both.picture = Mock(side_effect=AssertionError)
        self.assertEqual(s.latest()[1], 1)


if __name__ == "__main__":
    unittest.main()
