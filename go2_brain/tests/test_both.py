"""One picture out of two cameras (both.py)."""
import math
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
    def scene(self, b, near=0.):
        """A room with a pattern, as both cameras see it. near: px the upper picture is off, because things are close."""
        import dock_vision as dv
        yy, xx = np.mgrid[0:b.shape[1], 0:b.shape[0]]
        rnd = np.random.RandomState(3)
        world = cv2.resize(rnd.randint(60, 200, (38, 28, 3)).astype(np.uint8), (b.shape[0], b.shape[1]), interpolation=cv2.INTER_CUBIC)
        bins = np.radians(np.arange(-60, 60, .1))
        inv = np.stack([np.interp(bins, r, np.arange(b.shape[0])) for r in b.az]).astype(np.float32)

        def look(ray):                                              # direction -> picture point
            e = np.arctan2(-ray[..., 1], np.hypot(ray[..., 0], ray[..., 2]))
            v = np.interp(e, b.el[::-1], np.arange(b.shape[1])[::-1])
            a = (np.degrees(np.arctan2(ray[..., 0], ray[..., 2])) + 60) * 10
            return cv2.remap(inv, a.astype(np.float32), v.astype(np.float32), cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE), v
        y, x = np.mgrid[0:1080, 0:1920]
        x, y = (x - 960) / dv.LENS_F, (y - 540) / dv.LENS_F
        u, w = x, y
        for _ in range(12):
            k = 1 + dv.LENS_K1 * (u * u + w * w)
            u, w = x / k, y / k
        p, q = look(np.stack([u, w, np.ones_like(u)], -1))
        front = cv2.remap(world, p.astype(np.float32), q.astype(np.float32), cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        y, x = np.mgrid[0:480, 0:640]
        ray = np.stack([(x - 320) / 615., (y - 240) / 615., np.ones(x.shape)], -1).dot(both._rot(both.UP, both.SIDE, both.ROLL).T)
        p, q = look(ray)
        top = cv2.remap(world, (p + near * both.SLOPE).astype(np.float32), (q + near).astype(np.float32), cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)
        return world, front, top

    def test_both_go_on_in_each_other_near_and_far(self):
        for near in (0., -12., -26.):
            b = both.Both((1920, 1080), (640, 480), 615., 615., 320., 240.)
            world, front, top = self.scene(b, near)
            top = (top * .7).astype(np.uint8)                                   # and the upper one is darker
            for _ in range(24):
                img = b.picture(front, top)
            self.assertLess(abs(b.shift[1] + near * -1.), 3., (near, b.shift))
            strip = slice(b.r0 - 10, b.r1 - 5)
            self.assertLess(np.abs(img[strip].astype(float) - world[strip]).mean(), 9., near)

    def test_no_corner_stays_empty(self):
        b = both.Both((1920, 1080), (640, 480), 615., 615., 320., 240.)
        self.assertLess((~(b.low | b.high)).mean(), .001)

    def test_the_sides_stay_in_the_picture(self):
        b = both.Both((1920, 1080), (640, 480), 615., 615., 320., 240.)
        wide = np.degrees(b.az[:, -1] - b.az[:, 0])
        self.assertGreater(wide[(np.degrees(b.el) < 5)].min(), 80)              # down where he walks
        self.assertGreater(wide.min(), 50)
        self.assertGreater(np.diff(b.az, axis=1).min(), 0)                      # nothing is mirrored

    def test_wide_for_a_phone_held_sideways(self):
        for near in (0., -12.):
            b = both.Both((1920, 1080), (640, 480), 615., 615., 320., 240., both.WIDE)
            self.assertLess((~(b.low | b.high)).mean(), .002)
            self.assertGreater(np.diff(b.az, axis=1).min(), 0)
            world, front, top = self.scene(b, near)
            for _ in range(24):
                img = b.picture(front, top)
            self.assertEqual(img.shape, (480, 576, 3))
            self.assertLess(np.abs(img[b.r0 - 10:b.r1 - 5].astype(float) - world[b.r0 - 10:b.r1 - 5]).mean(), 10., near)
        self.assertEqual(len(b.layout["left"]), 60)

    def test_names(self):
        man, robot = dict(id=1, x=2.3, y=0., name="Vusal"), dict(id=2, x=1.3, y=1., robot=True)
        chair = dict(k="chair", x=0., y=2.3, a=0., l=.5, w=.5)
        see = lambda yaw, **k: both.names((0., 0., yaw), [man, robot], [chair, dict(chair, k="object")], **k)  # noqa: E731
        self.assertEqual([q[:3] for q in see(0.)], [["person", "Vusal", 0.], ["robot", None, -45.]])      # to the left: minus
        self.assertAlmostEqual(see(0.)[0][3], math.degrees(math.atan(1.37 / 2)), 1)
        self.assertEqual([q[0] for q in see(math.pi / 2)][-1], "chair")
        self.assertNotIn("chair", [q[0] for q in see(math.pi / 2, free=lambda a: [1.])])               # a wall in between
        self.assertEqual(see(math.pi), [])

    def test_a_plain_wall_moves_nothing(self):
        b = both.Both((1920, 1080), (640, 480), 615., 615., 320., 240.)
        for _ in range(6):
            img = b.picture(np.full((1080, 1920, 3), 120, np.uint8), np.full((480, 640, 3), 90, np.uint8))
        self.assertEqual(list(b.shift), list(both.FAR))
        self.assertLess(np.ptp(img), 6)

    def test_dark_pictures(self):
        b = both.Both((1920, 1080), (640, 480), 615., 615., 320., 240.)
        for _ in range(6):
            self.assertLess(b.picture(np.zeros((1080, 1920, 3), np.uint8), np.zeros((480, 640, 3), np.uint8)).max(), 30)

    def test_picture(self):
        s, c = sensors(), cam()
        img = cv2.imdecode(np.frombuffer(both.BothStream(s, c).latest()[0], np.uint8), 1)
        self.assertEqual(img.shape, (608, 448, 3))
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
