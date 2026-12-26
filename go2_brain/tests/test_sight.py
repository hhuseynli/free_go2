import math
import os
import sys
import time
import types
import unittest
from unittest import mock

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import camera_worker  # noqa: E402
import faces  # noqa: E402
import greet  # noqa: E402
import sight  # noqa: E402

D = math.radians


class Cam(sight.View):
    fx = fy = 610.0
    cx, cy = 320.0, 240.0

    def __init__(self, up, roll=0.0):
        u = np.array([0.0, -math.cos(D(up)), math.sin(D(up))])
        c, s = math.cos(D(roll)), math.sin(D(roll))
        self.up = np.array([c * u[0] - s * u[1], s * u[0] + c * u[1], u[2]])

    def see(self, ahead, left, z0, z1, wide=.45, h=.45):
        """An upright board at this place -> (depth picture, box)."""
        u, f, lf = self.axes()
        v, x = np.mgrid[0:480, 0:640]
        R = np.stack([(x - self.cx) / self.fx, (v - self.cy) / self.fy, np.ones_like(x, float)], -1)
        z = ahead / np.maximum(R @ f, 1e-6)
        on = (abs(z * (R @ lf) - left) < wide / 2) & (z * (R @ u) + h > z0) & (z * (R @ u) + h < z1)
        q = np.argwhere(on)
        return np.where(on, z, 7.0).astype(np.float32), (q[:, 1].min(), q[:, 0].min(), q[:, 1].max(), q[:, 0].max())


class ViewTest(unittest.TestCase):
    def test_the_same_place_whatever_way_it_looks(self):
        for up, z0 in ((0, .1), (20, .1), (45, .1), (45, 1.4)):
            for ahead, left in ((1.0, 0.0), (1.5, .4), (2.2, -.6)):
                cam = Cam(up)
                depth, box = cam.see(ahead, left, z0, 1.75)
                self.assertAlmostEqual(cam.ahead(depth, box, (.3, .2, .7, .55), 50), ahead, delta=.03)
                self.assertAlmostEqual(ahead * math.tan(cam.bearing(box)), left, delta=.09, msg=(up, ahead, left))

    def test_a_raised_arm_does_not_put_him_at_the_wall(self):
        cam = Cam(45)
        depth, box = cam.see(1.5, 0.0, .1, 1.75)
        x1, y1, x2, y2 = box
        kp = np.zeros((17, 3)); kp[5], kp[6] = (x2 - 5, y1 + 40, .9), (x1 + 5, y1 + 40, .9)
        p = dict(kp=kp, box=np.array([x1 - 2.5 * (x2 - x1), max(0, y1 - 60), x2, y2], float))      # the arm makes the box wide
        for f in (camera_worker.place, camera_worker.person_place):
            a, d = f(cam, depth, p)
            self.assertAlmostEqual(d, 1.5, delta=.1)
            self.assertAlmostEqual(a, 0.0, delta=.05)

    def test_level_is_as_before(self):
        cam = Cam(0)
        self.assertAlmostEqual(cam.bearing((400, 100, 500, 300)), -math.atan2(450 - 320, 610))
        self.assertAlmostEqual(cam.ahead(np.full((480, 640), 2.0, np.float32), (400, 100, 500, 300), (.3, .2, .7, .55), 50), 2.0, places=5)

    def test_pitch(self):
        self.assertAlmostEqual(Cam(45).pitch_deg(), -45)


class FrontTest(unittest.TestCase):
    W, H = 1920, 1080

    def pixel(self, x, y, z):
        """Robot coordinates -> front camera pixel."""
        a, b = -y / (x - sight.FRONT_X), (sight.FRONT_H - z) / (x - sight.FRONT_X)
        k = 1 + sight.LENS_K1 * (a * a + b * b)
        return self.W / 2 + a * k * sight.LENS_F, self.H / 2 + b * k * sight.LENS_F

    def box(self, x, y, wide, tall):
        q = [self.pixel(x, y + s * wide / 2, z) for s in (1, -1) for z in (0, tall)]
        return min(p[0] for p in q), max(0, min(p[1] for p in q)), max(p[0] for p in q), min(self.H, max(p[1] for p in q))

    def test_lens(self):
        for a, b in ((0, 0), (.3, .1), (-.55, .2)):
            u, v = self.pixel(1 + sight.FRONT_X, -a, sight.FRONT_H - b)
            self.assertAlmostEqual(sight.front_ray(u, v, self.W, self.H)[0], a, places=2)
        self.assertTrue(math.isfinite(sight.front_ray(1920, 1080, self.W, self.H)[0]))

    def test_the_lidar_tells_how_far(self):
        wall = np.array([[5.0, y] for y in np.linspace(-3, 3, 60)])
        chair = np.array([[2.3, .3 + q] for q in (-.2, -.18, .18, .2, 0.0)])
        a, d, w = sight.front_place(self.box(2.3, .3, .5, .8), self.W, self.H, np.vstack([wall, chair]))
        self.assertAlmostEqual(d, 2.0, delta=.05)
        self.assertAlmostEqual(d * math.tan(a), .3, delta=.05)
        self.assertAlmostEqual(w, .5, delta=.06)

    def test_not_what_stands_in_front_or_behind(self):
        near = np.array([[1.2, q] for q in np.linspace(-.1, .1, 6)])
        wall = np.array([[5.0, y] for y in np.linspace(-3, 3, 60)])
        box = self.box(3.3, 0.0, .5, 1.2)
        self.assertAlmostEqual(sight.front_place(box, self.W, self.H, np.vstack([near, wall]))[1], 3.0, delta=.25)      # no points of its own: from where it stands on the floor
        self.assertIsNone(sight.front_place((900, 200, 1000, self.H), self.W, self.H, None)[1])                          # feet out of the picture, no LiDAR: not known

    def test_nose_up(self):
        t = D(10)
        v = self.H / 2 + sight.LENS_F * math.tan(math.atan(sight.FRONT_H / 2.0) + t) * .98
        self.assertAlmostEqual(sight.front_place((900, 300, 1000, v), self.W, self.H, None, nose_up=t)[1], 2.0, delta=.25)

    def test_shift(self):
        a, d = sight.shift(math.atan(.5), 1.0, .10)
        self.assertAlmostEqual(d, 1.2)
        self.assertAlmostEqual(d * math.tan(a), .5)


def worker(top=(), front=(), pts=None, was=None, front_age=0.0):
    """CameraWorker without cameras. top, front: boxes of the bodies each camera finds."""
    W = camera_worker.CameraWorker
    w = W.__new__(W)
    kp = np.zeros((17, 3)); kp[:8, 2] = .9
    w.cam, w.lock, w.tracking, w.viewers, w.seek, w._reset_req = Cam(45), mock.MagicMock(), False, 0, True, False
    w.cam.points_ground = lambda d: np.zeros((0, 3), np.float32)
    w.cam.depth_at_box = lambda d, b: None
    w.watch_t, w._watched, w.det_ms, w._near_box, w.cam_x, w.front_t, w.front_people = -1e9, 0., 0., None, .3, 0., []
    w.tracker = types.SimpleNamespace(state="WAIT", msg="")
    w.scan, w.stand = lambda: pts, lambda: (0.0, sight.FRONT_H)
    w.was = was or (lambda t: None)
    t = time.time()
    w.front = types.SimpleNamespace(want=lambda: None, latest=lambda: (np.zeros((1080, 1920, 3), np.uint8), t - front_age))
    w.detector = lambda p: [dict(box=np.array(b, float), score=.9, kp=kp) for b in (front if p.shape[1] == 1920 else top)]
    w.go = lambda: w._process(np.zeros((480, 640, 3), np.uint8), np.zeros((480, 640), np.float32), t, False) or w.snap
    return w


class JoinTest(unittest.TestCase):
    def test_close_by_the_directions_differ_but_it_is_one(self):
        self.assertEqual(len(sight.merge([(D(12), .7, 0)], [(D(-8), .9, 0)])), 1)

    def test_two_in_one_line_are_two(self):
        self.assertEqual(sight.merge([(0.0, 1.0, 0)], [(D(4), 3.5, 1), (0.0, 1.1, 0)]), [(0.0, 1.0, 0), (D(4), 3.5, 1)])

    def test_two_side_by_side_are_two(self):
        self.assertEqual(len(sight.merge([(D(10), 2.0, 0)], [(D(12), 2.1, 0), (D(-6), 2.0, 0)])), 2)

    def test_each_adds_what_the_other_does_not_see(self):
        self.assertEqual(sight.merge([(0.0, None, 1)], [(D(3), 1.6, 0)]), [(0.0, 1.6, 1)])
        self.assertEqual(sight.merge([(0.0, 1.5, 0)], [(D(3), 1.6, 1)]), [(0.0, 1.5, 1)])

    def test_legs_and_body_are_one(self):
        self.assertEqual(len(sight.merge([(0.0, 1.5, 0)], [(0.0, 1.55, 0), (D(5), 1.6, 0)])), 1)
        self.assertEqual(len(sight.merge([], [(0.0, 1.55, 0), (D(20), 1.6, 0)])), 2)

    def test_from_here(self):
        a, d = sight.from_here(0.0, 2.0, (0.0, 0.0, D(20)), .3)                        # he turned left: the person is on his right now
        self.assertAlmostEqual(math.hypot(d + .3, d * math.tan(a)), 2.3, places=5)
        self.assertAlmostEqual(math.atan2(d * math.tan(a), d + .3), D(-20), places=5)
        self.assertAlmostEqual(sight.from_here(.1, None, (0.0, 0.0, D(20)), .3)[0], .1 - D(20))
        self.assertIsNone(sight.from_here(0.0, 1.0, (0.0, 0.0, D(120)), .3))
        self.assertIsNone(sight.step_between((0, 0, 0), (5, 0, 0)))                    # another map in between: that was no walk
        p = sight.points_there(np.array([[1.0, 0.0]]), (0.5, 0.0, D(90)))
        np.testing.assert_allclose(p, [[.5, 1.0]], atol=1e-9)

    def test_he_turns_and_it_is_still_one_person(self):
        """0.5 rad/s, a front picture half a second old: the person is 14 degrees further round in the picture of the depth camera."""
        t0, yaw = time.time(), lambda t: (0.0, 0.0, 0.5 * (t - T))
        T = t0 - .5
        ahead = np.array([[2.3 * math.cos(q) - 0, 2.3 * math.sin(q)] for q in np.linspace(-.1, .1, 12)])       # LiDAR at the time of the front picture
        turned = 0.5 * .5
        c, s = math.cos(-turned), math.sin(-turned)
        now = ahead @ np.array([[c, s], [-s, c]])                                                               # the LiDAR points he has now
        w = worker(front=[(880, 100, 1040, 700)], pts=now, was=yaw, front_age=.5)
        a, d, _ = w.go()["persons"][0]
        self.assertAlmostEqual(math.degrees(math.atan2(d * math.tan(a), d + .3)), -14.3, delta=2)
        w = worker(front=[(880, 100, 1040, 700)], pts=now, front_age=.5)                                        # without knowing that he turned: straight ahead, or a wrong distance
        self.assertAlmostEqual(w.go()["persons"][0][0], 0.0, delta=.02)

    def test_the_front_camera_tells_how_far(self):
        pts = np.array([[2.3, y] for y in np.linspace(-.2, .2, 9)])
        s = worker(top=[(260, 100, 380, 470)], front=[(880, 100, 1040, 700)], pts=pts).go()            # no depth in the picture that looks up
        self.assertEqual(len(s["persons"]), 1)
        self.assertAlmostEqual(s["near"][1], 2.08, delta=.05)
        self.assertAlmostEqual(s["persons"][0][1], 2.08, delta=.05)

    def test_old_front_people_are_dropped(self):
        w = worker(front=[(880, 100, 1040, 700)], front_age=.7)
        self.assertEqual(w.go()["persons"], [])

    def test_the_app_gets_every_look(self):
        """It asks less often than the pictures come: the last look of each camera stays in the snapshot."""
        w = worker(front=[(880, 100, 1040, 700)], top=[(260, 100, 380, 470)])
        a, b = w.go(), w.go()
        self.assertEqual((a["front"]["t"], len(b["front"]["list"]), len(b["seen"]["list"])), (b["front"]["t"], 1, 1))


class BothTest(unittest.TestCase):
    def test_each_person_once(self):
        top = [(0.0, 1.2, 0)]
        self.assertEqual(sight.merge(top, [(D(6), 1.4, 0), (D(30), 3.0, 1)]), [(0.0, 1.2, 0), (D(30), 3.0, 1)])

    def test_a_guest_only_the_front_camera_sees(self):
        W = camera_worker.CameraWorker
        w = W.__new__(W)
        kp = np.zeros((17, 3)); kp[:8, 2] = .9
        img = np.zeros((1080, 1920, 3), np.uint8)
        w.cam, w.lock, w.tracking, w.viewers, w.seek, w._reset_req = Cam(45), mock.MagicMock(), False, 0, True, False
        w.cam.points_ground = lambda d: np.zeros((0, 3), np.float32)
        w.cam.depth_at_box = lambda d, b: None
        w.watch_t, w._watched, w.det_ms, w._near_box, w.cam_x, w.front_t, w.front_people = -1e9, 0., 0., None, .3, 0., []
        w.tracker = types.SimpleNamespace(state="WAIT", msg="")
        w.scan, w.stand = lambda: np.array([[3.3, y] for y in np.linspace(-.2, .2, 9)]), lambda: (0.0, sight.FRONT_H)
        t = time.time()
        w.front = types.SimpleNamespace(want=lambda: None, latest=lambda: (img, t))
        w.detector = mock.Mock(side_effect=lambda p: [dict(box=np.array([880, 100, 1040, 700]), score=.9, kp=kp)] if p.shape[1] == 1920 else [])
        w._process(np.zeros((480, 640, 3), np.uint8), np.zeros((480, 640), np.float32), t, False)
        self.assertAlmostEqual(w.snap["near"][1], 3.08, delta=.05)
        self.assertEqual(len(w.snap["persons"]), 1)
        self.assertEqual(len(w.snap["front"]["list"]), 1)
        self.assertEqual([(q[:2], q[3]) for q in w.snap["wears"]], [(w.snap["persons"][0][:2], "front")])      # whose colours they are
        w._process(np.zeros((480, 640, 3), np.uint8), np.zeros((480, 640), np.float32), t, False)
        self.assertEqual(w.snap["front"]["t"], t)         # the same picture: scene.py does not count it twice
        self.assertEqual(w.detector.call_args_list[-1][0][0].shape[1], 640)
        self.assertIsNotNone(w.snap["near"])              # but the person is still there

    def test_arms_from_the_camera_that_sees_them(self):
        from tests.test_play import body
        W = camera_worker.CameraWorker
        img, t = np.zeros((1080, 1920, 3), np.uint8), time.time()
        for shoulders in (True, False):                   # the camera that looks up: a person, or only a head 3 m away
            w = W.__new__(W)
            w.cam, w.lock, w.tracking, w.viewers, w.seek, w._reset_req = Cam(45), mock.MagicMock(), False, 0, True, False
            w.cam.points_ground = lambda d: np.zeros((0, 3), np.float32)
            w.cam.depth_at_box = lambda d, b: 1.5
            w.watch_t, w._watched, w.det_ms, w._near_box, w.cam_x, w.front_t, w.front_people = -1e9, 0., 0., None, .3, 0., []
            w.tracker = types.SimpleNamespace(state="WAIT", msg="")
            w.scan, w.stand = lambda: None, lambda: (0.0, sight.FRONT_H)
            w.front = types.SimpleNamespace(want=lambda: None, latest=lambda: (img, t))
            top, front = body("up", "down"), body("down", "up", x=960.)
            if not shoulders:
                top["kp"][5:, 2] = 0
            w.detector = lambda p: [front if p.shape[1] == 1920 else top]
            w._process(np.zeros((480, 640, 3), np.uint8), np.zeros((480, 640), np.float32), t, False)
            self.assertEqual((w.snap["hands"]["left"], w.snap["hands"]["right"]), (shoulders, not shoulders))

    def test_a_face_is_a_person_a_plant_is_not(self):
        kp = np.zeros((17, 3)); kp[:3, 2] = .9
        self.assertTrue(camera_worker.is_body(dict(kp=kp)))
        kp[:] = 0; kp[[5, 6, 11], 2] = .9
        self.assertFalse(camera_worker.is_body(dict(kp=kp)))

    def test_lean(self):
        self.assertEqual(greet.lean(0.0, 1.5), greet.LOOK_UP)              # level camera: back as far as it goes, as before
        for d in (.8, 1.2, 1.8, 2.5, None):
            q = greet.lean(D(45), d)
            self.assertLess(abs(q), .2)
            if d:                                                          # the face is in the picture (42 deg high)
                self.assertLess(abs(math.atan2(1.15, d) - (D(45) - q)), D(18), d)

    def test_faces_take_turns(self):
        now = [time.time()]
        top = types.SimpleNamespace(latest=lambda: ("top", None, now[0]))
        front = types.SimpleNamespace(want=lambda: None, latest=lambda: ("front", now[0]))
        e = sight.FaceEyes(top, front)
        self.assertEqual([e.grab(), e.grab(), e.grab()], ["top", "front", None])
        now[0] += .1
        self.assertEqual({e.grab(), e.grab()}, {"top", "front"})
        self.assertIsNone(sight.FaceEyes().grab())

    def test_docking_has_the_front_camera_for_itself(self):
        cam, busy = mock.Mock(), [True]
        cam.grab.return_value = "p"
        e = sight.FrontEye(camera=cam, busy=lambda: busy[0])
        e.want()
        time.sleep(.2)
        cam.grab.assert_not_called()
        busy[0] = False
        time.sleep(.2)
        self.assertEqual(e.latest()[0], "p")


if __name__ == "__main__":
    unittest.main()
