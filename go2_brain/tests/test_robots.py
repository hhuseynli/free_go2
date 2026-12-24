"""Person or robot (robots.py), and what a robot gets: no greeting, no card, no face question, and the same care as a person."""
import math
import time
import unittest
from unittest import mock

import numpy as np

import robots
from tests.test_greet import GreetTest
from tests.test_sight import worker

FACE = np.zeros((112, 112, 3), np.uint8)
TOP, FRONT = (260, 100, 380, 470), (880, 100, 1040, 700)


def kinds(face=None, broken=False):
    """Kinds whose face numbers are given: the "face" picture holds its score."""
    embed = mock.Mock(side_effect=RuntimeError("no model") if broken else lambda f: np.zeros(128))
    k = robots.Kinds(lambda *a: None, embed)
    k.face_score = lambda v: face
    return k


def settle(k):
    t = time.time()
    while k.job is not None and time.time() - t < 3:
        time.sleep(.002)


def look(k, secs, mark, a=0.0, d=1.5, pose=(0., 0., 0.), t0=0.0):
    out = None
    for i in range(int(secs / .1)):
        out = k.judge(t0 + i * .1, pose, [(a, d, [mark])])[0]
        settle(k)
    return out


class KindsTest(unittest.TestCase):
    def test_person_and_robot_by_the_face(self):
        self.assertEqual(look(kinds(2.0), 1.5, (.5, FACE)), "person")
        self.assertEqual(look(kinds(-2.0), 1.5, (-.5, FACE)), "robot")

    def test_one_look_is_not_enough(self):
        self.assertIsNone(look(kinds(2.0), .3, (.5, FACE)))

    def test_no_face_to_see(self):
        self.assertEqual(look(kinds(), 2, (-3.0, None)), "robot")
        self.assertEqual(look(kinds(), 2, (1.0, None)), "person")            # from behind, or with a mask: still greeted
        self.assertIsNone(look(kinds(), 5, (-.5, None)))
        self.assertIsNone(look(kinds(), 5, (None, None)))                    # only legs

    def test_a_robot_by_its_colour_with_the_face_of_a_person(self):
        k = kinds(3.0)
        self.assertEqual(look(k, 1, (-2.0, None)), "robot")
        self.assertEqual(look(k, 3, (-1.0, FACE), t0=1.0), "person")

    def test_without_the_face_model_everybody_is_greeted_as_before(self):
        k = kinds(broken=True)
        self.assertEqual(look(k, 1, (-.5, FACE)), "person")
        self.assertEqual(look(k, 1, (-3.0, FACE), d=3.0), "robot")

    def test_it_stays_a_robot_when_he_turns_or_comes_back(self):
        k = kinds(-2.0)
        look(k, 2, (-1.0, FACE), d=2.0)
        yaw = math.radians(20)                                               # the robot stands 2.3 m ahead of the middle of Neo
        a = math.atan2(-2.3 * math.sin(yaw), 2.3 * math.cos(yaw) - .3)
        d = 2.3 * math.cos(yaw) - .3
        self.assertEqual(k.judge(60.0, (0., 0., yaw), [(a, d, [(None, None)])]), ["robot"])
        self.assertTrue(k.is_robot((0., 0., 0.), 0.0, 2.0))
        self.assertFalse(k.is_robot((0., 0., 0.), 0.0, 3.5))

    def test_a_person_beside_a_robot(self):
        k = kinds()
        for i in range(20):
            r = k.judge(i * .1, (0., 0., 0.), [(-.3, 1.5, [(-3.0, None)]), (.3, 1.5, [(2.0, None)])])
        self.assertEqual(r, ["robot", "person"])

    def test_another_map(self):
        k = kinds()
        look(k, 2, (-3.0, None))
        self.assertEqual(k.judge(2.1, (9., 0., 0.), [(0.0, 1.5, [(None, None)])]), [None])

    def test_nobody_is_kept_and_no_face_either(self):
        k = kinds(2.0)
        look(k, 2, (.5, FACE))
        self.assertIsNone(k.job)
        k.judge(60.0, (0., 0., 0.), [])
        self.assertEqual(k.all, [])

    def test_the_real_numbers(self):
        k = robots.Kinds(lambda *a: None, mock.Mock())
        self.assertEqual((len(k.w["picture"]), len(k.w["face"])), (18, 130))
        kp = np.zeros((17, 3)); kp[:7] = [[100, 60, .9], [108, 52, .9], [92, 52, .9], [116, 56, .8], [84, 56, .8], [140, 120, .9], [60, 120, .9]]
        s, face = k.mark(np.full((300, 200, 3), 200, np.uint8), dict(kp=kp))
        self.assertTrue(math.isfinite(s))
        self.assertEqual(face.shape, (112, 112, 3))
        self.assertEqual(k.mark(np.zeros((300, 200, 3), np.uint8), dict(kp=np.zeros((17, 3)))), (None, None))


class WorkerTest(unittest.TestCase):
    def see(self, kind, **kw):
        plain, w = worker(**kw).go(), worker(**kw)
        w.kinds = mock.Mock()
        w.kinds.mark.return_value, w.kinds.is_robot.return_value = (0.0, None), kind == "robot"
        w.kinds.judge.side_effect = lambda now, pose, people: [kind] * len(people)
        w._keep_face = mock.Mock()
        return plain, w.go(), w

    def test_he_is_as_careful_with_a_robot_as_with_a_person(self):
        pts = np.array([[2.3, y] for y in np.linspace(-.2, .2, 9)])
        for kind in ("robot", None, "person"):
            for kw in (dict(top=[TOP]), dict(front=[FRONT]), dict(top=[TOP], front=[FRONT])):
                a, b, w = self.see(kind, pts=pts, **kw)
                for k in ("near", "persons", "people", "ang", "dist", "search", "n_obs", "state"):
                    self.assertEqual(a[k], b[k], (kind, k))

    def test_only_people_are_guests(self):
        pts = np.array([[2.3, y] for y in np.linspace(-.2, .2, 9)])
        _, s, w = self.see("robot", top=[TOP], front=[FRONT], pts=pts)
        self.assertEqual((s["guests"], s["guest"], s["maybe"], s["only_robot"]), ([], None, [], True))
        self.assertEqual((s["seen"]["list"][0][-1], s["front"]["list"][0][-1]), (True, True))
        self.assertEqual([c[0][1] for c in w._keep_face.call_args_list], [[], []])           # its face is nobody's
        _, s, w = self.see("person", top=[TOP], front=[FRONT], pts=pts)
        self.assertEqual((s["guests"], s["guest"], s["only_robot"]), (s["persons"], s["near"], False))
        self.assertEqual(s["seen"]["list"][0][-1], False)
        _, s, w = self.see(None, top=[TOP], front=[FRONT], pts=pts)
        self.assertEqual((s["guests"], s["guest"], s["maybe"]), ([], s["near"], s["persons"]))

    def test_an_error_in_it_changes_nothing(self):
        w = worker(top=[TOP])
        w.log, w.kinds = mock.Mock(), mock.Mock()
        w.kinds.mark.return_value, w.kinds.judge.side_effect = (0.0, None), ValueError()
        s = w.go()
        self.assertEqual((s["guests"], w.kinds), (s["persons"], None))
        self.assertEqual(len(s["persons"]), 1)


class NoGreetingTest(GreetTest):
    """Only the new cases run here: load_tests below."""
    def robot_after(self, secs):
        """The world of GreetTest, where he finds out after so many seconds of greeting that it is a robot."""
        def prepare(ctl):
            real, t0 = ctl.cam.latest, []

            def latest():
                s, age = real()
                if ctl.greet is not None and not t0:
                    t0.append(self.clock.t)
                robot = secs is None or t0 and self.clock.t - t0[0] >= secs
                s.update(guests=[] if robot else s["persons"], guest=None if robot else s["near"], maybe=[] if robot else s["persons"], only_robot=bool(robot))
                return s, age
            ctl.cam.latest = latest
        return prepare

    def test_a_robot_is_not_greeted(self):
        with self.assertRaises(AssertionError):                               # meet() waits for a greeting that never comes
            self.meet(1, prepare=self.robot_after(None))

    def test_no_card_when_it_turns_out_to_be_a_robot(self):
        ctl, r = self.meet(1, prepare=self.robot_after(.2))
        self.go(ctl, 20, lambda: ctl.state != "GREET")
        self.assertNotEqual(ctl.state, "GREET")
        ctl.disp.give_card.assert_not_called()


def load_tests(loader, tests, pattern):
    s = unittest.TestSuite(loader.loadTestsFromTestCase(c) for c in (KindsTest, WorkerTest))
    s.addTests(NoGreetingTest(n) for n in ("test_a_robot_is_not_greeted", "test_no_card_when_it_turns_out_to_be_a_robot"))
    return s


if __name__ == "__main__":
    unittest.main()
