"""Person or robot (robots.py), and what a robot gets: no greeting, no card, no face question, and the same care as a person."""
import math
import time
import unittest
from unittest import mock

import numpy as np

import robots
import wander
from tests.test_greet import GreetTest
from tests.test_play import PlayBase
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
        for mark in ((-.5, None), (None, None)):                             # nothing clear, or only legs
            self.assertIsNone(look(kinds(), 2, mark))
            self.assertEqual(look(kinds(), 3, mark), "person")               # greeted anyway after a while

    def test_doubt_never_overrules_what_he_knows(self):
        k = kinds()
        self.assertEqual(look(k, 6, (-3.0, None)), "robot")                  # long in view, but clear
        k = kinds(-2.0)
        self.assertEqual(look(k, 3, (-.5, None)), "person")
        self.assertEqual(look(k, 3, (-.5, FACE), t0=3.0), "robot")           # he sees its face later: a greeting ends then
        k = kinds()
        look(k, 2, (-.5, None))
        self.assertIsNone(k.judge(6.0, (0., 0., 0.), [(0.0, 1.5, [(-.5, None)])])[0])       # looked away: it counts from the start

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

    def test_a_raised_hand_is_a_person(self):
        k = kinds()
        look(k, 2, (-3.0, None))                                             # wrongly taken for a robot
        r = [k.judge(2 + i * .1, (0., 0., 0.), [(0.0, 1.5, [(-3.0, None)], True, None)])[0] for i in range(9)]
        self.assertEqual((r[2], r[-1]), ("robot", "person"))                  # one odd picture is no hand
        self.assertEqual(look(k, 60, (-3.0, None), t0=3.), "person")          # the arm is down again: the greeting goes on
        self.assertFalse(k.is_robot((0., 0., 0.), 0.0, 1.5))
        self.assertEqual(look(k, 60, (-3.0, None), t0=63.), "robot")

    def test_a_hand_of_somebody_not_decided_counts_at_once(self):
        k = kinds()
        self.assertEqual(k.judge(0., (0., 0., 0.), [(0.0, 1.5, [(None, None)], True, None)]), ["person"])
        self.assertEqual(k.judge(.1, (0., 0., 0.), [(0.0, 1.5, [(None, None)], False, None)]), [None])

    def test_a_wave_is_a_person(self):
        from tests.test_play import body
        import gestures
        k = kinds()
        look(k, 2, (-3.0, None))
        for i in range(30):
            t = 2 + i * .1
            r = k.judge(t, (0., 0., 0.), [(0.0, 1.5, [(-3.0, None)], False, gestures.read(body("up", swing=.45 * math.sin(2 * math.pi * 1.1 * t)), t))])
        self.assertEqual(r, ["person"])

    def test_who_calls_him_is_a_person(self):
        here = [(-.4, 2.5, [(-3.0, None)]), (.4, 1.5, [(-3.0, None)])]
        k = kinds()
        for i in range(20):
            r = k.judge(i * .1, (0., 0., 0.), here)
        self.assertEqual(r, ["robot", "robot"])
        k.name_heard(2.)
        self.assertEqual(k.judge(2.1, (0., 0., 0.), here), ["robot", "person"])      # nobody else is there: the nearest
        k = kinds()
        for i in range(20):
            r = k.judge(i * .1, (0., 0., 0.), here + [(1., 1.5, [(-.5, None)])])
        self.assertEqual(r, ["robot", "robot", None])
        k.name_heard(2.)
        self.assertEqual(k.judge(2.1, (0., 0., 0.), here + [(1., 1.5, [(-.5, None)])]), ["robot", "robot", "person"])
        self.assertEqual(k.judge(20., (0., 0., 0.), [(0., 3.5, [(None, None)])]), [None])      # long ago

    def test_a_robot_is_forgotten_after_two_minutes(self):
        k = kinds()
        look(k, 2, (-3.0, None))
        self.assertEqual(k.judge(100., (0., 0., 0.), [(0.0, 1.5, [(None, None)])]), ["robot"])
        self.assertEqual(k.judge(230., (0., 0., 0.), [(0.0, 1.5, [(None, None)])]), [None])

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

    def test_the_arms_of_the_person_not_of_the_robot_beside(self):
        """Games: a robot is the nearest, a person stands further away."""
        from tests.test_play import body
        pts = np.array([[1.3, y] for y in np.linspace(-.2, .2, 9)] + [[2.3, y] for y in np.linspace(-1.1, -.7, 9)])
        w = worker(pts=pts)
        robot, person = body("down", "down", x=960.), body("up", "down", x=1420.)
        robot["box"][3] = 1000.                                               # its feet are further down in the picture: closer
        w.detector = lambda p: [robot, person] if p.shape[1] == 1920 else []
        w.kinds = mock.Mock()
        w.kinds.mark.return_value, w.kinds.is_robot.return_value = (0.0, None), False
        w.kinds.judge.side_effect = lambda now, pose, people: ["person" if q[3] else "robot" for q in people]
        s = w.go()
        self.assertEqual((len(s["persons"]), len(s["guests"]), s["hands"]["left"]), (2, 1, True))
        self.assertLess(s["near"][1], s["guest"][1])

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


class NoGameTest(PlayBase):
    """The visitor of test_play is a robot: no game and no paw, whatever its arms do."""
    def robot(self, **kw):
        ctl, r = self.visitor(**kw)
        real, self.kind = ctl.cam.latest, "robot"

        def latest():
            s, age = real()
            if self.kind == "robot":
                s.update(guests=[], guest=None, maybe=[], only_robot=True)
            return s, age
        ctl.cam.latest = latest
        return ctl, r

    def test_it_waves(self):
        ctl, r = self.robot(dist=2.)
        self.arms = lambda t: ("left", .45 * math.sin(2 * math.pi * 1.1 * t))
        for _ in range(100):
            self.go(ctl, .1)
            self.assertNotIn(ctl.state, ("PLAY", "GREET"))
        self.assertEqual(r.actions, [])

    def test_a_visitor_goes_and_a_robot_is_left(self):
        ctl, r = self.robot()
        self.kind = "person"
        self.go(ctl, 1.)
        ctl.greet = None
        ctl.spot.met(self.clock.t)
        self.assertTrue(ctl._play_start((0., self.dist), self.clock.t))
        self.go(ctl, 2.8)
        self.kind, self.arms = "robot", "left"
        self.go(ctl, 8)
        self.assertFalse(ctl.play.active())
        self.assertEqual(ctl.play.copied, [])

    def test_no_paw_when_it_turns_out_to_be_a_robot(self):
        ctl, r = self.robot()
        ctl.play_set.on, self.kind = False, "person"
        ctl._paw_free = lambda near, obs: True
        self.go(ctl, 5, lambda: ctl.greet is not None and ctl.greet.phase == "off")
        self.assertEqual(ctl.greet.phase, "off")
        self.kind = "robot"
        self.go(ctl, 4)
        self.assertNotIn("hello", r.actions)
        self.assertNotEqual(ctl.state, "GREET")

    def test_a_robot_right_in_front_of_the_paw(self):
        """He greets a person, but the paw comes near nobody, a robot neither."""
        near = dict(near=(0., .5), guest=(.3, 1.8))
        self.assertEqual(wander.Controller._partner(near), (0., .5))
        self.assertEqual(wander.Controller._partner(dict(near=(0., 1.4), guest=(.3, 1.8))), (.3, 1.8))
        self.assertIsNone(wander.Controller._partner(dict(near=(0., .5), guest=None)))


def load_tests(loader, tests, pattern):
    s = unittest.TestSuite(loader.loadTestsFromTestCase(c) for c in (KindsTest, WorkerTest))
    s.addTests(NoGameTest(n) for n in ("test_it_waves", "test_a_visitor_goes_and_a_robot_is_left", "test_no_paw_when_it_turns_out_to_be_a_robot", "test_a_robot_right_in_front_of_the_paw"))
    s.addTests(NoGreetingTest(n) for n in ("test_a_robot_is_not_greeted", "test_no_card_when_it_turns_out_to_be_a_robot"))
    return s


if __name__ == "__main__":
    unittest.main()
