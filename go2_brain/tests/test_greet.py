"""Meeting people while wandering. No network, no robot."""
import math
import time
import unittest
from unittest.mock import Mock

import numpy as np

import greet
from tests.test_neo import Base


class GreetingIsNotCutTest(unittest.TestCase):
    def test_the_next_sound_waits_for_the_end_of_the_sentence(self):
        import os
        import wave
        with wave.open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "sounds", "hi_neo.wav")) as w:
            self.assertEqual((w.getframerate(), w.getnchannels(), w.getsampwidth()), (16000, 1, 2))
            self.assertGreaterEqual(greet.Greet.LOOK_S, w.getnframes() / 16000 + 1.0)      # his speaker starts about 0.9 s late


class SpotTest(unittest.TestCase):
    def test_when_it_greets(self):
        s = greet.Spot()
        near, far, hand, both = (0., 1.5, 0), (0., 3.5, 0), (0., 3.5, 1), (0., 3.5, 2)
        self.assertIsNone(s.look(0., [near]))
        self.assertEqual(s.look(.9, [near]), "near")
        s.met(1.)
        self.assertIsNone(s.look(5., [near]) or s.look(9., [near]))
        self.assertIsNone(s.look(12., [hand]))
        self.assertEqual(s.look(12.8, [hand]), "hand")            # a hand counts sooner than just standing there
        s = greet.Spot()
        for p in (far, both, (math.radians(50), 1., 0)):
            self.assertIsNone(s.look(0., [p]) or s.look(5., [p]))


class GreetTest(Base):
    def meet(self, up, result="success", taken=True, prepare=None):
        ctl, r = self.world((0., 0., 0.))
        ctl.args.greet = ctl.auto = True
        r.body = Mock(return_value=0)
        ctl.disp = Mock()
        ctl.disp.status.return_value = None

        def give(tag):
            ctl.disp.on_done(dict(result=result, taken=taken))
            return True
        ctl.disp.give_card.side_effect = give
        cam = ctl.cam = Mock()
        cam.status.return_value = None
        person = []

        def latest():
            if ctl.greet is None:                       # walks along in front until it is noticed, then stands still
                person[:] = [r.x + 1.8 * math.cos(r.yaw_ + .45), r.y + 1.8 * math.sin(r.yaw_ + .45)]
            a = math.atan2(person[1] - r.y, person[0] - r.x) - r.yaw_
            q = (a, 1.8)
            return dict(near=q, persons=[q + (up,)], pts=None, obs_xy=np.zeros((0, 2)), people=1, search=None, ang=None, dist=None, msg=""), 0.
        cam.latest = latest
        if prepare is not None:
            prepare(ctl)
        self.go(ctl, 10, lambda: ctl.state == "GREET")
        self.assertEqual(ctl.state, "GREET")
        return ctl, r

    def sounds(self, ctl):
        return [c[0][0] for c in ctl.audio.play.call_args_list]

    def test_no_waiting_for_a_dispenser_that_is_gone(self):
        for secs, asked in ((60., 0), (3., 1)):                       # its Wi-Fi drops for a few seconds now and then: worth a try
            def away(ctl):
                ctl.args.card_for_new = True
                ctl.disp.status.return_value = {"online": False, "gone": time.time() - secs, "device": {}, "failed": 0, "last": None}
            ctl, r = self.meet(0, prepare=away)
            self.go(ctl, 20, lambda: ctl.state != "GREET")
            self.assertEqual(ctl.disp.give_card.call_count, asked)
            self.assertNotEqual(ctl.state, "GREET")

    def test_greets_and_wanders_on(self):
        ctl, r = self.meet(0)
        self.go(ctl, 20, lambda: ctl.state != "GREET")
        ctl.disp.give_card.assert_not_called()
        self.assertEqual(self.sounds(ctl), ["bark_1", "happy_1"])
        self.assertIn((0., greet.LOOK_UP, 0.), [c[0] for c in r.body.call_args_list])
        self.assertEqual(r.body.call_args[0], (0., 0., 0.))
        self.go(ctl, 5)
        self.assertEqual(ctl.state, "WANDER")

    def test_stands_still_to_be_stroked_but_not_forever(self):
        for dist, lo, hi in ((.8, 7.5, 9.), (1.8, .5, 2.)):
            g, t = greet.Greet(0., "near"), 0.
            while g.phase != "level":
                t += .1
                g.step(t, (0., dist))
            t0 = t
            while g.active():
                t += .1
                self.assertEqual(g.step(t, (0., dist))[0], "stop")
            self.assertTrue(lo < t - t0 < hi, (dist, t - t0))

    def test_card_for_a_raised_hand(self):
        ctl, r = self.meet(1)
        self.go(ctl, 20, lambda: ctl.state != "GREET")
        ctl.disp.give_card.assert_called_once()
        self.assertIn("happy_1", self.sounds(ctl))

    def actions(self, r):
        return [c[0][0] for c in r.action.call_args_list if c[0][0] == "hello"]

    def paw(self, prepare=None, code=0, room=2., front=2.):
        def more(ctl):
            ctl.robot.action, ctl._room = Mock(return_value=code), lambda: room
            free = ctl._paw_free                                            # which way he wanders first is chance, and so is what stands in front of him then
            ctl._paw_free = lambda near, obs: free(near, Mock(has_lidar=obs.has_lidar, clear=lambda a: front))
            if prepare is not None:
                prepare(ctl)
        ctl, r = self.meet(0, prepare=more)
        return ctl, r

    def test_he_lifts_his_paw_while_he_says_hello(self):
        ctl, r = self.paw()
        self.go(ctl, 10, lambda: self.actions(r))
        self.assertEqual(self.actions(r), ["hello"])
        self.assertEqual(r.body.call_args[0], (0., 0., 0.))                 # level before he lifts it
        n, x = r.body.call_count, r.odo
        self.go(ctl, 4.5)
        self.assertEqual(r.body.call_count, n)
        self.assertAlmostEqual(r.odo, x, places=2)                # nothing disturbs the wave
        self.go(ctl, 30, lambda: ctl.state != "GREET")
        self.assertNotEqual(ctl.state, "GREET")
        self.assertEqual(self.actions(r), ["hello"])                        # once

    def test_paw_is_decided_right_before_he_lifts_it(self):
        def run(paw):
            g, t, ev = greet.Greet(0., "near"), 0., []
            while g.phase in ("turn", "off") and t < 5.:
                g.paw = paw(t)
                ev.append(g.step(t, (0., 1.2))[2])
                t = round(t + .1, 1)
            return [e for e in ev if e], g.phase, t
        self.assertEqual(run(lambda t: t != 0.)[0], ["hi", "paw"])                    # one bad look when he begins
        self.assertEqual(run(lambda t: t not in (.5, .6))[0], ["hi", "paw"])          # and at the end
        self.assertEqual(run(lambda t: t < .5)[0], ["hi"])                           # somebody came close meanwhile
        ev, phase, t = run(lambda t: round(t * 10) % 2 == 0)                         # never clear twice in a row
        self.assertEqual((ev, phase), (["hi"], "look"))
        self.assertLess(t, 1.5)

    def test_no_paw_when_it_is_not_safe(self):
        def warm(ctl):
            ctl.heat.state, ctl.heat.update = "warm", lambda *a: None
        for kw in (dict(prepare=warm), dict(room=.3), dict(front=.4)):
            ctl, r = self.paw(**kw)
            self.go(ctl, 30, lambda: ctl.state != "GREET")
            self.assertEqual(self.actions(r), [])
            self.assertTrue(self.sounds(ctl))                               # he greets all the same
        ctl, r = self.paw()
        obs = Mock(has_lidar=True, clear=lambda a: 3.)
        del ctl._paw_free                                                   # the real one
        self.assertTrue(ctl._paw_free((0., 1.2), obs))
        self.assertFalse(ctl._paw_free((0., .5), obs))                      # somebody right in front of the paw
        obs.clear = lambda a: .4
        self.assertFalse(ctl._paw_free(None, obs))

    def test_refused_wave_and_stop(self):
        ctl, r = self.paw(code=3203)
        self.go(ctl, 10, lambda: self.actions(r))
        t = self.clock.t
        self.go(ctl, 30, lambda: ctl.state != "GREET")
        self.assertLess(self.clock.t - t, 12.)                              # goes on without it
        ctl, r = self.paw()
        self.go(ctl, 10, lambda: ctl.greet is not None and ctl.greet.phase == "off")
        ctl.api("/api/stop", {})
        self.go(ctl, 10)
        self.assertEqual(self.actions(r), [])

    def test_no_card_left(self):
        ctl, r = self.meet(1, "empty", None)
        self.go(ctl, 20, lambda: ctl.state != "GREET")
        self.assertEqual(self.sounds(ctl)[-1], "sorry_1")

    def test_stop_and_remote_end_it(self):
        for how in ("stop", "remote"):
            ctl, r = self.meet(0)
            self.go(ctl, 12, lambda: ctl.body_on)                        # after the wave, up to the face
            self.assertTrue(ctl.body_on)
            n = r.body.call_count
            if how == "stop":
                ctl.api("/api/stop", {})
            else:
                r.remote = True
            self.go(ctl, 3)
            self.assertFalse(ctl.greet.active())
            self.assertEqual(r.body.call_count, n + (how == "stop"))        # nothing is sent while the remote is in use
            self.assertEqual(ctl.state, "STOPPED" if how == "stop" else "REMOTE")

    def test_off_by_default(self):
        ctl, r = self.meet(0)
        ctl.greet, ctl.args.greet, ctl.spot = None, False, greet.Spot()
        self.go(ctl, 10)
        self.assertIsNone(ctl.greet)


if __name__ == "__main__":
    unittest.main()
