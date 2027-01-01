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
        with wave.open(os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "sounds", "hi_pat_1.wav")) as w:
            self.assertEqual((w.getframerate(), w.getnchannels(), w.getsampwidth()), (16000, 1, 2))
            self.assertGreaterEqual(greet.Greet.LOOK_S, w.getnframes() / 16000 + 1.0)      # his speaker starts about 0.9 s late

    def test_new_greetings_and_card_sentences_fit_too(self):
        import glob
        import os
        import wave
        d = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "sounds")
        for f in glob.glob(d + "/hi_*.wav") + glob.glob(d + "/card_*.wav"):
            with wave.open(f) as w:
                self.assertGreaterEqual(greet.Greet.LOOK_S, w.getnframes() / w.getframerate() + 1.0, f)


class PatTest(unittest.TestCase):
    def card_at(self, pat, paw):
        g = greet.Greet(0., "near", want_card=True)
        for i in range(400):
            g.paw = paw
            _, _, event = g.step(i * .1, (0., 1.2))
            if event == "hi":
                g.pat, said = pat, i * .1
            if event == "card":
                return i * .1 - said

    def test_he_waits_for_a_hand_before_the_card(self):
        for paw in (False, True):
            self.assertAlmostEqual(self.card_at(True, paw) - self.card_at(False, paw), greet.Greet.PAT_S, delta=.11)
            self.assertLess(self.card_at(True, paw), 16.)


class PassedByTest(Base):
    def test_the_log_says_why_somebody_gets_no_greeting(self):
        ctl, _ = self.world()
        said = []
        ctl.log = said.append
        ctl.spot.last = 100.
        near, robotless = [(0., 1.8, 0)], []
        for t in (110., 112., 113.5, 114., 130.):
            ctl._passed_by(near, [True], t)
        self.assertEqual(said, ["Somebody 1.8 m away, not greeted: greeted a few minutes ago"])       # once a minute
        ctl._passed_by(robotless, [], 131.)
        ctl._passed_by(near, [None], 180.)
        ctl._passed_by(near, [None], 182.)
        self.assertEqual(len(said), 1)                                   # just came: he may still greet
        ctl._passed_by([(1.4, 1.8, 0)], [False], 190.)
        self.assertIn("side", said[-1])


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
        for p in (far, both, (math.radians(70), 1., 0)):
            self.assertIsNone(s.look(0., [p]) or s.look(5., [p]))
        for p in ((math.radians(50), 1., 0), (math.radians(-55), 3., 0)):       # beside his way: he turns to them
            s = greet.Spot()
            s.look(0., [p])
            self.assertEqual(s.look(.9, [p]), "near")


def like(a, b):
    return float(a == b)


class MetTest(unittest.TestCase):
    def test_spot_with_people_told_apart(self):
        near = (0., 1.5, 0)

        def first(known, secs=100.):
            s, t = greet.Spot(), 0.
            s.met(0.)
            while t < secs:
                t = round(t + .1, 1)
                if s.look(t, [near] * len(known), known):
                    return t
        self.assertIsNone(first([True]))
        self.assertLess(first([False]), 20.)
        self.assertGreater(first([False]), greet.Spot.NEW_S)
        self.assertGreater(first([None]), greet.Spot.AGAIN_S)              # cannot tell: as before
        self.assertLess(first([True, False]), 20.)                       # somebody new beside somebody he has met
        s = greet.Spot()
        s.met(0.)
        self.assertIsNone(s.look(20., [(0., 1.5, 1)], [True]))
        self.assertEqual(s.look(20.8, [(0., 1.5, 1)], [True]), "hand")   # a raised hand always counts

    def test_remembers_by_colours_for_a_while(self):
        m = greet.Met(like)
        m.greeted(0., [(0., 1.5, "red", "top")], (0., 1.5))
        self.assertIsNone(m.look(100., [(.4, 2., "blue", "top")])[0])
        self.assertIsNotNone(m.look(greet.Met.KEEP_S - 1., [(.4, 2., "red", "top")])[0])
        self.assertIsNone(m.look(greet.Met.KEEP_S + 1., [(.4, 2., "red", "top")])[0])
        self.assertEqual(m.people, [])                                  # nothing is kept longer

    def test_the_same_person_from_behind_or_in_the_other_camera(self):
        m = greet.Met(like)
        m.greeted(0., [(0., 1.5, "red", "top"), (.05, 1.6, "dark red", "front")], (0., 1.5))
        self.assertEqual(len(m.people), 1)
        self.assertIsNotNone(m.look(.2, [(.05, 1.5, "back", "top")])[0])       # turned round where he stood
        self.assertIsNotNone(m.look(60., [(-.5, 2., "back", "top")])[0])       # and is known like that from now on
        self.assertIsNotNone(m.look(61., [(.5, 2., "dark red", "front")])[0])
        self.assertIsNone(m.look(70., [(.5, 2., "green", "top")])[0])          # nobody stood there a moment ago

    def test_two_people_side_by_side_are_two(self):
        m = greet.Met(like)
        m.greeted(0., [(0., 1.5, "red", "top")], (0., 1.5))
        a, b = m.look(.2, [(.1, 1.5, "blue", "top"), (0., 1.5, "red", "top")])
        self.assertIsNone(a)
        self.assertIsNotNone(b)
        a, b = m.look(.4, [(0., 1.5, "red", "top"), (.1, 1.5, "red", "top")])  # the same shirt
        self.assertEqual([a is None, b is None].count(True), 1)

    def test_place_need_not_be_exactly_the_same(self):
        m = greet.Met(like)
        m.greeted(0., [(0., 1.5, "red", "top")], (0., 1.5))
        m.look(2., [(0., 1.5, "red", "top"), (.4, 1.5, "blue", "top"), (-.4, 1.5, None, "top")])
        self.assertEqual([m.knows(a, d) for a, d in ((.03, 1.7), (.4, 1.5), (-.4, 1.5), (.03, 3.), (1., 1.5))], [True, False, None, None, None])

    def test_who_stands_beside_is_greeted_after_a_minute(self):
        m = greet.Met(like)
        m.greeted(0., [(0., 1.5, "red", "top"), (.5, 1.8, "blue", "top"), (.5, 4.5, "far", "top")], (0., 1.5))
        self.assertEqual([p is not None for p in m.look(30., [(0., 1.5, "red", "top"), (.5, 1.8, "blue", "top"), (.3, 3., "far", "top")])], [True, True, False])
        self.assertIsNone(m.look(61., [(.5, 1.8, "blue", "top")])[0])

    def test_real_histograms(self):
        from perception import hist_sim, torso_hist
        rnd = np.random.RandomState(0)

        def shirt(bgr, light=1.):
            im = np.ones((400, 200, 3)) * bgr * light * np.linspace(.75, 1.1, 200)[None, :, None] + rnd.normal(0, 6, (400, 200, 3))
            return torso_hist(np.clip(im, 0, 255).astype(np.uint8), (0, 0, 200, 400))
        m = greet.Met(hist_sim)
        m.greeted(0., [(0., 1.5, shirt((40, 40, 190)), "top")], (0., 1.5))
        self.assertTrue(m.look(60., [(.4, 2., shirt((40, 40, 190), .8), "top")])[0] is not None)
        self.assertTrue(m.look(70., [(.4, 2., shirt((180, 90, 40)), "top")])[0] is None)


RED, BLUE, GREEN = (40, 40, 190), (180, 90, 40), (60, 170, 50)


class CameraPathTest(Base):
    """Pictures -> camera_worker -> wander: somebody greeted already is recognised. No numbers made by hand in between."""
    TOP, FRONT = {"mid": (260, 100, 380, 470), "side": (30, 100, 150, 470)}, {"mid": (880, 100, 1040, 700), "side": (300, 100, 460, 700)}

    def picture(self, people, cams="both", kind=None, depth=1.7, lidar=2.3):
        """people: [(place, colour of the clothes)] -> what the cameras tell wander.py about them."""
        import types
        from tests import test_sight
        pts = np.array([[lidar, y] for y in np.linspace(-.3, 1.5, 40)])         # the LiDAR and the depth camera do not measure the same
        at = [q for q, _ in people]
        w = test_sight.worker([self.TOP[q] for q in at] if cams != "front" else [], [self.FRONT[q] for q in at] if cams != "top" else [], pts)
        w.cam.depth_at_box = lambda d, b: depth
        if kind is not None:
            w.log, w.kinds = Mock(), Mock()
            w.kinds.mark.return_value, w.kinds.is_robot.return_value = (0., None), False
            w.kinds.judge.side_effect = lambda now, pose, q: [kind] * len(q)

        def paint(shape, boxes):
            img = np.random.RandomState(0).randint(0, 12, shape).astype(np.uint8)
            for q, colour in people:
                x1, y1, x2, y2 = boxes[q]
                img[y1:y2, x1:x2] += np.array(colour, np.uint8)
            return img
        front, t = paint((1080, 1920, 3), self.FRONT), time.time()
        w.front = types.SimpleNamespace(want=lambda: None, latest=lambda: (front, t))
        w._process(paint((480, 640, 3), self.TOP), np.zeros((480, 640), np.float32), t, False)
        return w.snap

    def wait(self, ctl, t, secs, **kw):
        """He looks at such pictures for a while -> after how many seconds he would greet, or None."""
        for k in range(int(secs * 5)):
            if ctl._spot(self.picture(**kw), t + k * .2) == "near":
                return k * .2
        return None

    def greeted(self, **kw):
        ctl, _ = self.world((0., 0., 0.))
        snap = self.picture(**kw)
        self.assertEqual(len(snap["persons"]), len(kw["people"]))                # one person in two cameras is one
        self.assertIsNotNone(ctl.met.greeted(0., snap["wears"], ctl._guest(snap)))
        ctl.spot.met(0.)
        return ctl

    def test_already_greeted_is_recognised_and_somebody_new_too(self):
        for kind in (None, "person"):                                     # without and with telling robots apart
            ctl = self.greeted(people=[("mid", RED)], kind=kind)
            for cams in ("both", "top", "front"):
                for place in ("mid", "side"):
                    self.assertIsNone(self.wait(ctl, 100., 3., people=[(place, RED)], cams=cams, kind=kind), (cams, place, kind))
                    ctl.spot.near_t = ctl.spot.new_t = None
            self.assertLess(self.wait(ctl, 200., 4., people=[("mid", BLUE)], kind=kind), 2.)
            ctl.spot.met(200.)
            self.assertGreater(self.wait(ctl, 201., 20., people=[("side", GREEN)], kind=kind), 13.)      # sooner than a minute: only when he knows it is somebody else

    def test_somebody_new_beside_somebody_greeted(self):
        ctl = self.greeted(people=[("mid", RED)])
        self.assertIsNotNone(self.wait(ctl, 100., 3., people=[("mid", RED), ("side", BLUE)]))
        ctl.spot.near_t = ctl.spot.new_t = None
        self.assertIsNone(self.wait(ctl, 120., 3., people=[("side", RED)]))

    def test_every_person_has_colours_at_the_same_place(self):
        for cams, n in (("both", 2), ("top", 1), ("front", 1)):
            s = self.picture(people=[("mid", RED), ("side", BLUE)], cams=cams)
            self.assertEqual(len(s["persons"]), 2)
            for q in s["persons"]:
                self.assertEqual(sum(w[:2] == q[:2] and w[2] is not None for w in s["wears"]), n, cams)

    def test_a_robot_is_not_remembered_as_a_person(self):
        s = self.picture(people=[("mid", RED)], kind="robot")
        self.assertEqual((len(s["persons"]), s["wears"], s["guests"]), (1, [], []))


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

    def visitor(self, colours, prepare=None):
        """A stranger who stays in front of him wherever he looks; colours: what he wears now, a list with one entry."""
        def more(ctl):
            seen = ctl.cam.latest

            def latest():
                snap, age = seen()
                a, d, up = snap["persons"][0]
                if ctl.greet is not None:
                    a, d = 0., 1.8
                near = (a, d)
                return dict(snap, near=near, persons=[near + (up,)], wears=[near + (colours[0], "top")]), age
            ctl.cam.latest = latest
            ctl._like = like
            ctl.met.like = ctl.cards.like = like
            if prepare is not None:
                prepare(ctl)
        ctl, r = self.meet(0, prepare=more)
        meets, begun = ctl._meets, [self.clock.t]

        def count(*a):
            got = meets(*a)
            if got:
                begun.append(self.clock.t)
            return got
        ctl._meets = count
        return ctl, begun

    def test_the_same_stranger_is_greeted_once_somebody_new_soon(self):
        colours = ["red"]
        ctl, begun = self.visitor(colours)
        self.go(ctl, 100)
        self.assertEqual(len(begun), 1)
        colours[0] = None                                                # a moment without a person, then somebody else
        ctl.met.people[0]["at"].clear()
        colours[0] = "blue"
        t = self.clock.t
        self.go(ctl, 20, lambda: len(begun) > 1)
        self.assertLess(begun[-1] - t, 3.)
        self.go(ctl, 30, lambda: ctl.state != "GREET")
        t = self.clock.t
        for p in ctl.met.people:
            p["at"].clear()
        colours[0] = "green"
        self.go(ctl, 40, lambda: len(begun) > 2)
        self.assertTrue(greet.Spot.NEW_S - 1. < begun[-1] - t < greet.Spot.NEW_S + 4., begun[-1] - t)

    def test_without_colours_as_before(self):
        ctl, begun = self.visitor([None], prepare=lambda ctl: setattr(ctl.met, "GONE_S", 0.))
        self.go(ctl, 100, lambda: len(begun) > 1)
        self.assertGreater(begun[1] - begun[0], greet.Spot.AGAIN_S)

    def test_who_waves_or_calls_is_greeted_again(self):
        ctl, begun = self.visitor(["red"])
        self.go(ctl, 90)
        self.assertEqual(len(begun), 1)
        ctl.met.forget((0., 1.8))
        self.go(ctl, 5, lambda: len(begun) > 1)
        self.assertEqual(len(begun), 2)

    def test_somebody_he_knows_keeps_his_own_time(self):
        def knows(ctl):
            ctl.faces = Mock()
            ctl.faces.book.people = {"Leyla": {"call": ""}}
            ctl.faces.answer.return_value = ("known", "Leyla")
        ctl, begun = self.visitor(["red"], prepare=knows)
        self.go(ctl, 30, lambda: ctl.state != "GREET")
        t = ctl.greeted["Leyla"]
        self.assertAlmostEqual(ctl.met.people[0]["until"], t + greet.Greet.RECENT_S)
        ctl.greeted["Leyla"] = t = t - 520.                               # some minutes later
        ctl.met.people[0]["until"] -= 520.
        self.go(ctl, 100, lambda: len(begun) > 1)
        self.assertTrue(0. <= begun[1] - t - greet.Greet.RECENT_S < 5., begun[1] - t)

    def card(self, names, phases, result="success", taken=True, takes=2.):
        """A dispenser that needs its time: phases before the result comes, then the outcome."""
        def slow(ctl):
            ctl.audio.status.return_value = {"names": names, "playing": False}
            ctl.audio.play.side_effect = lambda n: self.heard.append((self.clock.t, n)) or True
            t = [None]
            ctl.disp.give_card.side_effect = lambda tag: t.__setitem__(0, self.clock.t) or True

            def status():
                if t[0] is None:
                    return {"phase": "idle"}
                k = int((self.clock.t - t[0]) / takes)
                if k >= len(phases):
                    t[0] = None
                    self.end = self.clock.t
                    ctl.disp.on_done(dict(result=result, taken=taken))
                    return {"phase": "idle"}
                return {"phase": phases[k]}
            ctl.disp.status.side_effect = status
        self.heard = []
        ctl, r = self.meet(1, prepare=slow)
        self.go(ctl, 60, lambda: ctl.state != "GREET")
        return ctl

    def test_he_speaks_when_the_card_is_out(self):
        bank = ["hi_1", "happy_1", "sorry_1", "card_1"]
        self.card(bank, ["dispensing", "waiting_take"], takes=1.)
        self.assertEqual([n for _, n in self.heard], ["hi_1", "card_1", "happy_1"])
        t = dict((n, t) for t, n in self.heard)
        self.assertAlmostEqual(t["card_1"], self.end - 1., delta=.3)             # when it is out, not before
        self.assertGreaterEqual(t["happy_1"] - t["card_1"], greet.Greet.LOOK_S - .01)      # the card was taken quickly: the sentence is not cut
        self.card(bank, ["dispensing", "waiting_take"], taken=False, takes=10.)
        self.assertEqual([n for _, n in self.heard], ["hi_1", "card_1", "sorry_1"])

    def test_silent_when_it_failed_or_without_the_sound(self):
        self.card(["hi_1", "happy_1", "sorry_1", "card_1"], ["dispensing"], "empty", None)
        self.assertEqual([n for _, n in self.heard], ["hi_1", "sorry_1"])
        self.card(["hi_1", "happy_1", "bark_1"], ["dispensing", "waiting_take"], takes=1.)
        self.assertEqual([n for _, n in self.heard], ["hi_1", "happy_1"])
        self.assertLess(self.heard[-1][0] - self.end, 2.)                        # as before: only the 1.5 s of the introduction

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
