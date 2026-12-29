"""Moods, idle habits, party mode. No network, no robot."""
import random
import unittest
from unittest.mock import MagicMock, Mock, patch

import numpy as np

import moods
import wander
from tests.test_neo import Base


class MoodTest(unittest.TestCase):
    def test_moods(self):
        m = moods.Mood()
        self.assertEqual(m.update(0., 80, False), "calm")
        self.assertEqual(m.update(0., 35, False), "sleepy")
        self.assertEqual(m.update(1., 36, False), "sleepy")                  # no flicker at the limit
        self.assertAlmostEqual(m.speed(.3, .8), .21)
        self.assertAlmostEqual(m.speed(.15, .8), .15)
        self.assertEqual(m.update(2., 30, True), "calm")
        m.met(3.)
        self.assertEqual(m.update(4., 80, False), "curious")
        m.card_taken(5.)
        self.assertEqual(m.update(6., 80, False), "excited")
        self.assertEqual(m.speed(.8, .8), .8)
        self.assertEqual(m.update(70., None, None), "calm")

    def test_idle_waits_until_it_is_alone(self):
        i = moods.Idle(0., random.Random(1))
        self.assertIsNone(i.pick(200., True, "calm"))
        self.assertIsNone(i.pick(205., False, "calm"))
        self.assertIn(i.pick(209., False, "sleepy"), ("sit", "stretch"))
        self.assertIsNone(i.pick(210., False, "calm"))


class SentencesTest(Base):
    def hear(self, names, clock="14:00", n=60, kind="hi"):
        ctl, r = self.world((0., 0., 0.))
        ctl.audio.status.return_value = {"names": names, "playing": False}
        ctl.work.clock = lambda t=None: __import__("work").minutes(clock)
        for _ in range(n):
            ctl._bark(kind)
        return [c[0][0] for c in ctl.audio.play.call_args_list]

    def test_never_the_same_greeting_twice_in_a_row(self):
        said = self.hear(["bark_1", "hi_pat_1", "hi_2", "hi_3"])
        self.assertEqual(set(said), {"hi_pat_1", "hi_2", "hi_3"})
        self.assertTrue(all(a != b for a, b in zip(said, said[1:])))
        self.assertEqual(set(self.hear(["bark_1", "hi_pat_1", "hello_x"])), {"hi_pat_1"})          # only the one of today

    def test_by_the_time_of_the_day(self):
        bank = ["bark_1", "hi_pat_1", "hi_morning_1", "hi_evening_1"]
        for clock, extra in (("04:59", set()), ("05:00", {"hi_morning_1"}), ("10:59", {"hi_morning_1"}), ("11:00", set()), ("17:59", set()),
                             ("18:00", {"hi_evening_1"}), ("23:59", {"hi_evening_1"}), ("00:00", set())):
            self.assertEqual(set(self.hear(bank, clock)), {"hi_pat_1"} | extra, clock)

    def test_it_is_the_time_where_he_works(self):
        w = __import__("work").Work(None)
        self.assertTrue(moods.in_time("hi_morning_1", w.clock(5 * 3600)))                      # 05:00 UTC: 09:00 here, 13:00 on his own clock
        self.assertFalse(moods.in_time("hi_evening_1", w.clock(11 * 3600)))                    # 15:00 here, 19:00 on his clock

    def test_no_card_sentence_no_bark(self):
        self.assertEqual(self.hear(["bark_1", "hi_pat_1"], kind="card"), [])
        self.assertEqual(set(self.hear(["bark_1", "card_1", "card_2"], kind="card")), {"card_1", "card_2"})


class ShowTest(Base):
    def start(self, **kw):
        ctl, r = self.world((0., 0., 0.))
        ctl.args.__dict__.update(kw)
        r.body = Mock(return_value=0)
        ctl.auto = True
        self.go(ctl, .5)
        ctl._room = lambda: 1.5
        return ctl, r

    def test_party(self):
        for demo in (False, True):
            ctl, r = self.start(demo_gestures=demo)
            self.assertTrue(ctl.api("/api/voice", {"text": "Neo, party time"})["ok"])
            x = r.x
            self.go(ctl, 90, lambda: ctl.state == "WANDER" and ctl.show and not ctl.show.active())
            self.assertEqual([a for a in r.actions if a != "balancestand"], ["hello", "crossstep", "crossstep_off", "heart"])
            leans = [c[0] for c in r.body.call_args_list]
            side, nod = [q[0] for q in leans if q[0] and not q[1]], [q[1] for q in leans if q[1] and not q[0]]
            for w in (side, nod):
                self.assertEqual(len(w), 16 if demo else 8)                   # none is lost on the way
                self.assertTrue(all(a == -b for a, b in zip(w, w[1:])))
            self.assertLess(leans.index((-moods.SIDE, 0., 0.)), leans.index((0., -moods.NOD, 0.)))
            self.assertLessEqual(max(abs(v) for q in leans for v in q), .5)
            self.assertEqual(ctl.state, "WANDER")
            self.assertLess(abs(r.x - x), .3)
            self.assertEqual(r.body.call_args[0], (0., 0., 0.))

    def test_party_modes_lights_and_room(self):
        for mode in ("classic", "disco", "show", "chill"):
            for room in (3., .82, .75):
                ctl, r = self.start()
                ctl.lights = Mock()
                ctl._room = lambda: room
                res = ctl.api("/api/party", {"on": True, "mode": mode})
                self.assertEqual(res["ok"], room >= .8, mode)
                if not res["ok"]:
                    self.assertIn("0.8 m", res["error"])
                    continue
                self.go(ctl, 90, lambda: not (ctl.show and ctl.show.active()))
                self.assertFalse(ctl.show.active())
                self.assertEqual([q for q in r.actions if q.startswith("dance")], [], mode)         # the Go2's own dances take no STOP
                used = [c[0][0] for c in ctl.lights.show.call_args_list]
                self.assertEqual(set(used), set(moods.MODES[mode]["colours"]))
                n = len(used)
                self.go(ctl, 5)
                self.assertEqual(len(ctl.lights.show.call_args_list), n)                # over with the party
                self.assertEqual(r.body.call_args[0], (0., 0., 0.))
        self.assertFalse(ctl.api("/api/party", {"on": True, "mode": "wild"})["ok"])

    def music(self, ctl):
        """Audio calls in their order, the bank has a tune"""
        ctl.audio.status.return_value = {"names": ["party_1", "happy_1", "bark_1"], "playing": False}
        ctl.audio.reset_mock()
        return lambda: [(c[0],) + c[1] for c in ctl.audio.method_calls if c[0] != "status"]

    def test_every_party_has_music_until_its_last_move(self):
        for mode in moods.MODES:
            ctl, r = self.start()
            said, t0 = self.music(ctl), self.clock.t
            self.assertTrue(ctl.api("/api/party", {"on": True, "mode": mode})["ok"])
            self.go(ctl, 1)
            (what, name, secs), = said()
            self.assertEqual((what, name), ("music", "party_1"), mode)
            self.go(ctl, 120, lambda: not ctl.show.active() or len(said()) > 1)
            self.assertFalse(ctl.show.active())
            self.assertGreater(secs, self.clock.t - t0, mode)                         # longer than the dance took: it can not run out
            self.assertEqual(said()[1:], [("stop",), ("play", "happy_1")], mode)

    def test_a_party_in_the_middle_of_a_party(self):
        ctl, r = self.start()
        said = self.music(ctl)
        for _ in range(2):
            self.assertTrue(ctl.api("/api/party", {"on": True, "mode": "classic"})["ok"])
            self.go(ctl, 3)
        self.assertEqual([q[0] for q in said()], ["music", "stop", "music"])

    def test_the_dance_buttons_have_music_too(self):
        for name in ("dance", "dance2"):
            for how in ("end", "stop", "remote"):
                ctl, r = self.start()
                ctl.auto, said = False, self.music(ctl)
                self.assertTrue(ctl.api("/api/action", {"name": name})["ok"])
                self.go(ctl, 10)
                self.assertEqual([q[0] for q in said()], ["music"], (name, how))
                if how == "stop":
                    ctl.api("/api/stop", {})
                elif how == "remote":
                    r.remote = True
                self.go(ctl, 1 if how != "end" else 30)
                self.assertEqual({q[0] for q in said()}, {"music", "stop"}, (name, how))
                self.assertFalse(ctl.show is not None and ctl.show.active())

    def test_stop_ends_our_own_dances_at_once(self):
        for path, body in (("/api/action", {"name": "dance"}), ("/api/action", {"name": "dance2"}), ("/api/party", {"on": True, "mode": "disco"})):
            ctl, r = self.start()
            self.assertTrue(ctl.api(path, body)["ok"])
            self.go(ctl, 5)
            self.assertNotIn("dance", " ".join(r.actions))
            ctl.api("/api/stop", {})
            self.go(ctl, .3)
            n = len(r.body.call_args_list)
            self.assertEqual(r.body.call_args[0], (0., 0., 0.))                       # he stands straight
            self.go(ctl, 10)
            self.assertEqual(len(r.body.call_args_list), n)

    def test_no_nonsense_about_leaning_in_his_own_dance(self):
        ctl, r = self.start()
        sh = moods.Show(self.clock.t, "party", [("do", "dance", 5.0)])
        sh.felt = Mock()
        ctl.show, ctl.show_gen = sh, ctl.gen
        r.state.imu_state.rpy = [3., 1.4, 0.]
        self.go(ctl, 3)
        sh.felt.assert_not_called()

    def test_the_log_says_how_far_he_leaned(self):
        """2026-12-28: it said 1 deg although he leaned: it looked only until the pose was sent."""
        ctl, r = self.start()
        ctl.log, body = Mock(), r.body
        def lean(*q):                                                                 # as the robot: a moment later he is there
            body(*q)
            r.state.imu_state.rpy = list(q)
        r.body, r.state.imu_state.rpy = lean, [0., 0., 0.]
        self.assertTrue(ctl.api("/api/gesture", {"name": "nod"})["ok"])
        self.go(ctl, 20, lambda: not ctl.show.active())
        said = [c[0][0] for c in ctl.log.call_args_list if "leaned" in c[0][0]]
        self.assertRegex(said[0], r"leaned 0/(\d\d)/0 deg, asked for 0/\1/0")

    def test_stop_ends_the_lights(self):
        ctl, r = self.start()
        ctl.lights = Mock()
        ctl._room = lambda: 3.
        ctl.api("/api/party", {"on": True, "mode": "disco"})
        self.go(ctl, 3)
        n = len(ctl.lights.show.call_args_list)
        ctl.api("/api/stop", {})
        self.go(ctl, 5)
        self.assertLessEqual(len(ctl.lights.show.call_args_list), n + 1)

    def test_gestures_are_big_enough_to_see_and_not_too_big(self):
        for name, steps in moods.GESTURES.items():
            poses = [(s[1], s[2]) for s in steps if s[0] == "body" and s != moods.LEVEL]
            if not poses:
                continue
            self.assertGreaterEqual(max(max(map(abs, p)) for p, _ in poses), .4, name)
            self.assertGreaterEqual(min(t for _, t in poses), .4, name)
            self.assertLessEqual(max(max(map(abs, p)) for p, _ in poses), .6, name)
            self.assertLessEqual(max(p[1] for p, _ in poses), .45, name)              # nose down: weight on the front legs

    def real(self, r, answers=True):
        """Like the Go2: after a stop or a walk it is in state 100 and ignores poses, and the balancing stand is not taken right after a stop."""
        r.state.error_code, r.got, r.lost, r.halts = 100, [], [], [-9.]
        act, stop = r.action, r.stop

        def action(name):
            if name == "balancestand" and answers and self.clock.t - r.halts[-1] > .3 and r.state.error_code == 100:
                r.state.error_code = 1013
            return act(name)

        def halt():
            if r.state.error_code != 1006:                        # a dance takes no stop
                r.state.error_code = 100
            r.halts.append(self.clock.t)
            return stop()

        def body(*q):
            (r.got if r.state.error_code in (1013, 1091) else r.lost).append((self.clock.t,) + q)
            if r.state.error_code == 1013:
                r.state.error_code = 1091
            return 0
        r.action, r.stop, r.body = action, halt, Mock(side_effect=body)

    def test_no_pose_is_lost(self):
        """2026-12-26: the first request for the balancing stand was lost every time, and short gestures were over before the second."""
        for name in ("nod", "shake", "wiggle", "bow", "look", "tilt"):
            ctl, r = self.start()
            self.real(r)
            for again in range(2):                                  # also right after another one
                r.got.clear()
                r.lost.clear()
                self.assertTrue(ctl.api("/api/gesture", {"name": name})["ok"])
                self.go(ctl, 20, lambda: not ctl.show.active())
                want = [s for s in moods.GESTURES[name] if s[0] == "body"]
                self.assertEqual([q[1:] for q in r.got], [s[1] for s in want], name)
                for a, b, s in zip(r.got, r.got[1:], want):
                    self.assertGreaterEqual(b[0] - a[0], s[2] - .25, name)          # and each had its full time
                self.assertLess(len(r.lost), 5)

    def test_stop_during_a_ready_move(self):
        """It went on for 14 s after STOP (2026-12-26)."""
        ctl, r = self.start()
        self.real(r)
        ctl._room = lambda: 3.
        self.assertTrue(ctl.api("/api/action", {"name": "scrape"})["ok"])
        r.state.error_code = 1006
        self.go(ctl, 2)
        ctl.api("/api/stop", {})
        n = len(r.halts)
        self.go(ctl, 5)
        self.assertGreaterEqual(len(r.halts) - n, 4)
        self.assertGreaterEqual(r.actions.count("balancestand"), 4)
        r.state.imu_state.rpy = [0., -1.2, 0.]                                      # up on two legs: only stops
        b = r.actions.count("balancestand")
        self.go(ctl, 3)
        self.assertEqual(r.actions.count("balancestand"), b)
        r.state.error_code = 100
        self.go(ctl, .3)
        self.assertIsNone(ctl.halt)
        n = len(r.halts)
        self.go(ctl, 3)
        self.assertEqual(len(r.halts), n)

    def test_he_does_not_get_into_the_balancing_stand(self):
        ctl, r = self.start()
        self.real(r, answers=False)
        ctl.api("/api/gesture", {"name": "look"})
        self.go(ctl, 20, lambda: not ctl.show.active())
        self.assertFalse(ctl.show.active())                                       # it ends all the same
        self.assertLessEqual(r.actions.count("balancestand"), 16)

    def test_with_cars_around(self):
        ctl, r = self.start()
        ctl._room = lambda: 3.
        ctl.cars.on = True
        self.assertIn("cars", ctl.api("/api/party", {"on": True, "mode": "classic"})["error"].lower())
        self.assertIn("cars", ctl.api("/api/action", {"name": "dance"})["error"])
        self.assertTrue(ctl.api("/api/gesture", {"name": "nod"})["ok"])               # his feet stay

    def test_pressed_twice(self):
        ctl, r = self.start(demo_gestures=True)
        self.assertTrue(ctl.api("/api/gesture", {"name": "sitdog"})["ok"])
        self.go(ctl, 3)
        self.assertFalse(ctl.api("/api/gesture", {"name": "sitdog"})["ok"])
        self.go(ctl, 20, lambda: not ctl.show.active())
        self.assertEqual([q for q in r.actions if q.startswith("sit")], ["sitdown", "situp"])

    def test_every_gesture_plays_ends_level_and_people_do_not_end_it(self):
        for name in moods.GESTURES:
            ctl, r = self.start()
            ctl._room = lambda: 3.
            self.assertTrue(ctl.api("/api/gesture", {"name": name})["ok"], name)
            self.assertTrue(ctl.show.asked)
            self.go(ctl, 20, lambda: not ctl.show.active())
            self.assertFalse(ctl.show.active(), name)
            self.assertEqual(r.body.call_args[0] if r.body.call_args else (0., 0., 0.), (0., 0., 0.), name)
            self.assertLessEqual(max([abs(v) for c in r.body.call_args_list for v in c[0]] or [0]), .5)
        self.assertFalse(ctl.api("/api/gesture", {"name": "fly"})["ok"])
        ctl.heat.state = "warm"
        self.assertFalse(ctl.api("/api/gesture", {"name": "nod"})["ok"])

    def test_excitement_goes_up_and_fades(self):
        m = moods.Mood()
        m.update(0., 100, False)
        self.assertAlmostEqual(m.level, .3)
        self.assertEqual(m.word(), "Calm")
        for what in ("met", "party"):
            m.excite(what)
        self.assertEqual(m.update(1., 100, False), "excited")
        self.assertLessEqual(m.level, 1.)
        self.assertEqual(m.update(400., 100, False), "calm")
        self.assertAlmostEqual(m.level, .3, delta=.02)
        self.assertEqual(m.update(401., 20, False), "sleepy")
        m.update(900., 20, False)
        self.assertLess(m.level, .1)
        self.assertEqual(m.word(), "Sleepy")

    def test_light_messages(self):
        import lights
        got = []
        self.assertEqual(lights.message("cyan", 2.4, 100), {"color": "cyan", "time": 2, "flash_cycle": 499})
        self.assertRaises(ValueError, lights.message, "black", 1)
        said, done = [], __import__("threading").Event()
        def call(api, text):
            got.append((api, json.loads(text)))
            done.set()
            return 3203
        import json
        l = lights.Lights(call, said.append)
        l.show("red", 3)
        self.assertTrue(done.wait(2))
        self.assertEqual(got[0], (1007, {"color": "red", "time": 3}))

    def test_unknown_move_is_skipped(self):
        ctl, r = self.start()
        r.action = Mock(side_effect=lambda n: -1 if n == "heart" else 0)
        t0 = self.clock.t
        ctl.api("/api/party", {"on": True})
        self.go(ctl, 60, lambda: not ctl.show.active())
        self.assertLess(self.clock.t - t0, 25)                                   # 31 s with the heart

    def cross(self, **kw):
        ctl, r = self.start(**kw)
        ctl._start_show("party", [("cross", True, 4.), ("do", "balancestand", .8), ("do", "heart", 8.)], self.clock.t)
        self.go(ctl, 1)
        self.assertEqual(r.actions, ["crossstep"])
        return ctl, r

    def test_the_cross_step_always_ends(self):
        for how in ("stop", "joy", "remote", "away", "close", "lost"):
            ctl, r = self.cross()
            if how == "stop":
                ctl.api("/api/stop", {})
            elif how == "joy":
                ctl.api("/api/joy", {"vx": .5})
            elif how == "remote":
                r.remote = True
            elif how == "away":
                ctl.cross_at = (ctl.pose[0] + .5,) + tuple(ctl.pose[1:])
            elif how == "close":
                ctl._room = lambda: .4
            else:
                ctl.cross_at = tuple(ctl.cross_at[:3]) + ("other",)
            self.go(ctl, .3)
            self.assertEqual(r.actions[:2], ["crossstep", "crossstep_off"], how)
            self.assertEqual(r.actions.count("crossstep_off"), 1, how)
            self.assertIsNone(ctl.cross_at)

    def test_refused_or_no_room_no_cross_step(self):
        ctl, r = self.start()
        r.action = Mock(side_effect=lambda n: 3203 if n == "crossstep" else 0)
        ctl.api("/api/party", {"on": True})
        self.go(ctl, 60, lambda: not ctl.show.active())
        self.assertIn("heart", [c[0][0] for c in r.action.call_args_list])       # the party goes on
        ctl, r = self.start()
        ctl._room = lambda: .7
        ctl._start_show("party", moods.party(False), self.clock.t)
        self.go(ctl, 60, lambda: not ctl.show.active())
        self.assertNotIn("crossstep", r.actions)

    def test_the_robot_ends_the_cross_step_at_every_stop(self):
        import importlib
        import sys
        names = ["unitree_sdk2py" + n for n in ("", ".core", ".core.channel", ".go2", ".go2.sport", ".go2.sport.sport_client", ".idl", ".idl.sensor_msgs",
                 ".idl.sensor_msgs.msg", ".idl.sensor_msgs.msg.dds_", ".idl.unitree_go", ".idl.unitree_go.msg", ".idl.unitree_go.msg.dds_",
                 ".idl.geometry_msgs", ".idl.geometry_msgs.msg", ".idl.geometry_msgs.msg.dds_", ".idl.std_msgs", ".idl.std_msgs.msg", ".idl.std_msgs.msg.dds_",
                 ".idl.nav_msgs", ".idl.nav_msgs.msg", ".idl.nav_msgs.msg.dds_", ".comm", ".comm.motion_switcher", ".comm.motion_switcher.motion_switcher_client")]
        with patch.dict(sys.modules, {**{n: MagicMock() for n in names}, "robot_io": None}):
            del sys.modules["robot_io"]
            robot_io = importlib.import_module("robot_io")
        io = object.__new__(robot_io.RobotIO)
        io.sport, io.lock, io._refused = Mock(), __import__("threading").Lock(), []
        for f in ("CrossStep", "StopMove"):
            getattr(io.sport, f).return_value = 0
        io.stop()
        io.sport.CrossStep.assert_not_called()
        io.action("crossstep")
        io.stop()
        io.stop()
        self.assertEqual([c[0][0] for c in io.sport.CrossStep.call_args_list], [True, False])

    def test_after_stop_he_does_not_stay_leaning(self):
        ctl, r = self.start()
        ctl.api("/api/party", {"on": True})
        self.go(ctl, 6.5)
        self.assertGreater(abs(r.body.call_args[0][0]), .4)
        ctl.api("/api/stop", {})
        self.go(ctl, .3)
        self.assertEqual(r.body.call_args[0], (0., 0., 0.))

    def test_on_the_beat(self):
        s, t, at = moods.Show(0., "party", moods.side_to_side(8)), 0., []
        while s.active() and t < 9:
            at += [t] * len(s.step(t))
            t += .1
        self.assertEqual(len(at), 8)
        self.assertTrue(all(0 <= a - k * moods.BEAT < .11 for k, a in enumerate(at)), at)

    def test_after_a_body_pose_he_walks_again(self):
        ctl, r = self.start()
        deaf, move, stop = [False], r.move, r.stop
        r.body = Mock(side_effect=lambda *q: deaf.__setitem__(0, True) or 0)          # as the real Go2: deaf until a stop
        r.stop = lambda: (deaf.__setitem__(0, False), stop())[1]
        r.move = lambda *c: stop() if deaf[0] else move(*c)
        ctl._start_show("look around", moods.HABITS["look around"], self.clock.t)
        self.go(ctl, 10, lambda: not ctl.show.active())
        x = r.odo
        self.go(ctl, 3)
        self.assertFalse(deaf[0])
        self.assertGreater(r.odo - x, .3)
        deaf[0], x = True, r.odo                                                      # deaf for a reason nobody knows
        said, log = [], ctl.log
        ctl.log = lambda m: (said.append(m), log(m))[1]
        self.go(ctl, 5)
        self.assertFalse(any("does not follow" in m for m in said))                   # a short stall is left alone (a stop of his own way is none)
        self.go(ctl, 7)
        self.assertGreater(r.odo - x, .5)

    def test_no_room_no_party(self):
        ctl, r = self.start()
        ctl._room = lambda: .5
        self.assertFalse(ctl.api("/api/party", {"on": True})["ok"])

    def test_stop_joystick_and_remote_end_it(self):
        for how, after in (("stop", "STOPPED"), ("joy", "MANUAL"), ("remote", "REMOTE")):
            ctl, r = self.start()
            ctl.api("/api/party", {"on": True})
            self.go(ctl, 1)
            self.assertEqual(ctl.state, "SHOW")
            if how == "stop":
                ctl.api("/api/stop", {})
            elif how == "joy":
                ctl.api("/api/joy", {"vx": .5})
            else:
                r.remote = True
            self.go(ctl, .2)
            self.assertEqual(ctl.state, after)
            self.go(ctl, 10)
            self.assertEqual(r.actions, ["hello"])

    def test_sits_and_gets_up_when_called(self):
        ctl, r = self.start()
        ctl._start_show("sit", moods.HABITS["sit"], self.clock.t)
        self.go(ctl, 2)
        self.assertEqual(r.actions, ["sitdown"])
        ctl.api("/api/voice", {"text": "Neo"})
        self.go(ctl, 1)
        self.assertEqual((r.actions, ctl.state), (["sitdown", "situp"], "ACTION"))
        ctl, r = self.start()                                                    # STOP: it does not get up by itself
        ctl._start_show("sit", moods.HABITS["sit"], self.clock.t)
        self.go(ctl, 2)
        ctl.api("/api/stop", {})
        self.go(ctl, 10)
        self.assertEqual(r.actions, ["sitdown"])

    def test_idle_habits_while_wandering(self):
        ctl, r = self.start(idle_habits=True, no_pauses=True)
        self.go(ctl, 240)
        self.assertTrue(r.actions or r.body.called)
        self.assertEqual(r.collisions, 0)
        ctl, r = self.start()
        self.go(ctl, 150)
        self.assertFalse(r.actions or r.body.called)                             # off by default


if __name__ == "__main__":
    unittest.main()
