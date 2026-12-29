"""Neo: voice commands, walking to a person, getting off the charger and going on. No network, no robot."""
import math
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import numpy as np

import neo
import wander
from camera_worker import CameraWorker
from tests.test_homing import Clock, make


class ParseTest(unittest.TestCase):
    def test_dartin_is_stretch(self):
        for t in ("Neo, dartin", "Neo, dartın", "Neo, dartıl"):
            self.assertEqual(neo.parse(t)[0], "stretch")

    def test_commands(self):
        for text, cmd in (("Neo, stretch!", "stretch"), ("Hey Neo come here please", "come"), ("neo sit down", "sit"), ("Neo, stand up", "stand"),
                          ("sit, Neo", "sit"), ("Нео, иди сюда", "come"), ("Нео, дай лапу!", "hello"), ("Neo, bura gəl", "come"),
                          ("NEO, AYAĞA DUR", "stand"), ("Neo, dur", "stop"), ("Neo, rəqs et", "dance"), ("Neo, give me a card", "card"),
                          ("Neo go home", "charge"), ("Нео, стой", "stop"), ("Neo, follow me", "follow"), ("Neo, go for a walk", "walk")):
            self.assertEqual(neo.parse(text), (cmd, True), text)

    def test_only_when_spoken_to(self):
        for text in ("come here", "please sit down", "Welcome to Neo Motors, sit down", "NeoRobots can dance", "", "we should stop by the shop"):
            self.assertEqual(neo.parse(text), (None, False), text)
        self.assertEqual(neo.parse("Neo"), (None, True))
        self.assertEqual(neo.parse("stretch", called=True), ("stretch", True))
        self.assertEqual(neo.parse("stop!"), ("stop", True))
        self.assertEqual(neo.parse("Neo, don't sit"), (None, True))

    def test_every_phrase_is_understood(self):
        for cmd, phrases in neo.PHRASES.items():
            for p in phrases:
                self.assertEqual(neo.parse("Neo " + p), (cmd, True), p)

    def test_mixed_languages_and_alphabets(self):
        """Real output of the speech-to-text for these sentences."""
        for text, cmd in (("Neo idisuda, gəl.", "come"), ("Neo kom hir, gəl bura.", "come"), ("Neokart ver.", "card"), ("Neo, bir az stretç elə.", "stretch"),
                          ("Мео, лежать!", "sit"), ("Neo qalx, vstavay.", "stand"), ("Neo dans elə.", "dance"), ("Neo, domoy get.", "charge"),
                          ("Neo day lapu, zähmet olmasa.", "hello"), ("Neo, arkamça gel.", "follow"), ("Neo Astanovis.", "stop"), ("Neodur?", "stop"),
                          ("I love you, Neil.", "heart"), ("Даян.", "stop"), ("Neo şarjol.", "charge")):
            self.assertEqual(neo.parse(text), (cmd, True), text)

    def test_people_talking_to_each_other(self):
        for text in ("Ну, сядь.", "Но подойди ко мне, пожалуйста.", "Now, sit down.", "Неохота идти домой сегодня.", "Не вставай!",
                     "Neon işıqlar çox gözəldir, gəl baxaq.", "Neo Motors-a xoş gəlmisiniz, bura gəlin.", "Neomotorsa xoş gəlmisiniz, bura gəlin.",
                     "В Neomotors новая машина, иди сюда, посмотри.", "Bura gəl, bu maşına bax."):
            self.assertEqual(neo.parse(text), (None, False), text)

    def test_several_guesses(self):
        self.assertEqual(neo.parse(["Neo Rexet", "Neo, rəqs et.", "Neil Rexet."]), ("dance", True))
        self.assertEqual(neo.parse(["Neo, sit.", "Neo, sit.", "Нео, стоп."]), ("stop", True))      # any "stop" wins
        self.assertEqual(neo.parse(["", "Hey Neo"]), (None, True))
        self.assertTrue(neo.certain("Neo, bura gəl.") and not neo.certain("Neo kom hir") and not neo.certain("bura gəl"))


class Base(unittest.TestCase):
    def setUp(self):
        self.clock = Clock()
        p = patch("time.monotonic", self.clock)
        p.start()
        self.addCleanup(p.stop)

    def world(self, start=(0., 0., 0.), battery=60):
        ctl, r = make("room", [(0., 0.), (-2., -1.), (2., -2.), (0., 1.5), (-2., .2)], start, (-3.3, .2, math.pi), battery)
        r.state = SimpleNamespace(body_height=.32, mode=0, imu_state=SimpleNamespace(rpy=[0, 0, 0]))
        r.age = lambda t: 0.
        r._cloud_t = r.lidar_pose_t = r.state_t = 0.
        ctl._dock_action = Mock()
        ctl.dock_sens = Mock()
        ctl.dock_sens.latest.return_value = ([], "")
        ctl.audio = Mock()
        ctl.audio.status.return_value = {"names": ["bark_1", "yes_1", "no_1", "sorry_1", "happy_1"]}
        return ctl, r

    def go(self, ctl, secs, until=lambda: False):
        t0 = self.clock.t
        while self.clock.t - t0 < secs and not until():
            self.clock.t += .1
            ctl.step(self.clock.t)


class ChargeCycleTest(Base):
    def on_the_pad(self, soc):
        ctl, r = self.world((-2.6, .2, math.pi), soc)
        scan, pose = r.take_clouds, r.pose                       # undocking wants the real LiDAR as the source
        r.take_clouds = lambda: [(p, q[:3] + ("lidar",)) for p, q in scan()]
        r.pose = lambda: pose()[:3] + ("lidar",)
        ctl.grid.src = ctl.pad.src = "lidar"
        ctl.lock_map.src = "lidar"
        r.lying = True
        r.charging = lambda: r.lying
        act = r.action

        def action(name):
            if name in ("recovery", "standdown"):
                r.lying = name == "standdown"
                r.state.body_height = .1 if r.lying else .32
            return act(name)
        r.action = action
        r.state.body_height = .1
        ctl.dockrun = SimpleNamespace(phase="docked", active=lambda: False, since=self.clock.t, lidar_off=False, started=0., result="")
        return ctl, r

    def test_leaves_when_charged_and_wanders_on(self):
        ctl, r = self.on_the_pad(89)
        ctl.roam = True
        self.go(ctl, 30)
        self.assertEqual(r.actions, [])                          # not yet
        r.battery = 90
        self.go(ctl, 60, lambda: ctl.auto)
        self.assertEqual(r.actions, ["recovery", "balancestand"])
        self.assertTrue(ctl.auto)
        self.assertGreater(r.x, -2.2)
        self.assertEqual(r.collisions, 0)
        self.go(ctl, 5)
        self.assertEqual(ctl.state, "WANDER")

    def test_lidar_off_while_charging_keeps_the_map(self):
        ctl, r = self.on_the_pad(60)
        ctl.roam, on, there = True, [True], r.pose
        r.pose = lambda: there() if on[0] else (7., 7., 1., "sport")          # without LiDAR: the other odometry, other numbers
        scan = r.take_clouds
        r.take_clouds = lambda: scan() if on[0] else []
        ctl._dock_action = lambda act: on.__setitem__(0, act == "lidar_on")
        walls = int(ctl.grid.occupied().sum())
        self.go(ctl, 40)
        self.assertFalse(on[0])
        self.assertGreater(int(ctl.grid.occupied().sum()), .9 * walls)
        self.assertEqual((ctl.grid.src, ctl.pose[3]), ("lidar", "lidar"))
        r.battery = 86
        self.go(ctl, 5)
        self.assertTrue(on[0])                                                # warm before it leaves
        r.battery = 90
        self.go(ctl, 60, lambda: ctl.auto)
        self.assertTrue(ctl.auto)
        self.assertGreater(r.x, -2.2)
        self.assertGreater(int(ctl.grid.occupied().sum()), .9 * walls)

    def test_stays_when_nobody_wanted_it_to_wander(self):
        ctl, r = self.on_the_pad(100)
        self.go(ctl, 60)
        self.assertEqual(r.actions, [])

    def test_stop_and_remote_while_leaving(self):
        for how in ("stop", "remote"):
            ctl, r = self.on_the_pad(95)
            ctl.roam = True
            self.go(ctl, 30, lambda: ctl.leaving)
            self.go(ctl, 1)
            if how == "stop":
                ctl.api("/api/stop", {})
            else:
                r.remote = True
            self.go(ctl, 1)
            r.remote = False
            x = r.x
            self.go(ctl, 90)
            self.assertFalse(ctl.leaving or ctl.auto)
            self.assertAlmostEqual(r.x, x, delta=.02)

    def test_waits_for_whoever_stands_behind(self):
        ctl, r = self.on_the_pad(95)
        ctl.roam = True
        i, j = ctl.grid.cell(-2.1, .2)
        ctl._start_undock("test", self.clock.t)
        with patch.object(wander.undock.Undock, "_free", return_value=(.1, .1)):
            self.go(ctl, 30)
            self.assertAlmostEqual(r.x, -2.6, delta=.02)
        self.go(ctl, 20, lambda: ctl.auto)
        self.assertTrue(ctl.auto)

    def test_goes_home_again_after_somebody_touched_the_remote(self):
        ctl, r = self.world(battery=20)
        ctl._start_dock = lambda: "waiting"
        ctl.auto = True
        self.go(ctl, 30, lambda: ctl.home is not None)
        r.remote = True
        self.go(ctl, 1)
        r.remote = False
        first = ctl.home
        self.assertFalse(first.active())
        self.go(ctl, 60, lambda: ctl.home is not first)
        self.assertTrue(ctl.home is not first and ctl.home.active())


class VoiceTest(Base):
    def test_tricks_and_answers(self):
        ctl, r = self.world()
        ctl.robot.action = Mock(return_value=0)
        self.assertTrue(ctl.api("/api/voice", {"text": "Neo, stretch"})["ok"])
        ctl.robot.action.assert_called_with("stretch")
        ctl.audio.play.assert_called_with("yes_1")
        self.clock.t += 10
        ctl._room = lambda: .7
        self.assertIn("0.8 m", str(ctl.api("/api/voice", {"text": "Neo, dance"})))      # this room is too small for a dance nobody has measured
        ctl._room = lambda: 3.
        self.assertTrue(ctl.api("/api/voice", {"text": "Neo, dance"})["ok"])
        self.assertEqual(ctl.show.name, "Gesture: Dance")                               # our own: STOP ends it
        self.assertNotIn(("dance",), [c[0] for c in ctl.robot.action.call_args_list])
        self.clock.t += 30
        del ctl._room
        ctl.view = None
        self.assertFalse(ctl.api("/api/voice", {"text": "Neo, dance"})["ok"])
        ctl.audio.play.assert_called_with("no_1")

    def test_the_map_rests_during_a_trick(self):
        """Heart stands it on its hind legs: on 2026-12-23 the odometry turned 170 deg for two seconds."""
        ctl, r = self.world()
        self.go(ctl, 3)
        ctl.api("/api/auto", {"on": True})
        r.action, r.move = Mock(return_value=0), Mock(return_value=0)
        self.assertTrue(ctl.api("/api/action", {"name": "heart"})["ok"])
        true, before, v = r.pose, ctl.pose, ctl.grid.version
        r.pose = lambda: (true()[0] + .3, true()[1], true()[2] + 3.) + tuple(true()[3:])
        self.go(ctl, 6)
        self.assertEqual((ctl.pose, ctl.grid.version), (before, v))
        r.move.assert_not_called()                                                # no walking before it is over
        r.pose = true
        self.go(ctl, 5)
        self.assertGreater(ctl.grid.version, v)
        self.assertLess(math.hypot(ctl.pose[0] - before[0], ctl.pose[1] - before[1]), .6)

    def test_name_alone_stands_still_and_listens(self):
        ctl, r = self.world()
        ctl.auto = True
        self.go(ctl, 1)
        self.assertEqual(ctl.state, "WANDER")
        ctl.api("/api/voice", {"text": "Neo"})
        self.go(ctl, 1)
        self.assertEqual(ctl.state, "WAITING")
        self.assertEqual(ctl.api("/api/voice", {"text": "stop"})["command"], "stop")
        self.assertFalse(ctl.auto or ctl.roam)
        self.go(ctl, 9)
        self.assertEqual(ctl.api("/api/voice", {"text": "sit down"})["to_me"], False)

    def come(self, person, bearing=None):
        """person: (x, y) in the room; the fake camera sees 80 deg."""
        ctl, r = self.world()
        cam = ctl.cam = Mock()
        cam.can_track.return_value = True
        cam.status.return_value = None

        def latest():
            dx, dy = person[0] - r.x, person[1] - r.y
            a = math.atan2(dy, dx) - r.yaw_
            a = math.atan2(math.sin(a), math.cos(a))
            near = (a, math.hypot(dx, dy)) if abs(a) < math.radians(27) else None
            return dict(near=near, pts=None, obs_xy=np.zeros((0, 2)), people=1, search=None, ang=None, dist=None, msg=""), 0.
        cam.latest = latest
        res = ctl.api("/api/voice", {"text": "Neo, come here", "bearing": bearing})
        self.assertTrue(res["ok"], res)
        self.go(ctl, 60, lambda: not ctl.come.active())
        return ctl, r

    def test_comes_from_the_front_and_from_behind(self):
        for person in ((2.2, .3), (-2., -1.)):
            ctl, r = self.come(person)
            self.assertEqual(ctl.come.phase, "done", ctl.come.result)
            self.assertTrue(1.0 < math.hypot(person[0] - r.x, person[1] - r.y) < 1.6)
            self.assertEqual(r.collisions, 0)
            ctl.cam.set_seek.assert_called_with(False)

    def test_writes_down_commands_only(self):
        ctl, r = self.world()
        ctl.log = Mock()
        ctl.api("/api/voice", {"text": "Neo, my phone number is a secret"})
        self.assertEqual(ctl.heard, "")
        ctl.api("/api/voice", {"text": "Neo, stretch"})
        self.assertEqual(ctl.heard, "Neo, stretch")
        self.assertNotIn("secret", str(ctl.log.call_args_list))

    def test_stop_silences_it(self):
        ctl, r = self.world()
        ctl.api("/api/stop", {})
        ctl.audio.stop.assert_called_once()

    def test_keeps_the_spot_it_is_walking_to(self):
        """A spot nearer than 0.5 m does not count: it dropped the one it had nearly reached, and circled for 60 s (7 of 497 runs, 2026-12-23)."""
        gone = []

        def route(grid, pose, spots, now, shut=()):
            free = [q for q in spots if q not in gone]
            return [pose[:2], free[0]] if free else []
        gw = Mock()
        gw.step.return_value = (.3, 0., 0.)
        c = neo.Come(0., 0.)
        c.phase, c.person = "around", (3., 0.)
        with patch("neo.homing.route", route):
            c.around(1., None, gw, None, (0., 0., 0.), 0., None)
            spot = c.path[-1]
            c.around(4., None, gw, None, (spot[0] - .4, spot[1], 0.), 0., None)      # nearly there, and time to plan again
            self.assertEqual(c.path[-1], spot)
            gone.append(spot)                                                          # now something stands there: another one
            c.around(7., None, gw, None, (spot[0] - .4, spot[1], 0.), 0., None)
            self.assertNotEqual(c.path[-1], spot)
            self.assertEqual(c.phase, "around")

    def test_the_microphone_shows_the_side(self):
        ctl, r = self.come((-2., -1.), bearing=math.atan2(-1., -2.))
        self.assertEqual(ctl.come.phase, "done")
        self.assertLess(ctl.come.turned, math.radians(190))

    def test_nobody_there(self):
        ctl, r = self.world()
        cam = ctl.cam = Mock()
        cam.can_track.return_value, cam.status.return_value = True, None
        cam.latest = lambda: (dict(near=None, pts=None, obs_xy=np.zeros((0, 2)), people=0, search=None, ang=None, dist=None, msg=""), 0.)
        ctl.api("/api/voice", {"text": "Neo come here"})
        self.go(ctl, 60, lambda: not ctl.come.active())
        self.assertEqual(ctl.come.phase, "failed")
        ctl.api("/api/voice", {"text": "Neo come here"})
        self.go(ctl, 3)
        ctl.api("/api/voice", {"text": "stop"})
        self.go(ctl, .3)
        self.assertFalse(ctl.come.active())
        self.assertEqual(ctl.state, "STOPPED")

    def test_who_calls_is_a_person(self):
        ctl, r = self.world((0., 0., 0.))
        ctl.cam = Mock()
        ctl.voice("it is raining")
        ctl.voice("Neo", called=True)                              # the button in the app: whoever holds the phone may be anywhere
        ctl.cam.kinds.name_heard.assert_not_called()
        ctl.voice("Neo")
        ctl.cam.kinds.name_heard.assert_called_once()

    def test_camera_stays_with_one_person(self):
        w = CameraWorker.__new__(CameraWorker)
        w._near_box = None
        a, b = dict(box=(0, 0, 100, 200)), dict(box=(300, 0, 420, 230))
        self.assertIs(w._nearest([a, b]), b)
        self.assertIs(w._nearest([dict(box=(0, 0, 200, 400)), b]), b)
        self.assertIsNone(w._nearest([]))


if __name__ == "__main__":
    unittest.main()
