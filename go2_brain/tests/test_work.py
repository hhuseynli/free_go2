"""Working hours, manual and automatic. No network, no robot."""
import os
import tempfile
from types import SimpleNamespace
from unittest.mock import Mock

import work
from tests.test_neo import Base

DAY = 1798070400                       # 2026-12-24 00:00 UTC


def at(hhmm, day=0, tz=240):
    return DAY + 86400 * day + (work.minutes(hhmm) - tz) * 60


class HoursTest(Base):
    def new(self, **kw):
        w = work.Work(os.path.join(tempfile.mkdtemp(), "work.json"))
        w.change(kw)
        return w

    def test_default_and_file(self):
        w = self.new()
        self.assertEqual((w.set["mode"], w.set["from"], w.set["to"]), ("manual", "10:00", "19:00"))
        w.change({"mode": "auto", "from": "9:30", "to": "18:00", "tz": 180, "junk": 1})
        self.assertEqual(work.Work(w.path).set, {"mode": "auto", "from": "09:30", "to": "18:00", "tz": 180})
        for bad in ({"from": "25:00"}, {"to": "x"}, {"from": "18:00"}, {"mode": "fast"}, {"tz": 9999}):
            with self.assertRaises(ValueError):
                w.change(bad)
        with open(w.path, "w") as f:
            f.write("[1]")
        self.assertEqual(work.Work(w.path).set, work.DEFAULT)

    def test_inside(self):
        w = self.new(mode="auto")
        self.assertEqual([w.inside(at(t)) for t in ("09:59", "10:00", "18:59", "19:00", "00:00")], [False, True, True, False, False])
        w.change({"from": "20:00", "to": "06:00"})
        self.assertEqual([w.inside(at(t)) for t in ("19:59", "20:00", "00:00", "05:59", "06:00")], [False, True, True, True, False])

    def test_a_day(self):
        w = self.new(mode="auto")
        self.assertIsNone(w.step(0, False, True, False, at("09:00")))
        self.assertEqual(w.step(100, False, True, False, at("10:00")), "start")
        self.assertIsNone(w.step(200, True, True, False, at("10:05")))
        self.assertIsNone(w.step(300, True, False, True, at("19:00")))             # busy: a little later
        self.assertEqual(w.step(400, True, False, False, at("19:01")), "home")
        self.assertIsNone(w.step(410, True, False, False, at("19:01")))            # not every moment
        self.assertEqual(w.step(500, True, False, False, at("19:03")), "home")
        self.assertIsNone(w.step(600, True, True, False, at("20:00")))
        self.assertEqual(w.step(700, True, True, False, at("10:00", 1)), "start")

    def test_never_starts_away_from_the_charger_or_in_manual(self):
        w = self.new(mode="auto")
        self.assertIsNone(w.step(0, False, False, False, at("12:00")))
        w = self.new()
        self.assertIsNone(w.step(0, False, True, False, at("12:00")))
        self.assertIsNone(w.step(0, True, False, False, at("22:00")))

    def test_stop_counts_until_the_next_working_time(self):
        w = self.new(mode="auto")
        w.step(0, False, True, False, at("10:00"))
        w.pause()
        self.assertIsNone(w.step(100, False, True, False, at("12:00")))
        self.assertIsNone(w.step(200, False, True, False, at("20:00")))
        self.assertEqual(w.step(300, False, True, False, at("10:00", 1)), "start")

    def test_sent_to_the_charger_he_stays(self):
        w = self.new(mode="auto")
        w.step(0, False, False, False, at("12:00"))
        w.parked()
        self.assertIsNone(w.step(100, False, True, False, at("12:30")))


class OnTheRobotTest(Base):
    def test_starts_from_the_charger_and_goes_back(self):
        ctl, r = self.world((-2.6, .2, 3.14159), 95)
        ctl.work = work.Work(os.path.join(tempfile.mkdtemp(), "work.json"))
        ctl.work.inside = lambda t=None: self.day
        ctl._start_undock = Mock()
        r.charging, self.day = lambda: r.state.body_height < .2, True
        r.state.body_height = .1
        ctl.dockrun = SimpleNamespace(phase="docked", active=lambda: False, since=self.clock.t, lidar_off=False, started=0., result="")
        self.go(ctl, 20)
        ctl._start_undock.assert_not_called()                                       # manual
        self.assertTrue(ctl.api("/api/work", {"mode": "auto"})["ok"])
        self.go(ctl, 15)
        ctl._start_undock.assert_called()
        ctl, r = self.world((0., 0., 0.), 80)
        ctl.work = work.Work(os.path.join(tempfile.mkdtemp(), "work.json"))
        ctl.work.inside = lambda t=None: self.day
        ctl.api("/api/work", {"mode": "auto"})
        ctl.api("/api/auto", {"on": True})
        self.go(ctl, 5)
        self.assertTrue(ctl.auto)
        self.day, ctl._go_home = False, Mock(return_value="Charger not on the map yet")
        self.go(ctl, 5)
        ctl._go_home.assert_called_once()
        self.assertFalse(ctl.auto)                                                  # no way home: he stands still
        ctl.api("/api/auto", {"on": True})                                          # asked to after hours: he does
        self.go(ctl, 90)
        self.assertTrue(ctl.auto)
        ctl.api("/api/work", {"mode": "manual"})
        self.assertFalse(ctl.auto or ctl.roam)
        self.assertFalse(ctl.api("/api/work", {"from": "x"})["ok"])

    def test_stop_and_voice_stop_pause_it(self):
        ctl, r = self.world((0., 0., 0.), 80)
        ctl.work = work.Work(os.path.join(tempfile.mkdtemp(), "work.json"))
        ctl.api("/api/work", {"mode": "auto"})
        ctl.api("/api/voice", {"text": "Neo, stop"})
        self.assertTrue(ctl.work.paused)
        ctl.api("/api/auto", {"on": True})
        self.assertFalse(ctl.work.paused)
