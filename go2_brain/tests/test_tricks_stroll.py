"""Tricks by himself while he strolls, for many minutes. The real controller, no robot."""
import random
import unittest
from unittest.mock import Mock

import tricks
from tests import test_tricks

ON = test_tricks.ON


class StrollTest(test_tricks.TrickBase):
    def stroll(self, legs=True, minutes=12, **kw):
        ctl, r = self.dog(**kw)
        ctl.trick_set.save(on=True, legs=legs, tried=list(tricks.LEGS.values()))
        ctl.trick_set.save(legs=legs)
        ctl.tricks = tricks.Chooser(self.clock.t, random.Random(2))
        self.shows, start = [], ctl._start_show

        def show(name, *a, **k):
            self.shows.append((self.clock.t, name))
            return start(name, *a, **k)
        ctl._start_show = show
        ctl.auto = ctl.roam = True
        self.go(ctl, minutes * 60.)
        return ctl, r

    def test_a_while(self):
        random.seed(4)
        ctl, r = self.stroll()
        all_ = sorted(self.shows + [q for q in self.did if q[1] in ("crossstep", "upright", "handstand")])
        names = [n for _, n in all_]
        print(len(self.shows), "small,", {k: names.count(k) for k in ("crossstep", "upright", "handstand")}, "odo", round(r.odo))
        self.assertTrue(all(a != b for a, b in zip(names, names[1:])), names)
        self.assertTrue(12 <= len(self.shows) <= 32, len(self.shows))
        self.assertTrue(2 <= names.count("crossstep") <= 6)
        up = [t for t, n in all_ if n in ON]
        self.assertTrue(1 <= len(up) <= 2 and all(b - a >= 300. for a, b in zip(up, up[1:])), up)
        self.assertEqual(self.names().count("crossstep"), self.names().count("crossstep_off"))
        self.assertGreater(r.odo, 60.)
        self.assertEqual(r.collisions, 0)
        self.assertFalse({"sitdown", "standdown"} & set(self.names()))

    def test_only_what_is_switched_on(self):
        ctl, r = self.stroll(legs=False, minutes=5)
        self.assertIn("crossstep", self.names())
        self.assertFalse(set(ON) & set(self.names()))
        ctl, r = self.dog()
        ctl.auto = True
        ctl._start_show = Mock()
        self.go(ctl, 90.)
        self.assertEqual((self.did, ctl._start_show.called), ([], False))         # both off: as before

    def test_not_with_people(self):
        ctl, r = self.dog()
        ctl.trick_set.save(on=True, legs=True, tried=list(tricks.LEGS.values()))
        self.go(ctl, 1.)
        ctl.auto = True
        ctl._meets = lambda *a: False
        ctl.tricks.small_t = ctl.tricks.cross_t = ctl.tricks.legs_t = 0.
        self.persons = [(.3, 5., 0)]
        real, ctl._start_show = ctl._start_show, Mock()
        self.go(ctl, 20.)
        self.assertEqual((self.did, ctl._start_show.called), ([], False))
        self.persons, ctl._start_show = [], real
        self.go(ctl, 7.)
        self.assertEqual(self.did, [])                                   # gone a moment ago
        self.go(ctl, 120., lambda: ctl._tricking(began=True))
        self.assertTrue(ctl._tricking(began=True))
        self.persons = [(.3, 1.9, 0)]
        self.go(ctl, .2)
        self.assertTrue(self.names()[-1].endswith("_off"))

    def test_cross_step_ends_when_he_drifts_or_it_gets_tight(self):
        for how in ("drift", "tight", "lidar", "switch", "auto"):
            ctl, r = self.dog()
            ctl.trick_set.save(on=True)
            self.go(ctl, 1.)
            ctl.auto = True
            ctl.tricks.seen_t = ctl.tricks.cross_t = 0.
            ctl.tricks.small_t = self.clock.t + 1e6                          # only the cross step is looked at here
            ctl.life.whole, ctl.life._to_unseen = True, lambda *a: []         # he knows the place
            self.go(ctl, 120., lambda: "crossstep" in self.names())
            self.assertIn("crossstep", self.names())
            self.go(ctl, 1.)
            self.assertEqual(ctl.trick.phase, "on")
            if how == "drift":
                ctl.trick_at = (ctl.pose[0] + .5,) + tuple(ctl.pose[1:])
            elif how == "tight":
                ctl._room = lambda: .5
            elif how == "lidar":
                r.lidar_points_base = lambda **k: None
            else:
                ctl.api("/api/tricks" if how == "switch" else "/api/auto", {"on": False})
            self.go(ctl, .2)
            self.assertIn("crossstep_off", self.names(), how)

    def test_stop_in_the_step_he_chooses_one(self):
        ctl, r = self.dog()
        ctl.trick_set.save(on=True)
        self.go(ctl, 1.)
        ctl.auto = True
        ctl.tricks.seen_t = ctl.tricks.cross_t = 0.
        real = ctl.tricks.pick
        ctl.tricks.pick = lambda *a: (ctl.api("/api/stop", {}), real(*a))[1]
        self.go(ctl, 10.)
        self.assertEqual((self.did, ctl.state), ([], "STOPPED"))


if __name__ == "__main__":
    unittest.main()
