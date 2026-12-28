"""Careful manoeuvres through tight gaps, and getting loose when caught."""
import math
import unittest
from unittest.mock import Mock
from types import SimpleNamespace

import numpy as np

import gridnav
import tight


def view(boxes):
    occ = np.zeros((140, 140), bool)
    v = gridnav.LocalView(-3.5, -3.5, occ, np.ones_like(occ))
    for x0, x1, y0, y1 in boxes:
        occ[int((x0 + 3.5) / .05):int((x1 + 3.5) / .05), int((y0 + 3.5) / .05):int((y1 + 3.5) / .05)] = True
    return gridnav.LocalView(-3.5, -3.5, occ, v.known)


def touches(v, p):
    return gridnav.footprint_collides(v, np.array(p[0]), np.array(p[1]), np.array(p[2]), 0.0)[0].any()


class PlanTest(unittest.TestCase):
    def test_through_a_bent_gap_without_touching(self):
        v = view([(0.5, 0.7, -3.4, -0.25), (0.5, 0.7, 0.25, 3.4), (1.25, 1.4, -0.6, 3.4)])      # door, then a wall: turn right
        path = tight.plan(v, (0., 0., 0.), (1.0, -1.2))
        self.assertGreater(len(path), 10)
        self.assertFalse(any(touches(v, p) for p in path[3:]))
        self.assertLess(math.hypot(path[-1][0] - 1.0, path[-1][1] + 1.2), 0.25)

    def test_no_way_through_a_closed_gap(self):
        v = view([(0.5, 0.7, -3.4, -0.1), (0.5, 0.7, 0.1, 3.4)])
        self.assertEqual(tight.plan(v, (0., 0., 0.), (1.2, 0.)), [])

    def test_never_over_unknown_floor(self):
        v = view([])
        v.known[90:100] = False
        self.assertEqual(tight.plan(v, (0., 0., 0.), (1.6, 0.)), [])

    def test_follow_arrives(self):
        v = view([(0.5, 0.7, -3.4, -0.3), (0.5, 0.7, 0.3, 3.4), (1.35, 1.5, -0.6, 3.4)])
        f, p, t = tight.Follow(tight.plan(v, (0., 0., 0.), (1.0, -1.2)), 0.), [0., 0., 0.], 0.
        while t < 90:
            c = f.step(v, p, t)
            if isinstance(c, str):
                break
            self.assertTrue(abs(c[0]) >= .18 or abs(c[1]) >= .2 or abs(c[2]) >= .3, c)      # weaker ones do nothing on the Go2
            p[0] += (c[0] * math.cos(p[2]) - c[1] * math.sin(p[2])) * .1
            p[1] += (c[0] * math.sin(p[2]) + c[1] * math.cos(p[2])) * .1
            p[2] += c[2] * .1
            self.assertFalse(touches(v, p), (t, p))
            t += .1
        self.assertEqual(c, "done")


class WedgeTest(unittest.TestCase):
    def run_it(self, free, push, secs=40):
        w, p, out, sent = tight.Wedge(), [0., 0., 0.], [], push
        for i in range(int(secs * 10)):
            c = w.step(p, sent, i * .1)
            out.append(c)
            if isinstance(c, str):
                return out
            sent = c or push
            if sent == free:
                p[0] += sent[0] * .1
        return out

    def test_backs_off_first(self):
        out = self.run_it((-.22, 0., 0.), (.22, -.12, -.3))
        self.assertEqual(out[-1], "free")
        self.assertEqual([c for c in out if c][0], (-.22, 0., 0.))

    def test_tries_everything_then_says_so(self):
        out = self.run_it(None, (0., 0., .5))
        self.assertEqual(out[-1], "stuck")
        self.assertEqual(len({c for c in out if isinstance(c, tuple)}), 6)

    def test_quiet_while_standing_or_moving(self):
        self.assertEqual(set(self.run_it(None, (0., 0., 0.))), {None})
        self.assertEqual(set(self.run_it((.22, 0., 0.), (.22, 0., 0.))), {None})


class ContactTest(unittest.TestCase):
    """Pushed against something that the map shows a few cm wrong: he remembers where, and does not push there again and again."""
    def view(self, x, y):
        return SimpleNamespace(dist_at=lambda a, b: np.hypot(np.asarray(a) - x, np.asarray(b) - y))

    def test_the_corner_nearest_to_the_wall(self):
        a, b = tight.contact(self.view(.45, .25), (0., 0., 0.), (.2, 0., 0.))
        self.assertTrue(abs(a - .36) < .01 and abs(b - .19) < .03, (a, b))
        a, b = tight.contact(self.view(-.4, -.3), (0., 0., 0.), (0., -.25, 0.))              # sideways
        self.assertTrue(abs(b + .19) < .01 and abs(a + .36) < .06, (a, b))
        a, b = tight.contact(self.view(1. - .25, 1. + .45), (1., 1., np.pi / 2), (.2, 0., 0.))  # turned to the left
        self.assertTrue(abs(a - .81) < .03 and abs(b - 1.36) < .01, (a, b))

    def test_only_where_he_pushes(self):
        self.assertGreater(tight.contact(self.view(-.4, 0.), (0., 0., 0.), (.2, 0., 0.))[0], .3)       # the wall behind him is not it
        self.assertIsNone(tight.contact(self.view(0., 0.), (0., 0., 0.), (0., 0., 0.)))

    def test_counted_also_when_he_goes_on_pushing(self):
        import homing
        h = SimpleNamespace(touched=-1e9, touches=0, narrow=None, gw=SimpleNamespace(sent=(.2, 0., 0.)), grid=Mock(), TOUCH_S=30., spots=[])
        for t in range(0, 20, 3):
            homing.Homing._touched(h, (0., 0., 0.), float(t), self.view(.5, 0.))
        self.assertEqual(h.touches, 3)                                   # 0, 9 and 18 s: before, every new one started the 8 s again
        self.assertEqual(h.grid.add_virtual.call_count, 6)                # from the second time on

if __name__ == "__main__":
    unittest.main()
