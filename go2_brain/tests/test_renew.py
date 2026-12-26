"""Carried without noticing: the map copy that tells him must not be renewed from the wrong place."""
import unittest
from types import SimpleNamespace

import numpy as np

import mapfind


class RenewTest(unittest.TestCase):
    def setUp(self):
        self.t = mapfind.Trust()
        self.t.before, self.t.old, self.t.made, self.t.since = "older", "old", 0., 0.
        self.t.recent, self.t.looks = .98, 20
        self.took = []
        self.t.take = lambda g, now: (self.took.append(int(g.occ[0])), setattr(self.t, "next", None))
        self.grid = SimpleNamespace(occ=np.zeros(4), trail=[(0, 0, 0)])

    def test_no_new_copy_without_looking(self):
        for now in range(50, 400):                       # stands or docks: no look at all, however long
            self.t._renew(self.grid, float(now))
        self.assertEqual(self.took, [])

    def test_the_copy_is_the_one_from_before_the_looks(self):
        self.t._renew(self.grid, 50.)
        self.grid.occ[0] = 7                             # redrawn afterwards
        self.t.moves += self.t.PROOF
        self.t._renew(self.grid, 60.)
        self.assertEqual(self.took, [0])

    def test_carried_meanwhile_the_new_copy_is_thrown_away(self):
        self.t._renew(self.grid, 50.)
        self.t.moves, self.t.bad = self.t.moves + 2, .4
        self.t._renew(self.grid, 52.)
        self.assertIsNone(self.t.next)
        self.assertEqual(self.took, [])


class LongStreakTest(unittest.TestCase):
    def takes(self, lead, wall, n=30, jump=None):
        f = mapfind.Finder.__new__(mapfind.Finder)
        f.long = []
        return any([f._long((5. + (1. if k == jump else 0.), -1., .4), .5, lead, wall, (.1 * k, 0., 0.)) for k in range(n)])

    def test_same_place_many_times(self):
        self.assertTrue(self.takes(.17, .825))
        self.assertFalse(self.takes(.17, .825, n=mapfind.LONG_N - 1))
        self.assertFalse(self.takes(.17, .825, jump=15))

    def test_the_best_wrong_offices_are_refused(self):
        self.assertFalse(self.takes(.132, .788, 40))
        self.assertFalse(self.takes(.033, .852, 40))


if __name__ == "__main__":
    unittest.main()
