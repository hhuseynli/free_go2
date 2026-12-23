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
        self.t.looks += self.t.PROOF
        self.t._renew(self.grid, 60.)
        self.assertEqual(self.took, [0])

    def test_carried_meanwhile_the_new_copy_is_thrown_away(self):
        self.t._renew(self.grid, 50.)
        self.t.looks, self.t.bad = self.t.looks + 2, .4
        self.t._renew(self.grid, 52.)
        self.assertIsNone(self.t.next)
        self.assertEqual(self.took, [])


if __name__ == "__main__":
    unittest.main()
