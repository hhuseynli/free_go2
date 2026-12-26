"""Lines Neo never crosses. No network, no robot."""
import math
import os
import tempfile
import time
import unittest

import numpy as np

import mapfind
import walls
from tests.test_neo import Base


class WallsTest(Base):
    def test_never_crosses(self):
        """An open room, a line in the middle: driving at it by hand and wandering both stay on this side."""
        ctl, r = self.world((-.6, .9, 0.))
        self.assertTrue(ctl.api("/api/wall", {})["ok"])
        line = ctl.walls.lines[0]
        self.assertAlmostEqual(line[0], .05, places=2)
        for _ in range(80):
            self.clock.t += .1
            ctl.api("/api/joy", {"vx": 1.0})
            ctl.step(self.clock.t)
        self.assertLess(r.x + .33, line[0] + .06)
        x = r.x
        self.assertTrue(ctl.api("/api/wall", {"undo": True})["ok"])
        for _ in range(30):
            self.clock.t += .1
            ctl.api("/api/joy", {"vx": 1.0})
            ctl.step(self.clock.t)
        self.assertGreater(r.x, x + .2)                                   # the line is gone, not something else
        self.assertFalse(ctl.api("/api/wall", {"undo": True})["ok"])

    def test_stays_for_hours_and_goes_with_the_map(self):
        ctl, r = self.world((-.6, .9, 0.))
        ctl.api("/api/wall", {})
        self.go(ctl, 200)
        self.assertTrue(any(len(v) == 4 for v in ctl.grid.virtual))
        ctl.api("/api/map/reset", {})
        ctl.step(time.monotonic())                     # done there
        self.assertEqual(ctl.walls.lines, [])

    def test_kept_moved_and_found_again(self):
        path = os.path.join(tempfile.mkdtemp(), "maps", "walls.json")
        w = walls.Walls(path)
        w.add((1., 2., 0.))
        self.assertEqual(walls.Walls(path).lines, w.lines)
        w.lost()
        self.assertEqual((w.points(), len(walls.Walls(path).old)), ([], 1))
        w.add((0., 0., 0.))                                               # drawn while it did not know the place
        T = (5., 0., math.pi / 2)
        w.move(T)
        w.found()
        self.assertEqual(len(w.lines), 2)
        self.assertAlmostEqual(w.lines[0][0], 1.65)
        a = mapfind.apply(T, (.65, .6))
        self.assertTrue(any(math.hypot(q[0] - a[0], q[1] - a[1]) < 1e-6 or math.hypot(q[2] - a[0], q[3] - a[1]) < 1e-6 for q in w.lines[1:]))

    def test_lines_of_a_map_that_was_thrown_away(self):
        """Each map has its own numbers: lines of two maps never wait together."""
        w = walls.Walls()
        w.add((1., 0., 0.)); w.lost()
        a = list(w.old)
        w.add((9., 9., 0.))
        self.assertEqual(w.lost(keep=False), 1)                           # this map is worth nothing, the older one waits on
        self.assertEqual((w.lines, w.old), ([], a))
        w.add((5., 5., 0.)); b = list(w.lines)
        self.assertEqual(w.lost(), 1)                                     # this one waits now, the older one was given up
        self.assertEqual((w.lines, w.old), ([], b))

    def test_joined_by_mistake(self):
        """Two rooms look alike. A line drawn in the room he is really in stays there, the others wait with their map."""
        w, T = walls.Walls(), (5., 0., 1.)
        w.add((1., 0., 0.)); w.lost(); old = list(w.old)
        w.add((2., 3., .5)); new = w.lines[0]
        w.move(T); w.found()
        w.apart(); w.move(mapfind.inverse(T))
        self.assertEqual(w.old, old)
        np.testing.assert_allclose(w.lines, [new], atol=1e-9)


if __name__ == "__main__":
    unittest.main()
