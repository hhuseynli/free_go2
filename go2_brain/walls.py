"""Lines the robot must never cross: glass, a low car, a step. The LiDAR does not see them well. Kept with the map."""
import json
import math
import os
import time

import blackbox

AHEAD_M, WIDE_M, STEP_M = 0.65, 1.2, 0.05      # the line is drawn this far in front of the body centre, this wide


class Walls:
    def __init__(self, path=None, fresh=False):
        """fresh: a new map is started. The lines on the disk belong to another one: put into the archive at the first save."""
        self.path, self.lines, self.old = path, [], []      # old: they belong to the map it is looking for (mapfind.py)
        self.back = []                                      # lines that came with the old map when it was found
        self.t, self.fresh = -1e9, fresh
        if fresh:
            return
        try:
            with open(path) as f:
                d = json.load(f)
            self.lines, self.old = ([tuple(float(v) for v in q) for q in d[k]] for k in ("lines", "old"))
        except (OSError, TypeError, ValueError, KeyError):
            pass

    def save(self):
        if self.path:
            os.makedirs(os.path.dirname(self.path), exist_ok=True)
            if self.fresh and os.path.exists(self.path):
                os.replace(self.path, blackbox.unused(os.path.join(os.path.dirname(self.path), time.strftime("old_%Y%m%d_%H%M%S_walls.json"))))
            self.fresh = False
            with open(self.path + ".tmp", "w") as f:
                json.dump(dict(lines=self.lines, old=self.old), f)
            os.replace(self.path + ".tmp", self.path)

    def add(self, pose):
        x, y, a = pose[:3]
        cx, cy, s, c = x + AHEAD_M * math.cos(a), y + AHEAD_M * math.sin(a), math.sin(a), math.cos(a)
        w = WIDE_M / 2
        self.lines.append((cx + w * s, cy - w * c, cx - w * s, cy + w * c))
        self._changed()

    def undo(self):
        gone = bool(self.lines)
        self.lines = self.lines[:-1]
        self._changed()
        return gone

    def clear(self):
        self.lines, self.old = [], []
        self._changed()

    def _changed(self):
        self.t = -1e9
        self.store()

    def store(self):
        """A full disk must not end a step of wander.py in the middle: the lines count all the same, until the next start."""
        try:
            self.save()
        except OSError as e:
            print("lines not saved:", e, flush=True)

    def lost(self, keep=True):
        """Another map from now on. keep: these lines wait with the present map until it is found again. Otherwise that map was thrown away, an older one
        and its lines wait on. Never both: each map has its own numbers. -> how many lines are gone"""
        gone = self.old if keep else self.lines
        self.old, self.lines = self.lines if keep else self.old, []
        self._changed()
        return len(gone)

    def apart(self):
        """found() was wrong: the lines of the old map wait again. Those drawn here stay, move() puts them back into the numbers from before."""
        self.old, self.lines = [q for q in self.lines if q in self.back], [q for q in self.lines if q not in self.back]
        self._changed()

    def move(self, T):
        """The same places in other map numbers (T as in mapfind.apply)."""
        import mapfind
        self.lines = [mapfind.apply(T, (q[0], q[1], 0.0))[:2] + mapfind.apply(T, (q[2], q[3], 0.0))[:2] for q in self.lines]

    def found(self):
        self.lines, self.old, self.back = self.old + self.lines, [], self.old
        self._changed()

    def points(self):
        out = []
        for x0, y0, x1, y1 in self.lines:
            n = max(int(math.hypot(x1 - x0, y1 - y0) / STEP_M), 1)
            out += [(x0 + (x1 - x0) * k / n, y0 + (y1 - y0) * k / n) for k in range(n + 1)]
        return out

    def refresh(self, grid, now):
        """Put them on the map again before they expire there."""
        if now - self.t < 20.0:
            return
        self.t = now
        grid.virtual = [v for v in grid.virtual if len(v) < 4]
        grid.virtual += [(x, y, now + 60.0, "wall") for x, y in self.points()]
