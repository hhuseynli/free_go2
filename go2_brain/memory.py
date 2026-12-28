"""Things Neo knows of: tables, chairs, sofas, plants, screens... Once seen well, a thing stays on the picture of the room while it
seems to be there: also when he looks elsewhere, when the model misses it for a while, and after a restart if the map is still
the right one. It goes when he looked at its place several times and the floor was empty.

Kept with the map (maps/things.json): kind, place, size, nothing else. Never a person, a robot, an animal, or a shape without a
name: that could be somebody who stands still. For the app only: nothing here moves the robot, and the planner does not use it."""
import json
import math
import os
import threading
import time

import blackbox

KEEP = {"table", "chair", "sofa", "plant", "screen", "bag", "fridge"}
SEAT = {"chair", "sofa"}                    # the object model mixes these two up


def same(a, b):
    return a == b or a in SEAT and b in SEAT


def turn(t, u, v):
    """A point of the thing t, u along and v across, on the map."""
    c, s = math.cos(t["a"]), math.sin(t["a"])
    return t["x"] + c * u - s * v, t["y"] + s * u + c * v


def on(t, x, y, more=.05):
    c, s, u, v = math.cos(t["a"]), math.sin(t["a"]), x - t["x"], y - t["y"]
    return abs(c * u + s * v) < t["l"] / 2 + more and abs(c * v - s * u) < t["w"] / 2 + more


def clash(o, t):
    """Both can not be true: t stands in o. On a table and under it there is room."""
    return "table" not in (o["k"], t["k"]) and on(o, t["x"], t["y"])


def apart(a, b):
    return math.hypot(a["x"] - b["x"], a["y"] - b["y"])


class Memory:
    LOOKS, LEGS_LOOKS = 3, 10    # so many looks before it is remembered: with a name from the camera / only four legs, which can be two people
    GONE, GAP_S = 5, 2.0         # so many looks at an empty place, this far apart, before it is forgotten
    NEAR_M, MOVED_M = 4.0, 3.0   # he judges an empty place from this near / a thing pushed this far is still the same one
    MOST, SAVE_S = 60, 30.0
    NAMES = 2                    # names from the camera that were saved with less: made when the model could be less sure (a door was a fridge). They are learned again

    def __init__(self, path=None, log=print, hold=lambda: False, fresh=False):
        """hold(): the map is not known to be the right one yet: nothing is learned, nothing forgotten.
        fresh: a new map is started. The things on the disk belong to another one: they stay there until the new map is saved, then into the archive."""
        self.path, self.log, self.hold = path, log, hold
        self.things, self.old, self.new = [], [], []            # old: they belong to the map he is looking for (mapfind.py). new: not sure yet
        self.lock, self.io = threading.RLock(), threading.Lock()
        self.fresh = fresh
        self.dirty, self.save_t, self.gone = False, -1e9, []    # gone: forgotten in the last look
        if fresh:
            return
        try:
            with open(path) as f:
                d = json.load(f)
            self.things, self.old = ([q for q in map(self._read, d[k][:self.MOST]) if q["legs"] or d.get("names", 1) >= self.NAMES] for k in ("things", "old"))
        except (OSError, TypeError, ValueError, KeyError, AttributeError):
            self.things, self.old = [], []

    @staticmethod
    def _read(q):
        t = dict(k=q["k"], legs=bool(q["legs"]), n=int(q["n"]), empty=0, look=-1e9, **{k: float(q[k]) for k in "xyalw"})
        if t["k"] not in KEEP or not all(math.isfinite(t[k]) for k in "xyalw") or not (0 < t["l"] < 9 and 0 < t["w"] < 9):
            raise ValueError(t["k"])
        return t

    # ------------------------------------------------------------ one look
    def look(self, now, things, pose, free, fresh=True, people=()):
        """things: what scene.py made of this look. free(x, y): he sees empty floor there. fresh: the LiDAR is running.
        people: [(x, y)]. -> what the app shows"""
        with self.lock:
            if self.hold():
                return things
            self.gone = []
            named = [t for t in things if t["k"] in KEEP]
            left, seen = list(range(len(named))), {}
            pairs = sorted((apart(o, t), i, j) for i, o in enumerate(self.things) for j, t in enumerate(named) if same(o["k"], t["k"]) and self._match(o, t))
            for _, i, j in pairs:
                if i not in seen and j in left:
                    seen[i] = named[j]
                    left.remove(j)
            keep = []
            for i, o in enumerate(self.things):
                t = seen.get(i)
                if t is not None:
                    self._follow(o, t)
                elif any(named[j].get("named") and clash(o, named[j]) for j in left):
                    if self._count(o, now):                       # something else stands there now
                        continue
                elif fresh and self._empty(o, pose, free):
                    to = self._pushed(o, [named[j] for j in left], people)
                    if to is not None:                            # the same thing, a bit further
                        o.update(x=to["x"], y=to["y"], a=to["a"], empty=0)
                        o.pop("mean", None)
                        left = [j for j in left if named[j] is not to]
                        self.dirty = True
                    elif self._count(o, now):
                        continue
                keep.append(o)
            self.things = keep
            rest = [named[j] for j in left if not any(clash(o, named[j]) or o["k"] == named[j]["k"] and on(o, named[j]["x"], named[j]["y"]) for o in keep)]
            shapes = [t for t in things if t["k"] not in KEEP and not any(on(o, t["x"], t["y"], .12) for o in keep)]
            out = shapes + rest + [dict(k=o["k"], **{k: o[k] for k in "xyalw"}) for o in keep]
            self._learn(rest, people)
            return out

    def _count(self, o, now):
        """One more look without it. -> True: often enough, it is gone"""
        if now - o["look"] >= self.GAP_S:
            o["empty"], o["look"] = o["empty"] + 1, now
            if o["empty"] >= self.GONE:
                self.gone.append(o)
                self.dirty = True
        return o["empty"] >= self.GONE

    @staticmethod
    def _match(o, t):
        return apart(o, t) < max(.45, .35 * max(o["l"], t["l"]))

    def _follow(self, o, t):
        """A little closer to what he sees now. The numbers for the app move only when it is worth it."""
        o["n"], o["empty"] = min(o["n"] + 1, 9999), 0
        g = 1.0 / min(o["n"], 8)
        q = o.setdefault("mean", {k: o[k] for k in "xylw"})
        for k in q:
            q[k] += g * (t[k] - q[k])
        turned = abs((t["a"] - o["a"] + math.pi / 2) % math.pi - math.pi / 2)
        if math.hypot(q["x"] - o["x"], q["y"] - o["y"]) > .08 or max(abs(q["l"] - o["l"]), abs(q["w"] - o["w"])) > .12:
            o.update(q)
            self.dirty = True
        o["turned"] = o.get("turned", 0) + 1 if turned > math.radians(12) else 0
        if o["turned"] >= self.LOOKS:
            o["a"], o["turned"], self.dirty = t["a"], 0, True
        if o["k"] != t["k"]:                                      # chair or sofa: the one he said more often
            o["other"] = o.get("other", 0) + 1
            if o["other"] > self.LEGS_LOOKS:
                o.update(k=t["k"], l=t["l"], w=t["w"], other=0)
                o.pop("mean", None)
                self.dirty = True
        else:
            o["other"] = max(0, o.get("other", 0) - 1)

    def _empty(self, o, pose, free):
        """Does he look at its place right now, with nothing in between, and it is bare floor?"""
        d = math.hypot(o["x"] - pose[0], o["y"] - pose[1])
        r = max(o["l"], o["w"]) / 2
        if d > self.NEAR_M + r or abs((math.atan2(o["y"] - pose[1], o["x"] - pose[0]) - pose[2] + math.pi) % (2 * math.pi) - math.pi) > math.radians(100):
            return False
        if o["legs"]:                                             # under a table the floor is empty anyway: only its legs tell
            P = [turn(o, u * (o["l"] / 2 - .03), v * (o["w"] / 2 - .03)) for u in (-1, 1) for v in (-1, 1)]
            if sum(free(*p) for p in P) < 3:
                return False
        else:
            P = [turn(o, u * o["l"], v * o["w"]) for u in (-.4, -.2, 0, .2, .4) for v in (-.4, -.2, 0, .2, .4)]
            if sum(free(*p) for p in P) < .9 * len(P):
                return False
        n = int(max(0.0, d - r - .45) / .12)                      # from in front of his nose to the thing
        return all(free(pose[0] + (o["x"] - pose[0]) * k / d, pose[1] + (o["y"] - pose[1]) * k / d) for k in (.45 + .12 * q for q in range(n + 1)) if k < d - r)

    def _pushed(self, o, named, people):
        """The one thing of this kind that he did not know before, not too far away."""
        near = [t for t in named if same(o["k"], t["k"]) and apart(o, t) < self.MOVED_M and abs(max(o["l"], .3) - max(t["l"], .3)) < .5 * max(o["l"], t["l"])
                and not any(on(q, t["x"], t["y"]) for q in self.things if q is not o)]
        return min(near, key=lambda t: apart(o, t), default=None)

    def _learn(self, things, people):
        new = []
        for t in things:
            if any(math.hypot(t["x"] - x, t["y"] - y) < .6 for x, y in people):       # what somebody carries, or somebody's legs
                continue
            q = next((q for q in self.new if same(q["k"], t["k"]) and self._match(q, t)), None)
            q = dict(t, n=q["n"] + 1) if q is not None else dict(t, n=1)
            if q["n"] < (self.LOOKS if t.get("named") else self.LEGS_LOOKS):
                new.append(q)
                continue
            self.things.append(dict(k=q["k"], legs=not t.get("named") or q["k"] == "table", n=q["n"], empty=0, look=-1e9, **{k: float(q[k]) for k in "xyalw"}))
            self.dirty = True
        self.new = new
        if len(self.things) > self.MOST:                          # what he saw most often stays
            self.things = sorted(self.things, key=lambda o: -o["n"])[:self.MOST]

    # ------------------------------------------------------------ another map (called where walls.py is told)
    def move(self, T):
        """The same places in other map numbers (T as in mapfind.apply)."""
        import mapfind
        with self.lock:
            for o in self.things:
                o["x"], o["y"], o["a"] = mapfind.apply(T, (o["x"], o["y"], o["a"]))[:3]
                o.pop("mean", None)
            self.new, self.dirty = [], True

    def lost(self, keep=True):
        """A new map from now on. keep: the present one waits until he finds his place on it; otherwise it was thrown away and an older one waits on."""
        with self.lock:
            if keep:
                self.old = [dict(o, empty=0) for o in self.things]
            self.things, self.new, self.dirty = [], [], True

    def found(self):
        """The old map is back. What he saw since then counts more than what he remembers."""
        with self.lock:
            self.things = (self.things + [o for o in self.old if not any(same(o["k"], t["k"]) and self._match(o, t) or on(t, o["x"], o["y"]) for t in self.things)])[:self.MOST]
            self.old, self.new, self.dirty = [], [], True

    def clear(self):
        with self.lock:
            self.things, self.old, self.new, self.dirty = [], [], [], True
        self.save()

    # ------------------------------------------------------------ disk
    def due(self, now):
        return self.dirty and not self.fresh and self.path is not None and now - self.save_t > self.SAVE_S

    def save(self):
        """A half written file can not happen: it is written beside and then put in place."""
        if self.path is None:
            return
        self.save_t = time.monotonic()
        try:
            with self.io:                                         # first in line, then what there is now: a slow save must not bring back what was cleared since
                with self.lock:
                    self.dirty = False
                    d = {k: [dict({n: round(float(o[n]), 3) for n in "xyalw"}, k=o["k"], legs=o["legs"], n=o["n"]) for o in L] for k, L in (("things", self.things), ("old", self.old))}
                    d["names"] = self.NAMES
                os.makedirs(os.path.dirname(self.path), exist_ok=True)
                if self.fresh and os.path.exists(self.path):
                    os.replace(self.path, blackbox.unused(os.path.join(os.path.dirname(self.path), time.strftime("old_%Y%m%d_%H%M%S_things.json"))))
                self.fresh = False
                with open(self.path + ".tmp", "w") as f:
                    json.dump(d, f)
                    f.flush()
                    os.fsync(f.fileno())
                os.replace(self.path + ".tmp", self.path)
        except OSError as e:
            self.dirty = True
            self.log("Things not saved: %s" % e)
