"""Tricks by himself on a stroll: small ones often, the cross step now and then, standing on two legs rarely. Computes only; wander.py sends
the commands and stops them.

Unitree documents WalkUpright(flag), HandStand(flag) and CrossStep(flag) as modes: true enters, false goes back to normal walking. They have
no time limit of their own, and Unitree warns that the motors get too hot in them and he falls. Their own example ends each after 4 s.
On two legs his cameras and the LiDAR look at the ceiling or the floor. So everything is checked before, and he comes down after a few seconds."""
import json
import math
import os
import random

import numpy as np

import moods

HERE = os.path.dirname(os.path.abspath(__file__))
PATH = os.path.join(HERE, "tricks.json")

CROSS, REAR, FRONT = "cross step", "stand on the rear legs", "stand on the front legs"
LEGS = {"rear": REAR, "front": FRONT}                # names in the app


class Kind:
    def __init__(self, on, secs, free, people, soc, loaded=()):
        self.on, self.off, self.secs, self.free, self.people, self.soc, self.loaded = on, on + "_off", secs, free, people, soc, loaded


# free: m around his middle. He is 0.70 m long (0.76 lying). On his rear feet, 0.2 m behind his middle, body and legs reach about 0.9 m: falling over
# backwards his nose lands 1.1 m from where his middle was. 0.3 for steps to keep the balance (nobody measured them) and 0.1 to spare: 1.5.
# The cross step stays on its feet: 0.42 to turn + 0.35 that he may wander off + 0.2.
# people: m. free + 1.5: somebody who walks up at 1 m/s is still outside the circle when he is down again.
# loaded: the thighs and calves that carry him (order as in heat.NAMES).
KINDS = {CROSS: Kind("crossstep", 4.0, 1.0, 2.0, 40),
         REAR: Kind("upright", 4.0, 1.5, 3.0, 50, (7, 8, 10, 11)),
         FRONT: Kind("handstand", 3.0, 1.5, 3.0, 50, (1, 2, 4, 5))}

FLAT, UP = math.radians(5), 0.6          # rad: flat floor to begin / leaning this far he is up
SIDE = 0.5                               # rad to the side: he tips over
NORMAL, NORMAL_H = 0.25, 0.25            # rad, m: standing normally again
HIGH_M = 1.4                             # m above the floor: on two legs he is taller than what counts as an obstacle for walking (0.75)
KNOWN = 0.9                              # part of the circle he has seen: he sees badly behind himself, and unknown is not free
CHARGER_M = 2.0
COOL, COOL_LOADED = 6.0, 10.0            # deg C below "hot": every motor / those that carry him. The front right thigh is the first to get hot
HEATING = 4.0                            # deg C below "hot": enough, down
AWAY_M, CROSS_ROOM = 0.35, 0.6           # the cross step, as in the party
FRESH_S = 0.5


def tilt(rpy):
    """-> (all of it, to the side), rad. From where "down" is: near 90 deg nose up roll and yaw alone say nothing."""
    r, p = float(rpy[0]), float(rpy[1])
    down = math.cos(p) * math.cos(r)
    return math.acos(max(-1.0, min(1.0, down))), abs(math.asin(max(-1.0, min(1.0, math.cos(p) * math.sin(r)))))


def seen_part(view, x, y, radius):
    """How much of the circle around him is on the map as seen. Under his own body he cannot look."""
    r, a = np.meshgrid(np.arange(0.5, radius + 1e-6, 0.1), np.arange(0, 2 * math.pi, math.pi / 24))
    return float(np.mean(view.known_at(x + r * np.cos(a), y + r * np.sin(a))))


def too_near(pts, ground_z, radius, half_len, half_w):
    """Raw LiDAR points in the circle, up to HIGH_M. One or two alone are noise."""
    if pts is None or not len(pts):
        return False
    h = pts[:, 2] - ground_z
    own = (np.abs(pts[:, 0]) < half_len + .05) & (np.abs(pts[:, 1]) < half_w + .05)
    return int(((h > .10) & (h < HIGH_M) & (np.hypot(pts[:, 0], pts[:, 1]) < radius) & ~own).sum()) >= 3


def crowded(xy, radius):
    """Obstacles of this moment, LiDAR and depth camera, in the circle."""
    return len(xy) > 0 and int((np.hypot(xy[:, 0], xy[:, 1]) < radius).sum()) >= 3


class Switches:
    """Set in the app, kept in tricks.json. Both off until somebody switches them on; the second only after a try of that stand went well."""

    def __init__(self, path=PATH):
        self.path, self.on, self.legs, self.tried = path, False, False, []
        try:
            with open(path) as f:
                d = json.load(f)
            self.tried = [k for k in LEGS.values() if k in d["tried"]]
            self.on, self.legs = d["on"] is True, d["legs"] is True and bool(self.tried)
        except (OSError, ValueError, TypeError, KeyError):
            pass

    def save(self, **new):
        self.__dict__.update(new)
        self.legs = self.legs and bool(self.tried)
        if self.path is not None:
            tmp = self.path + ".tmp"
            with open(tmp, "w") as f:
                json.dump({"on": self.on, "legs": self.legs, "tried": self.tried}, f)
            os.replace(tmp, self.path)


SMALL = {"look around": moods.HABITS["look around"], "tilt the head": moods.HABITS["tilt the head"], "stretch": moods.HABITS["stretch"],
         "wiggle": moods.wiggle(2.1)}                # not "sit": he does not sit down by himself (user decision, 2026-12-24)


class Chooser:
    """What to do next on a stroll, and when."""
    SMALL_S, CROSS_S, LEGS_S = (20.0, 40.0), (120.0, 240.0), (300.0, 600.0)
    ALONE_S, AGAIN_S = 8.0, 5.0          # nobody in sight for so long / a big one did not suit: look again then

    def __init__(self, now, rnd=random):
        self.rnd, self.last, self.last_legs = rnd, None, None
        self.seen_t = self.walk_t = now
        self.small_t, self.cross_t, self.legs_t = (now + rnd.uniform(*q) for q in (self.SMALL_S, self.CROSS_S, self.LEGS_S))

    def people(self, now):
        self.seen_t = now

    def pick(self, now, legs, may):
        """legs: the stands that are allowed. may(kind) -> True when it suits. -> a name or None"""
        if now - self.seen_t < self.ALONE_S:
            return None
        if legs and now >= self.legs_t:
            k = self.rnd.choice([q for q in legs if q != self.last_legs] or list(legs))
            if may(k):
                self.last_legs = k
                return self._took(k, now)
            self.legs_t = now + self.AGAIN_S
        if now >= self.cross_t:
            if self.last != CROSS and may(CROSS):
                return self._took(CROSS, now)
            self.cross_t = now + self.AGAIN_S
        if now >= self.small_t:
            k = self.rnd.choice([q for q in SMALL if q != self.last])
            if may(k):
                return self._took(k, now)
            self.small_t = now + self.AGAIN_S / 5
        return None

    def _took(self, k, now):
        self.last = k
        self.small_t = now + self.rnd.uniform(*self.SMALL_S)
        if k == CROSS:
            self.cross_t = now + self.rnd.uniform(*self.CROSS_S)
        elif k not in SMALL:
            self.legs_t, self.cross_t = now + self.rnd.uniform(*self.LEGS_S), max(self.cross_t, now + 60.0)
        return k


class Trick:
    """One cross step or stand: check -> on -> down -> over. step() -> what to send now: "on", "off", "balance"."""
    CHECK_S, STILL_S, PATIENCE_S = 2.0, 1.5, 6.0
    RISE_S = 2.5                         # not up by then: down again
    OFF_AGAIN_S, BALANCE_S, SURE_S, BACK_S = 1.0, 1.0, 1.0, 8.0      # still leaning: "off" again / then normal balance / that long in order / else something is wrong

    def __init__(self, now, name, asked=False):
        self.name, self.kind, self.asked = name, KINDS[name], asked
        self.phase, self.t, self.still_t = "check", now, None
        self.why, self.result = "", None         # result: None, "ok", "failed"
        self.most, self.off_t, self.ok_t, self.balanced = 0.0, None, None, False

    def active(self):
        return self.phase != "over"

    def began(self):
        return self.phase in ("on", "down")

    def end(self, why, now):
        """Whatever the reason: down. Nothing was sent yet: just over."""
        if self.phase == "check":
            self.phase, self.why = "over", why
        elif self.phase == "on":
            self.phase, self.why, self.t, self.off_t = "down", why, now, now
            return ["off"]
        return []

    def step(self, now, why, still, lean, normal, remote):
        """why: a reason against it now, or None. still: flat and not moving. lean: (all, to the side) or None. normal: stands as usual."""
        if self.phase in ("check", "on") and why is not None:
            return self.end(why, now)
        if self.phase == "check":
            self.still_t = (now if self.still_t is None else self.still_t) if still else None
            if self.still_t is not None and now - self.still_t >= self.STILL_S and now - self.t >= self.CHECK_S:
                self.phase, self.t = "on", now
                return ["on"]
            return self.end("he does not stand still on a flat floor", now) if now - self.t > self.PATIENCE_S else []
        if self.phase == "on":
            if lean is None:
                return self.end("no data from his balance sensor", now)
            self.most = max(self.most, lean[0])
            if lean[1] > SIDE:
                return self.end("he tips over", now)
            if self.kind.loaded and self.most < UP and now - self.t >= self.RISE_S:
                return self.end("he did not get up", now)
            return self.end("time", now) if now - self.t >= self.kind.secs else []
        if self.phase == "down":
            if remote:                                                   # somebody has him: nothing from here, and no verdict before they let go
                self.t = self.off_t = now
                self.ok_t = None
                return []
            self.ok_t = (now if self.ok_t is None else self.ok_t) if normal else None
            if not normal and now - self.off_t >= self.OFF_AGAIN_S and now - self.t < self.BACK_S:
                self.off_t = now
                return ["off"]
            if normal and not self.balanced and now - self.off_t >= self.BALANCE_S:
                self.balanced, self.ok_t = True, now
                return ["balance"]
            if self.balanced and self.ok_t is not None and now - self.ok_t >= self.SURE_S:
                self.phase, self.result = "over", "ok"
            elif now - self.t >= self.BACK_S:
                self.phase, self.result = "over", "failed"
        return []

    def good(self):
        """He did it, and it ended as planned."""
        return self.result == "ok" and self.why == "time"

    def info(self):
        return {"check": "Looking if there is room", "on": self.name[0].upper() + self.name[1:]}.get(self.phase, "Getting back on all four legs")
