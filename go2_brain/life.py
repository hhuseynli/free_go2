"""How a dog lives in a room: one stroll after the other to places it knows, a short look around with the people it meets.
It does not sit or nap by itself (user decision, 2026-12-24): it rests on the charger, or lies down when the motors are hot. Computes only; wander.py sends the motion."""
import math
import random

import cv2
import numpy as np

import homing
from gridnav import RES

STROLL, LINGER, SIT, NAP = "stroll", "linger", "sit", "nap"
SECONDS = {STROLL: (15.0, 45.0), LINGER: (2.0, 5.0), SIT: (15.0, 40.0), NAP: (60.0, 180.0)}
# what comes after what (weights)
AFTER = {
    None: {STROLL: 1},
    STROLL: {STROLL: 1},
    LINGER: {STROLL: 1},
    SIT: {STROLL: 1},
    NAP: {STROLL: 1},
}
NAP_GAP_S = 300.0            # not one nap after the other
NAP_ROOM = (0.5, 0.95)       # m to the nearest wall or furniture: beside it, never in the middle where people trip over it
WALK_ROOM = 0.6
NEAR_M, FAR_M = 1.5, 7.0     # length of a stroll
KNOWN = 60                   # points of its own trail before it stops exploring (about 10 m walked)
WAKE_SOC = 27                # a little above homing.LOW_SOC: on its feet when it has to go home


class Life:
    def __init__(self, now, rnd=random):
        self.rnd = rnd
        self.now, self.until = None, now
        self.nap_t = now - NAP_GAP_S / 2
        self.path, self.plan_t, self.fails = [], -1e9, 0
        self.goal = None
        self.explore = False     # a stroll without a place to go to
        self.friends = []        # places where it met somebody: it likes to be there

    def met(self, pose):
        self.friends = (self.friends + [tuple(pose[:2])])[-10:]

    def choose(self, now, mood, may_nap):
        w = dict(AFTER[self.now])
        if mood == "sleepy":
            w = {k: v * {NAP: 4, SIT: 2}.get(k, 1) for k, v in w.items()}
        elif mood == "excited":
            w = {k: v * {NAP: 0, STROLL: 2}.get(k, 1) for k, v in w.items()}
        if not may_nap or now - self.nap_t < NAP_GAP_S:
            w.pop(NAP, None)
        self.begin(self.rnd.choices(list(w), list(w.values()))[0] if any(w.values()) else LINGER, now, mood)
        return self.now

    def begin(self, what, now, mood="calm"):
        self.now = what
        self.until = now + self.rnd.uniform(*SECONDS[what]) * (1.4 if mood == "sleepy" and what in (SIT, NAP) else 1.0)
        self.path, self.goal, self.plan_t, self.fails, self.explore = [], None, -1e9, 0, False
        if what == NAP:
            self.nap_t = self.until

    def places(self, grid, pose, nap):
        """Places on its own trail with the right distance to walls."""
        if grid.ox is None or not grid.trail:
            return []
        t = np.array(grid.trail[-3000:], np.float32)[:, :2]
        d = np.hypot(t[:, 0] - pose[0], t[:, 1] - pose[1])
        t = t[(d < FAR_M) & (d > (0.0 if nap else NEAR_M))]
        if not len(t):
            return []
        i, j = ((t[:, 0] - grid.ox) / RES).astype(int), ((t[:, 1] - grid.oy) / RES).astype(int)
        ok = (i >= 0) & (i < grid.n) & (j >= 0) & (j < grid.n)
        t, i, j = t[ok], i[ok], j[ok]
        if not len(t):
            return []
        i0, i1, j0, j1 = max(i.min() - 30, 0), i.max() + 31, max(j.min() - 30, 0), j.max() + 31
        room = cv2.distanceTransform((~grid.occupied()[i0:i1, j0:j1]).astype(np.uint8), cv2.DIST_L2, 5)[i - i0, j - j0] * RES
        good = (room >= NAP_ROOM[0]) & (room <= NAP_ROOM[1]) if nap else room >= WALK_ROOM
        return [tuple(p) for p in t[good].tolist()]

    def stroll(self, now, grid, gw, view, pose, speed, vel, nap=False):
        """-> command, or None when it has arrived or there is nowhere to go."""
        if self.goal is None:
            c = self.places(grid, pose, nap)
            if not c or self.fails >= 3:
                return None
            self.goal = self.rnd.choice(c)
            if self.friends and not nap and self.rnd.random() < 0.5:
                f = self.rnd.choice(self.friends)
                self.goal = min(c, key=lambda p: math.hypot(p[0] - f[0], p[1] - f[1]))
            gw.reset()
        if now - self.plan_t > 2.0:
            self.plan_t = now
            self.path = homing.route(grid, pose, [self.goal], now)
        if not self.path:
            self.goal, self.plan_t, self.fails = None, -1e9, self.fails + 1
            return "stop"
        end = self.path[-1]
        if math.hypot(end[0] - pose[0], end[1] - pose[1]) < 0.35 or now > self.until + 20.0:
            gw.reset()
            return None
        near = min(range(len(self.path)), key=lambda k: math.hypot(self.path[k][0] - pose[0], self.path[k][1] - pose[1]))
        gw.fixed, way = end, 0.0
        for a, b in zip(self.path[near:], self.path[near + 1:]):
            way += math.hypot(b[0] - a[0], b[1] - a[1])
            if way >= homing.Homing.CARROT:
                gw.fixed = b
                break
        return gw.step(view, pose, speed, now, vel)


class Rest:
    """Sitting or lying until something wakes it: down -> up -> over."""
    UP = {SIT: "situp", NAP: "recovery"}
    DOWN = {SIT: "sitdown", NAP: "standdown"}
    READY_S = 4.0

    def __init__(self, kind, now, until):
        self.kind, self.since, self.until = kind, now, until
        self.phase, self.near_t, self.balanced = "down", None, False

    def notice(self, now, persons):
        """Somebody close by, or a raised hand: time to get up."""
        close = 1.6 if self.kind == NAP else 2.2
        near = any(up == 1 or d is not None and d < close for _, d, up in persons)
        self.near_t = (now if self.near_t is None else self.near_t) if near else None
        return self.near_t is not None and now - self.near_t > 1.0

    def step(self, now, wake):
        """-> action for the robot, "over", or None"""
        if self.phase == "down":
            if (wake or now >= self.until) and now - self.since > 3.0:       # let it finish lying down
                self.phase, self.since = "up", now
                return self.UP[self.kind]
            return None
        if now - self.since > 2.5 and not self.balanced:
            self.balanced = True
            return "balancestand"
        return "over" if now - self.since > self.READY_S else None
