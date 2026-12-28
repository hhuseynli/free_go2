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
WALK_ROOM = 0.45
NEAR_M, FAR_M = 1.5, 10.0    # length of a stroll
KNOWN = 60                   # points of its own trail before it stops exploring (about 10 m walked)
# On a new map he first walks about the whole place (the owner, 2026-12-28): until all floor that he can get to is this near to where he has been. After 10 m he
# used to stroll only between places he knew, and most of a big room stayed unseen.
SPAN_M, SPOT_ROOM = 1.6, 0.35 # m / m to the nearest thing at a place he goes to
SPOT_LEAST = 0.4              # m2: a smaller corner is not worth the way
SURVEY_S, SPOT_S, AGAIN_S = 1200.0, 120.0, 900.0        # s at most for all of it / for one place; then he tries a place again that he could not get to: a door may be open now
WAKE_SOC = 27                # a little above homing.LOW_SOC: on its feet when it has to go home


class Life:
    def __init__(self, now, rnd=random, log=print):
        self.rnd, self.log = rnd, log
        self.trip = None         # homing.Walk to where he is going
        self.now, self.until = None, now
        self.nap_t = now - NAP_GAP_S / 2
        self.fails = 0
        self.goal = None
        self.explore = False     # a stroll without a place to go to
        self.new_place()
        self.friends = []        # places where it met somebody: it likes to be there

    def look(self):
        """s ahead that the last check looks: less in the middle of a careful manoeuvre, as on the trip home."""
        return getattr(self.trip.tight, "look", 0.8) if self.trip is not None else 0.8

    def new_place(self):
        """Another map: he has to get to know it."""
        self.whole, self.began, self.spot, self.spot_t, self.left_out = False, None, None, 0.0, []
        self.trip, self.shut = None, []           # shut: [(x, y, until)], gaps that he could not get through

    def unseen(self, grid, pose):
        """Floor he can stand on and has not been near to, the nearest first: [(x, y)]"""
        if grid.ox is None or not grid.trail or not grid.known.any():
            return []
        ks, js = np.where(grid.known.any(1))[0], np.where(grid.known.any(0))[0]
        i0, i1, j0, j1 = ks[0], ks[-1] + 1, js[0], js[-1] + 1
        d = cv2.distanceTransform(np.pad((~grid.blocked()[i0:i1, j0:j1]).astype(np.uint8), 1), cv2.DIST_L2, 5)[1:-1, 1:-1] * RES
        ox, oy = grid.ox + i0 * RES, grid.oy + j0 * RES
        ok = (grid.thinner(d, ox, oy) >= SPOT_ROOM) & homing.seen_well(grid.known[i0:i1, j0:j1])
        been = np.ones(ok.shape, np.uint8)
        t = np.array(grid.trail, np.float32)[:, :2]
        i, j = ((t[:, 0] - ox) / RES).astype(int), ((t[:, 1] - oy) / RES).astype(int)
        k = (i >= 0) & (i < ok.shape[0]) & (j >= 0) & (j < ok.shape[1])
        been[i[k], j[k]] = 0
        if been.all():
            return []
        ok &= cv2.distanceTransform(been, cv2.DIST_L2, 5) * RES > SPAN_M
        n, lab, st, _ = cv2.connectedComponentsWithStats(ok.astype(np.uint8), connectivity=8)
        big = np.array([False] + [q[cv2.CC_STAT_AREA] * RES ** 2 >= SPOT_LEAST for q in st[1:]])
        p = np.argwhere(big[lab])[::7]
        p = np.stack([ox + (p[:, 0] + .5) * RES, oy + (p[:, 1] + .5) * RES], 1)
        for x, y, *_ in self.left_out:
            p = p[np.hypot(p[:, 0] - x, p[:, 1] - y) > .8]
        return [tuple(q) for q in p[np.argsort(np.hypot(p[:, 0] - pose[0], p[:, 1] - pose[1]))].tolist()]

    def _way(self, grid, pose, spots, now):
        """Over floor he has seen; else through what he has not seen yet: another room often begins behind such a strip in the doorway."""
        return homing.route(grid, pose, spots, now, self.shut) or homing.route(grid, pose, spots, now, self.shut, hope=True)

    def _shut(self, now):
        self.shut = [q for q in self.shut if q[2] > now]
        if self.trip.narrow is not None:
            self.shut.append((*self.trip.narrow, now + AGAIN_S))

    def _to_unseen(self, grid, pose, now):
        self.left_out = [q for q in self.left_out if now - q[2] < AGAIN_S]
        c = self.unseen(grid, pose)
        return self._way(grid, pose, c[::max(1, len(c) // 80)], now) if c else []

    def survey(self, now, grid, gw, view, pose, speed, vel):
        """Walks to one place after the other where he has not been. -> command, or None when he has been everywhere."""
        self.began = now if self.began is None else self.began
        if self.trip is not None and (not self.trip.active() or now - self.spot_t > SPOT_S):
            if self.trip.phase != "there":
                self.left_out.append((*self.spot, now))
                self._shut(now)
            self.spot = self.trip = None
        if self.trip is None:
            way = self._to_unseen(grid, pose, now) if now - self.began < SURVEY_S else []
            if not way:
                self.whole = True
                gw.reset()
                return None
            self.spot, self.spot_t = way[-1], now
            self.trip = homing.Walk(grid, gw, self.spot, pose, now, self.log, self.shut)
        return self.trip.step(view, pose, speed, now, vel)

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
        self.goal, self.trip, self.fails, self.explore = None, None, 0, False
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
        room = cv2.distanceTransform((~grid.blocked()[i0:i1, j0:j1]).astype(np.uint8), cv2.DIST_L2, 5)[i - i0, j - j0] * RES
        good = (room >= NAP_ROOM[0]) & (room <= NAP_ROOM[1]) if nap else room >= WALK_ROOM
        return [tuple(p) for p in t[good].tolist()]

    def elsewhere(self, c):
        """Where he has not been for longest is the most likely, every half metre of floor counts once. Before 6.0 every step he ever took counted: the room
        where he had walked most drew him back again and again (the owner, 2026-12-28)."""
        last = {(int(x // .5), int(y // .5)): k for k, (x, y) in enumerate(c)}          # c is in the order in which he walked
        k = sorted(last.values())
        return c[self.rnd.choices(k, [len(k) - i for i in range(len(k))])[0]]

    def stroll(self, now, grid, gw, view, pose, speed, vel, nap=False):
        """-> command, or None when it has arrived or there is nowhere to go."""
        if self.goal is None:
            if self.whole and not nap and self._to_unseen(grid, pose, now):         # a door is open now, or he sees further than before
                self.whole, self.began = False, now
                return "stop"
            c = self.places(grid, pose, nap)
            if not c or self.fails >= 3:
                return None
            self.goal = self.rnd.choice(c) if nap else self.elsewhere(c)
            if self.friends and not nap and self.rnd.random() < 0.2:
                f = self.rnd.choice(self.friends)
                self.goal = min(c, key=lambda p: math.hypot(p[0] - f[0], p[1] - f[1]))
            gw.reset()
            self.trip = homing.Walk(grid, gw, self.goal, pose, now, self.log, self.shut)
        raw = self.trip.step(view, pose, speed, now, vel)
        if self.trip.phase == "there" or now > self.until + 20.0 and self.trip.tight is None:
            gw.reset()
            return None
        if self.trip.phase == "failed":
            self._shut(now)
            self.goal, self.trip, self.fails = None, None, self.fails + 1
            return "stop"
        return raw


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
