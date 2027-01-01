"""
Go back to the charger from anywhere on the map. Computes only; wander.py sends the motion.

Pad:    where the robot lay while it was really charging (map coordinates). The map drifts, so this only leads
        the robot to a spot in front of the pad. From there dock40 finds the tag and docks by it.
Homing: go (route over the whole map, GridWanderer walks it) -> face (turn to the tag) -> settle -> dock (dock40)
        -> home | failed. If the tag is not found it tries again from another spot. Out of tries (someone stands at
        the pad): wait there, then start over. It gives up only after LIMIT_S.
"""
import json
import math
import os

import cv2
import numpy as np

import tight
from gridnav import HALF_W, R_CIRC, R_PASS, R_TURN, RES, GridWanderer, wrap

TAG_AHEAD = 0.62                 # m, body centre on the pad -> tag
LOW_SOC = 25                     # %, wandering robot goes back by itself (user decision)
ROOMS = (R_TURN + 0.05, R_CIRC + 0.01, 0.33)      # m to the nearest thing at the end of the route: best, just turns, only fits
TURN = 0.5                       # rad/s, less barely turns the Go2


class Pad:
    HOLD_S = 3.0                 # charging this long before the spot is trusted

    def __init__(self, path=None, log=print):
        self.path, self.log = path, log
        self.pose = self.src = None
        self.since = None

    def load(self):
        try:
            with open(self.path) as f:
                d = json.load(f)
            self.pose, self.src = (float(d["x"]), float(d["y"]), float(d["yaw"])), str(d["src"])
        except (OSError, ValueError, KeyError, TypeError):
            self.pose = self.src = None

    def move(self, pose, src):
        """The same charger in other map numbers."""
        self.pose, self.src, self.since = pose, src, None
        if pose is not None:
            self._save()

    def _save(self):
        if self.path and self.pose is not None:
            os.makedirs(os.path.dirname(self.path), exist_ok=True)
            with open(self.path + ".tmp", "w") as f:
                json.dump(dict(zip(("x", "y", "yaw"), self.pose), src=self.src), f)
            os.replace(self.path + ".tmp", self.path)

    def forget(self):
        self.pose = self.src = None
        if self.path and os.path.exists(self.path):
            os.remove(self.path)

    def learn(self, charging, pose, now):
        """Charging means it is on the pad: remember where that is."""
        if charging is not True or pose is None:
            self.since = None
            return
        if self.since is None:
            self.since = now
        if now - self.since < self.HOLD_S:
            return
        p, src = tuple(float(v) for v in pose[:3]), pose[3] if len(pose) > 3 else None
        if (self.pose is not None and src == self.src and math.hypot(p[0] - self.pose[0], p[1] - self.pose[1]) < 0.03
                and abs(wrap(p[2] - self.pose[2])) < 0.03):
            return
        self.pose, self.src = p, src
        self.log("Charger saved on the map: x %.2f, y %.2f" % p[:2])
        self._save()

    def ahead(self, pose):
        """(how far behind the pad pose, how far to its left) the robot is."""
        dx, dy = self.pose[0] - pose[0], self.pose[1] - pose[1]
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        return c * dx + s * dy, s * dx - c * dy

    def spot(self, back, left):
        x, y, a = self.pose
        return x - back * math.cos(a) - left * math.sin(a), y - back * math.sin(a) + left * math.cos(a)


SMALL = 0.2                  # m2 on the map: a person, a chair, a bag; not a wall
STRIP = 0.35                 # m from floor that it has seen well


def seen_well(known):
    """Most of the floor around it is seen too. Through glass and over walls the LiDAR leaves only dots."""
    return known & (cv2.blur(known.astype(np.float32), (7, 7)) > 0.6)


def route(grid, pose, spots, now, shut=(), hope=False):
    """Path over the whole map from the robot to the first reachable spot with room to turn: [(x, y), ...] or [].
    Only over floor it has seen. The map also holds false specks, often in doorways the robot walked through: where it
    walked before it may plan through them (at a high price). They are cleared, or prove real, when the LiDAR sees
    that place again; the local planner and check_cmd never drive into them.
    hope: also through small things that may be gone (never into them: he looks when he gets there) and over floor it has not seen, at a high price: a doorway often has a strip that nobody has looked at yet. He sees when he gets there."""
    occ = grid.blocked()
    ks, js = np.where(grid.known.any(1))[0], np.where(grid.known.any(0))[0]
    if grid.ox is None or not len(ks):
        return []
    cells = [grid.cell(pose[0], pose[1])] + [grid.cell(*p) for p in spots]
    m = 20
    i0 = max(min([ks[0]] + [c[0] for c in cells]) - m, 0)
    i1 = min(max([ks[-1]] + [c[0] for c in cells]) + m, grid.n)
    j0 = max(min([js[0]] + [c[1] for c in cells]) - m, 0)
    j1 = min(max([js[-1]] + [c[1] for c in cells]) + m, grid.n)
    occ = occ[i0:i1, j0:j1].copy()
    small = None
    if hope:                                                         # somebody stood there, or a chair did: go and look whether they still do
        _, lab, st, _ = cv2.connectedComponentsWithStats(occ.astype(np.uint8), connectivity=8)
        small = (st[:, cv2.CC_STAT_AREA] * RES ** 2 < SMALL)[lab] & occ
        occ &= ~small
    for vx, vy, until, *_ in grid.virtual:
        a, b = grid.cell(vx, vy)
        if until > now and i0 <= a < i1 and j0 <= b < j1:
            occ[a - i0, b - j0] = True
    free = np.pad((~occ).astype(np.uint8), 1, "constant")            # outside the map is a wall
    dist = cv2.distanceTransform(free, cv2.DIST_L2, 5)[1:-1, 1:-1] * RES
    dist = grid.thinner(dist, grid.ox + i0 * RES, grid.oy + j0 * RES)
    k = 2                                                            # plan on 10 cm cells, clearance from 5 cm ones
    d, known = dist[::k, ::k], grid.known[i0:i1, j0:j1][::k, ::k]
    r = ((cells[0][0] - i0) // k, (cells[0][1] - j0) // k)
    ii, jj = np.ogrid[:d.shape[0], :d.shape[1]]
    r2 = (ii - r[0]) ** 2 + (jj - r[1]) ** 2
    vi, vj = (i0 + ii * k) // grid.VISIT, (j0 + jj * k) // grid.VISIT
    walked = grid.visit[vi, vj] > 0
    clear = known & (d >= R_PASS)
    for x, y, until in shut:                                          # it tried: does not fit through, walked there or not
        if until > now:
            a, b = grid.cell(x, y)
            near = (ii - (a - i0) // k) ** 2 + (jj - (b - j0) // k) ** 2 <= 9
            clear, walked = clear & ~near, walked & ~near
    maybe = False
    if hope:                                                          # only a narrow strip between two seen floors, not the scattered dots outside the building
        sure = seen_well(grid.known[i0:i1, j0:j1])[::k, ::k]
        maybe = ~known & (d >= R_PASS) & (cv2.distanceTransform((~sure).astype(np.uint8), cv2.DIST_L2, 5) * RES * k <= STRIP)
        clear = clear & (sure | (r2 <= 9))
    trav = clear | walked | maybe | (r2 <= 9)                                 # the robot stands here, so it can leave
    cost = (1.0 + 4.0 * np.clip((0.65 - d) / (0.65 - R_PASS), 0, 1) ** 2 + 6.0 * (~clear & walked) + 4.0 * maybe).astype(np.float32)
    if small is not None and small.any():
        cost += 12.0 * (cv2.distanceTransform((~small).astype(np.uint8), cv2.DIST_L2, 5)[::k, ::k] * RES < R_PASS)
    D = GridWanderer._dijkstra(trav, cost, [r])
    for c, room in [(c, room) for room in ROOMS for c in cells[1:]]:       # rather a tight spot than no way back
        i, j = (c[0] - i0) // k, (c[1] - j0) // k
        if not (0 <= i < d.shape[0] and 0 <= j < d.shape[1]) or d[i, j] < room or not known[i, j] or not np.isfinite(D[i, j]):
            continue
        out = []
        while True:
            out.append((grid.ox + (i0 + i * k + 0.5) * RES, grid.oy + (j0 + j * k + 0.5) * RES))
            w = D[max(i - 1, 0):i + 2, max(j - 1, 0):j + 2]
            a, b = np.unravel_index(int(np.argmin(w)), w.shape)
            ni, nj = max(i - 1, 0) + int(a), max(j - 1, 0) + int(b)
            if D[ni, nj] >= D[i, j]:
                return out[::-1]
            i, j = ni, nj
    return []


def length(path):
    return sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(path, path[1:]))


class Homing:
    TRIES = 5
    BACK = (1.4, 1.9, 1.4, 1.4, 2.3)       # m behind the pad pose, per try
    SIDE = (0.0, 0.0, 0.5, -0.5, 0.0)
    WIDE = 2                               # after so many of these
    EXPLORE_S, EXPLORES = 12.0, 6          # no way back / stuck: wander a bit, which also refreshes the map, then retry
    CARROT = 2.2                 # m along the route handed to the local planner (its window is 3.5 m)
    REPLAN_S = 2.0
    NO_ROUTE_S = 14.0            # one full turn on the spot
    STALL_S = 25.0
    TIGHT_S, TIGHTS = 12.0, 4    # no closer for so long: a careful manoeuvre (tight.py), at most so many in a row
    TOUCH_S = 30.0           # so long he remembers where he touched something
    PUSH_S = tight.Wedge.PUSH_S            # s of pushing without moving before he lets go
    LAST_AIR = None
    MARGINS, AIR = tight.MARGINS, 0.0      # m of air in a careful manoeuvre: home he squeezes through all that fits
    tight = None                 # the manoeuvre in progress
    GAP_S, SHUT_S = 45.0, 300.0  # no closer for so long, also with backing out: that gap is too tight, take another way
    RETRY = ("Tag 0 not found", "Tag lost", "Unstable tag", "Path blocked", "No room to turn", "Cannot move that way",
             "Cannot measure", "Turn stalled", "Sidestep stalled", "Could not line up", "No progress", "Too close",
             "Docking timed out", "Drifted", "On the pad but", "Cannot stop", "Could not confirm", "Turn ", "Reposition", "No clear path", "Turning path",
             "Remote active or obstacle near pad")
    FACE_STALL_S = 4.0
    WAITS = (30.0, 60.0, 120.0, 300.0)      # s, before starting over; then always the last one
    LIMIT_S = 3600.0             # s after the start it does not start over any more
    # The code on the charger, seen on the way. What he sees counts more than the map, which can be wrong (2026-12-28, after a fall:
    # it was 1.5 m in front of him and he turned away from it, because the map had the charger somewhere else)
    SEE_M, SEE_SIDE, SEE_DEG = 2.4, 1.2, 38.0      # from no further, no more to the side of its line and no more aslant: dock from here
    SEE_S, MARK_S = 0.35, 90.0                     # s in view before that; s its place stays good without seeing it again

    def __init__(self, grid, gw, pad, now, log=print):
        self.grid, self.gw, self.pad, self.log = grid, gw, pad, log
        self.phase, self.result, self.info = "go", "", "Going back to the charger"
        self.tries, self.tried, self.at = 0, [], None
        self.explores = 0
        self.touched, self.touches, self.narrow = -1e9, 0, None            # pushed against something in a narrow place; where
        self.rounds, self.began = 0, now
        self.spots = []                         # where he touched something
        self.wedge, self.loosening = tight.Wedge(self.PUSH_S), False
        self.shut = []               # [(x, y, until)]: gaps it could not get through
        self.face_dir = 0
        self.fresh = True            # the planner is reset by the control loop, not by the thread that asked
        self.mark = self.seen_t = None                 # (x, y, when): the code on the map as last seen; in view since
        self.side = 1                                  # to which side it was: docking looks there first
        self._enter("go", now)

    def active(self):
        return self.phase not in ("home", "failed")

    def _enter(self, phase, now):
        self.phase, self.since = phase, now
        if phase == "go":
            self.path, self.plan_t = [], -1e9
            self.routed = self.moved = now
            self.nearer, self.nearest = now, float("inf")
            self.tight, self.tights, self.tight_t = None, 0, now
        self.best = float("inf")     # way left (go) or angle left (face)
        self.log("[home] " + phase)

    def fail(self, why):
        if self.active():
            self.phase, self.result, self.info = "failed", why, why
            self.gw.reset()
            self.log("[home] " + why)
        return "stop"

    def _spots(self):
        """Places in front of the pad, best first; not where it already failed."""
        b, s = self.BACK[self.tries], self.SIDE[self.tries]
        c = sorted(((k * .15, m * .15) for k in range(8, 19) for m in range(-6, 7)),      # 1.2-2.7 m back, 0.9 m aside
                   key=lambda p: abs(p[0] - b) + abs(p[1] - s))
        pad = self._pad()
        if self.explores >= self.WIDE:          # no way to any of them, more than once: the map may be wrong. Then anywhere near it, and look for the code there
            c += sorted(((k * .3, m * .3) for k in range(-3, 10) for m in range(-9, 10) if abs(m) > 3 or not 4 <= k <= 8),
                        key=lambda p: math.hypot(p[0] - 1.4, p[1]))
        return [p for p in (pad.spot(*q) for q in c)
                if all(math.hypot(p[0] - t[0], p[1] - t[1]) > 0.4 for t in self.tried)]

    def _route(self, pose, now, shut):
        return route(self.grid, pose, self._spots(), now, shut)

    def _explore(self, why, now):
        if self.explores >= self.EXPLORES:
            return self._wait(why, now)
        self.explores += 1
        self.log("[home] %s - wandering a bit, then trying again (%d/%d)" % (why, self.explores, self.EXPLORES))
        self.gw.reset()
        self._enter("explore", now)
        return "stop"

    def _wait(self, why, now):
        """Out of tries: stand still for a while, then start over from the beginning."""
        pause = self.WAITS[min(self.rounds, len(self.WAITS) - 1)]
        if now + pause - self.began > self.LIMIT_S:
            return self.fail(why)
        self.rounds += 1
        self.tries, self.tried, self.explores = 0, [], 0
        self.why, self.until = why, now + pause
        self.log("[home] %s - waiting %.0f s, then starting over (round %d)" % (why, pause, self.rounds))
        self.gw.reset()
        self._enter("wait", now)
        return "stop"

    def waited(self, ready, now):
        """Phase wait, every step. ready: LiDAR and map position are there."""
        self.info = "%s. Next try in %.0f s" % (self.why, max(self.until - now, 0.0))
        if ready and now >= self.until:
            self._enter("go", now)

    def _next(self, why, now):
        if self.tries + 1 >= self.TRIES:
            return self._wait(why, now)
        self.tries += 1
        if self.at is not None:
            self.tried.append(self.at)
        self.log("[home] %s - trying from another spot (%d/%d)" % (why, self.tries + 1, self.TRIES))
        self._enter("go", now)
        return "stop"

    def _pad(self):
        """The charger: where the map has it, moved to where its code was seen."""
        if self.mark is None:
            return self.pad
        p, a = Pad(), self.pad.pose[2]
        p.pose = self.mark[0] - TAG_AHEAD * math.cos(a), self.mark[1] - TAG_AHEAD * math.sin(a), a
        return p

    def _sight(self, tag, pose, now):
        """tag: (forward, left, m to the side of its line, deg aslant) from the body centre, or None. -> True: dock from here."""
        if self.mark is not None and now - self.mark[2] > self.MARK_S:
            self.mark = None
        if tag is None:
            self.seen_t = None
            return False
        x, y, side, slant = tag
        c, s = math.cos(pose[2]), math.sin(pose[2])
        self.mark, self.side = (pose[0] + c * x - s * y, pose[1] + s * x + c * y, now), 1 if y >= 0 else -1
        if (math.hypot(x, y) > self.SEE_M or abs(side) > self.SEE_SIDE or abs(slant) > self.SEE_DEG or self.tight is not None
                or any(math.hypot(pose[0] - t[0], pose[1] - t[1]) < 0.4 for t in self.tried)):      # from here it did not work
            self.seen_t = None
            return False
        if self.seen_t is None:
            self.seen_t = now
        return now - self.seen_t >= self.SEE_S

    def _touched(self, pose, now, view=None):
        """view: he pushes now, so he learns where it is. The next plan goes a hand's width past it, not against it again (simulated: 89 times)."""
        self.narrow = pose[:2]
        if now - self.touched > 8.0:                    # the same one may be told twice
            self.touches += 1
            self.touched = now
        at = tight.contact(view, pose, self.gw.sent) if view is not None else None
        if at is not None:
            if any(math.hypot(at[0] - q[0], at[1] - q[1]) < 0.3 for q in self.spots):      # once can be a person, or a way that works the next time
                self.grid.add_virtual([at], now, self.TOUCH_S)
            self.spots = (self.spots + [at])[-10:]

    def _in_front(self, view, pose):
        back, left = self._pad().ahead(pose)
        room = float(view.dist_at(np.array(pose[0]), np.array(pose[1])))
        if self.tries == 0 and 1.1 <= back <= 2.3 and abs(left) < 0.4 and room >= R_TURN + 0.03:
            return True
        return bool(self.path) and math.hypot(self.path[-1][0] - pose[0], self.path[-1][1] - pose[1]) < (
            0.3 if room >= R_TURN + 0.03 else 0.12)

    def _squeeze(self, view, pose, now):
        """Through a tight place: plan with place and heading, then walk that plan."""
        if isinstance(self.tight, list):
            rest, goal = self.tight, None
            self.tight = None
            for p in rest:                                                    # as far as it sees, with room to turn there
                d = math.hypot(p[0] - pose[0], p[1] - pose[1])
                if d > 1.5:
                    break
                if d > 0.5 and float(view.dist_at(np.array(p[0]), np.array(p[1]))) >= HALF_W + 0.05:
                    goal = p
            path = tight.plan(view, pose, goal, margins=self.MARGINS) if goal is not None else []
            self.log("[home] tight place: %s" % ("careful manoeuvre, %d steps" % len(path) if path else "no way found"))
            if not path:
                if self.LAST_AIR is not None:
                    self.MARGINS, self.AIR = tight.MARGINS, self.LAST_AIR
                return "stop"
            self.tight = tight.Follow(path, now, self.AIR)
        cmd = self.tight.step(view, pose, now, self.gw.sent)
        self.info = "Careful manoeuvre through a tight place"
        if isinstance(cmd, str):
            self.log("[home] manoeuvre " + cmd)
            if cmd == "touch":
                self._touched(pose, now, view)
            self.tight, self.path, self.plan_t = None, [], -1e9
            self.gw.reset()
            self.tight_t = now if cmd == "done" else now - self.TIGHT_S + 2.0       # stuck: plan anew from here
            self.nearer = self.moved = now
            if self.AIR and cmd != "touch" and self.tights < self.TIGHTS:
                if cmd == "stuck" and self.LAST_AIR is not None:
                    self.MARGINS, self.AIR = tight.MARGINS, self.LAST_AIR
                if float(view.dist_at(np.array(pose[0]), np.array(pose[1]))) < R_TURN:       # still in the gap: normal walking would back all the way out again
                    self.tight_t = now - self.TIGHT_S - 0.1
            return "stop"
        return cmd

    def step(self, view, pose, speed, now, vel=None, tag=None):
        """-> (vx, vy, wz) or "stop". phase "dock" means: standing in front of the pad, start docking now. tag: see _sight."""
        if self.fresh:
            self.fresh = False
            self.gw.reset()
        self.at = pose[:2]
        if self._sight(tag, pose, now):
            self.log("[home] I see the code, %.1f m away: docking from here" % math.hypot(tag[0], tag[1]))
            self.gw.reset()
            self._enter("dock", now)
            return "stop"
        if self.phase in ("go", "explore"):
            loose = self.wedge.step(pose, self.gw.sent, now)
            if isinstance(loose, str):
                self.loosening = False
                self.log("[home] caught on something: " + ("loose again" if loose == "free" else "cannot get loose"))
                self.tight, self.plan_t = None, -1e9
                self._touched(pose, now)
                self.gw.reset()
                return "stop"
            if loose is not None:
                if not self.loosening:
                    self._touched(pose, now, view)
                self.loosening = True
                self.info = "Caught on something - getting loose"
                return loose
        if self.phase == "go" and self.tight is not None:
            return self._squeeze(view, pose, now)
        if self.phase == "go":
            if now - self.plan_t >= self.REPLAN_S:
                self.plan_t = now
                self.path = self._route(pose, now, self.shut)
            if self._in_front(view, pose):
                self.gw.reset()
                self._enter("face", now)
                return "stop"
            if not self.path:
                self.gw.fixed = None
                self.info = "Looking around for a way back to the charger"
                if now - self.routed > self.NO_ROUTE_S:
                    return self._explore("No way back to the charger on the map", now)
                if self.gw.esc is not None or float(view.dist_at(np.array(pose[0]), np.array(pose[1]))) < R_TURN:
                    return self.gw.step(view, pose, speed, now, vel)      # no room to turn: just get out of here
                return 0.0, 0.0, TURN            # the LiDAR is blind behind: turning clears old specks there
            self.routed = now
            near = min(range(len(self.path)), key=lambda i: math.hypot(self.path[i][0] - pose[0], self.path[i][1] - pose[1]))
            rest = self.path[near:]
            left = length(rest)
            if left < self.best - 0.2 or self.gw.esc is not None:         # getting out of a tight place takes its time
                self.best, self.moved = left, now
            if left < self.nearest - 0.2:
                self.nearest, self.nearer = left, now
                self.tights, self.tight_t = 0, now
            elif now - self.tight_t > self.TIGHT_S and self.tights < self.TIGHTS:
                self.tight_t, self.tights = now, self.tights + 1
                self.tight = rest                           # stand still first, plan in the next step
                return "stop"
            if now - self.nearer > self.GAP_S:
                q = [p for p in rest if 0.45 < math.hypot(p[0] - pose[0], p[1] - pose[1]) < 1.6] or rest[-1:]
                d = view.dist_at(np.array([p[0] for p in q]), np.array([p[1] for p in q]))
                q = q[int(np.argmin(d))]
                shut = self.shut + [(q[0], q[1], now + self.SHUT_S)]
                self.narrow = q
                if not self._route(pose, now, shut):          # the only way: a new run-up, not a closed door
                    return self._explore("Cannot get through at %.1f, %.1f" % (q[0], q[1]), now)
                self.log("[home] cannot get through at %.1f, %.1f - looking for another way" % (q[0], q[1]))
                self.grid.add_virtual([q], now, self.SHUT_S)
                self.shut = shut
                self.gw.reset()
                self._enter("go", now)
                return "stop"
            if now - self.moved > self.STALL_S:
                return self._explore("Stuck on the way to the charger", now)
            acc, self.gw.fixed = 0.0, rest[-1]
            for a, b in zip(rest, rest[1:]):
                acc += math.hypot(b[0] - a[0], b[1] - a[1])
                if acc >= self.CARROT:
                    self.gw.fixed = b
                    break
            self.info = "Going back to the charger · %.1f m" % left
            return self.gw.step(view, pose, speed, now, vel)
        if self.phase == "explore":
            self.info = "Finding another way back to the charger"
            if now - self.since > (60.0 if any(q[2] > now for q in self.shut) else self.EXPLORE_S):      # it needs a way it does not know yet
                self.gw.reset()
                self._enter("go", now)
                return "stop"
            return self.gw.step(view, pose, speed, now, vel)
        if self.phase in ("face", "settle"):
            x, y, a = self._pad().pose
            err = wrap(math.atan2(y + TAG_AHEAD * math.sin(a) - pose[1], x + TAG_AHEAD * math.cos(a) - pose[0]) - pose[2])
            self.info = "Facing the charger"
            if self.phase == "face":
                if abs(err) > math.radians(12):
                    if self.best == float("inf"):
                        self.face_dir, self.best, self.flipped = math.copysign(1.0, err), pose[2], False
                    if abs(wrap(pose[2] - self.best)) > 0.09:
                        self.best, self.moved = pose[2], now
                    if now - self.moved > self.FACE_STALL_S / 2:      # blocked on this side: the long way round
                        if self.flipped:
                            return self._next("No room to turn here", now)
                        self.flipped, self.face_dir, self.moved = True, -self.face_dir, now
                    if now - self.since < 30.0:
                        return 0.0, 0.0, self.face_dir * TURN
                self._enter("settle", now)
            elif now - self.since >= 1.0:
                self._enter("dock", now)
        return "stop"

    def docked(self, dock_phase, dock_result, now):
        """The docking run ended."""
        if dock_phase == "docked":
            self.phase, self.result, self.info = "home", "On the charger", "On the charger"
        elif dock_result.startswith(self.RETRY):
            self._next(dock_result, now)
        else:
            self.fail(dock_result or "Docking failed")


class Goto(Homing):
    """To a place that somebody tapped on the map: the same way of walking as home, but there he just stands."""
    AT_M, NEAR_M = 0.35, 0.5         # there; the place itself may be taken: next to it is good enough
    EXPLORES = 2
    PUSH_S = 2.0
    GIVE_UP = 5              # touches: from the second one on he knows where it is and tries another way
    TIGHT_S, TIGHTS = 6.0, 8
    LAST_AIR = 0.001                 # after he got stuck: somebody wants him there, so all that fits, as on the way home
    MARGINS, AIR = (0.07, 0.05), 0.02     # no trip that has to be: a gap that is too narrow stays unused

    def __init__(self, grid, gw, xy, src, now, log=print):
        pad = Pad()                  # no charger: only says in which numbers the map is
        pad.src = src
        self.goal = float(xy[0]), float(xy[1])
        super().__init__(grid, gw, pad, now, log)
        self.info = "Walking there"

    def active(self):
        return self.phase not in ("there", "failed")

    def _spots(self):
        r = range(-5, 6)
        c = sorted(((i * .1, j * .1) for i in r for j in r if math.hypot(i, j) * .1 <= self.NEAR_M), key=lambda p: math.hypot(*p))
        return [(self.goal[0] + x, self.goal[1] + y) for x, y in c]

    def reach(self, pose, now):
        """Can he stand there at all? If he knows no way now, he looks round first: somebody may stand in the doorway."""
        g = self.grid
        if g.ox is None:
            return False
        v = [g.cell(*q) for q in self._spots()]
        v = [(i, j) for i, j in v if 0 <= i < g.n and 0 <= j < g.n and g.known[i, j]]
        if not v:
            return False
        i0, i1, j0, j1 = min(i for i, _ in v) - 10, max(i for i, _ in v) + 11, min(j for _, j in v) - 10, max(j for _, j in v) + 11
        i0, j0 = max(i0, 0), max(j0, 0)
        d = cv2.distanceTransform((~g.blocked()[i0:i1, j0:j1]).astype(np.uint8), cv2.DIST_L2, 5) * RES
        d = g.thinner(d, g.ox + i0 * RES, g.oy + j0 * RES)
        return max(float(d[i - i0, j - j0]) for i, j in v) >= min(ROOMS)

    def _route(self, pose, now, shut):
        return route(self.grid, pose, self._spots(), now, shut) or route(self.grid, pose, self._spots(), now, shut, hope=True)

    def _sight(self, tag, pose, now):
        return False

    def _in_front(self, view, pose):
        return False

    def _explore(self, why, now):
        if self.explores >= (1 if why.startswith("No way") else self.EXPLORES):
            return self.fail("He cannot get there")
        return super()._explore(why, now)

    def step(self, view, pose, speed, now, vel=None, tag=None):
        end = self.path[-1] if self.path else self.goal
        if self.phase == "go" and self.path and math.hypot(end[0] - pose[0], end[1] - pose[1]) < self.AT_M:
            self.phase, self.result, self.info = "there", "There", "There"
            self.gw.reset()
            self.log("[goto] there")
            return "stop"
        if self.touches >= self.GIVE_UP and self.phase == "go" and self.tight is None:         # not again and again against the same door frame
            return self.fail("It is too narrow for him there")
        out = super().step(view, pose, speed, now, vel)
        self.info = self.info.replace("Going back to the charger", "Walking there").replace("way back to the charger", "way there")
        return out


class Walk(Goto):
    """To a place of his own choice, on a stroll. Before 6.0 strolls had no careful manoeuvre for narrow places: in front of a doorway he went
    to and fro until the time was up, and stayed in the rooms that he knew (the owner, 2026-12-28)."""
    AT_M, EXPLORES, LAST_AIR = 0.35, 0, None

    def __init__(self, grid, gw, xy, pose, now, log=print, shut=()):
        super().__init__(grid, gw, xy, pose[3] if len(pose) > 3 else None, now, lambda m: log(m.replace("[home]", "[stroll]")) if "tight" in m or "caught" in m else None)
        self.last, self.shut = now, list(shut)

    def step(self, view, pose, speed, now, vel=None, tag=None):
        if now - self.last > 1.0 and self.active():          # he did something else meanwhile: that is not "no progress"
            self._enter("go", now)
        self.last = now
        return super().step(view, pose, speed, now, vel)

    def _explore(self, why, now):
        return self.fail("He cannot get there")
