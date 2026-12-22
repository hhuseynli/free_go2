"""
Go back to the charger from anywhere on the map. Computes only; wander.py sends the motion.

Pad:    where the robot lay while it was really charging (map coordinates). The map drifts, so this only leads
        the robot to a spot in front of the pad. From there dock40 finds the tag and docks by it.
Homing: go (route over the whole map, GridWanderer walks it) -> face (turn to the tag) -> settle -> dock (dock40)
        -> home | failed. If the tag is not found it tries again from another spot.
"""
import json
import math
import os

import cv2
import numpy as np

from gridnav import R_PASS, R_TURN, RES, GridWanderer, wrap

TAG_AHEAD = 0.62                 # m, body centre on the pad -> tag
LOW_SOC = 25                     # %, wandering robot goes back by itself (user decision)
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
        if self.path:
            os.makedirs(os.path.dirname(self.path), exist_ok=True)
            with open(self.path + ".tmp", "w") as f:
                json.dump({"x": p[0], "y": p[1], "yaw": p[2], "src": src}, f)
            os.replace(self.path + ".tmp", self.path)

    def ahead(self, pose):
        """(how far behind the pad pose, how far to its left) the robot is."""
        dx, dy = self.pose[0] - pose[0], self.pose[1] - pose[1]
        c, s = math.cos(self.pose[2]), math.sin(self.pose[2])
        return c * dx + s * dy, s * dx - c * dy

    def spot(self, back, left):
        x, y, a = self.pose
        return x - back * math.cos(a) - left * math.sin(a), y - back * math.sin(a) + left * math.cos(a)


def route(grid, pose, spots, now):
    """Path over the whole map from the robot to the first reachable spot with room to turn: [(x, y), ...] or [].
    Only over floor it has seen. The map also holds false walls, some right across places the robot walked: where it
    walked before and is not near now, it may plan through them (at a high price). They are cleared, or prove real,
    when the LiDAR sees that place again; the local planner and check_cmd never drive into them."""
    occ = grid.occupied()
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
    for vx, vy, until in grid.virtual:
        a, b = grid.cell(vx, vy)
        if until > now and i0 <= a < i1 and j0 <= b < j1:
            occ[a - i0, b - j0] = True
    free = np.pad((~occ).astype(np.uint8), 1, "constant")            # outside the map is a wall
    dist = cv2.distanceTransform(free, cv2.DIST_L2, 5)[1:-1, 1:-1] * RES
    k = 2                                                            # plan on 10 cm cells, clearance from 5 cm ones
    d, known = dist[::k, ::k], grid.known[i0:i1, j0:j1][::k, ::k]
    r = ((cells[0][0] - i0) // k, (cells[0][1] - j0) // k)
    ii, jj = np.ogrid[:d.shape[0], :d.shape[1]]
    r2 = (ii - r[0]) ** 2 + (jj - r[1]) ** 2
    vi, vj = (i0 + ii * k) // grid.VISIT, (j0 + jj * k) // grid.VISIT
    walked = (grid.visit[vi, vj] > 0) & (r2 > 20 ** 2)                # 2 m: nearer, the current picture counts
    clear = known & (d >= R_PASS)
    trav = clear | walked | (r2 <= 9)                                 # the robot stands here, so it can leave
    cost = (1.0 + 4.0 * np.clip((0.65 - d) / (0.65 - R_PASS), 0, 1) ** 2 + 6.0 * (~clear & walked)).astype(np.float32)
    D = GridWanderer._dijkstra(trav, cost, [r])
    for c in cells[1:]:
        i, j = (c[0] - i0) // k, (c[1] - j0) // k
        if not (0 <= i < d.shape[0] and 0 <= j < d.shape[1]) or d[i, j] < R_TURN + 0.05 or not known[i, j] or not np.isfinite(D[i, j]):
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
    TRIES = 3
    BACK = (1.4, 1.9, 1.4)       # m behind the pad pose, per try
    SIDE = (0.0, 0.0, 0.5)
    CARROT = 2.2                 # m along the route handed to the local planner (its window is 3.5 m)
    REPLAN_S = 2.0
    NO_ROUTE_S = 20.0
    STALL_S = 45.0
    RETRY = ("Tag 0 not found", "Tag lost", "Unstable tag")

    def __init__(self, grid, gw, pad, now, log=print):
        self.grid, self.gw, self.pad, self.log = grid, gw, pad, log
        self.phase, self.result, self.info = "go", "", "Going back to the charger"
        self.tries = 0
        self.fresh = True            # the planner is reset by the control loop, not by the thread that asked
        self._enter("go", now)

    def active(self):
        return self.phase not in ("home", "failed")

    def _enter(self, phase, now):
        self.phase, self.since = phase, now
        if phase == "go":
            self.path, self.plan_t = [], -1e9
            self.routed = self.moved = now
            self.best = float("inf")
        self.log("[home] " + phase)

    def fail(self, why):
        if self.active():
            self.phase, self.result, self.info = "failed", why, why
            self.gw.reset()
            self.log("[home] " + why)
        return "stop"

    def _spots(self):
        b, s = self.BACK[self.tries], self.SIDE[self.tries]
        return [self.pad.spot(b + db, s + ds) for db, ds in ((0, 0), (0, .3), (0, -.3), (.3, 0), (-.2, 0), (.3, .5), (.3, -.5))]

    def _in_front(self, pose):
        back, left = self.pad.ahead(pose)
        if self.tries == 0 and 1.1 <= back <= 2.3 and abs(left) < 0.4:
            return True
        return bool(self.path) and math.hypot(self.path[-1][0] - pose[0], self.path[-1][1] - pose[1]) < 0.3

    def step(self, view, pose, speed, now, vel=None):
        """-> (vx, vy, wz) or "stop". phase "dock" means: standing in front of the pad, start docking now."""
        if self.fresh:
            self.fresh = False
            self.gw.reset()
        if self.phase == "go":
            if now - self.plan_t >= self.REPLAN_S:
                self.plan_t = now
                self.path = route(self.grid, pose, self._spots(), now)
            if self._in_front(pose):
                self.gw.reset()
                self._enter("face", now)
                return "stop"
            if not self.path:
                self.gw.fixed = None
                self.info = "Looking for a way back to the charger"
                return self.fail("No way back to the charger on the map") if now - self.routed > self.NO_ROUTE_S else "stop"
            self.routed = now
            near = min(range(len(self.path)), key=lambda i: math.hypot(self.path[i][0] - pose[0], self.path[i][1] - pose[1]))
            rest = self.path[near:]
            left = length(rest)
            if left < self.best - 0.2:
                self.best, self.moved = left, now
            if now - self.moved > self.STALL_S:
                return self.fail("Stuck on the way to the charger")
            acc, self.gw.fixed = 0.0, rest[-1]
            for a, b in zip(rest, rest[1:]):
                acc += math.hypot(b[0] - a[0], b[1] - a[1])
                if acc >= self.CARROT:
                    self.gw.fixed = b
                    break
            self.info = "Going back to the charger · %.1f m" % left
            return self.gw.step(view, pose, speed, now, vel)
        if self.phase in ("face", "settle"):
            x, y, a = self.pad.pose
            err = wrap(math.atan2(y + TAG_AHEAD * math.sin(a) - pose[1], x + TAG_AHEAD * math.cos(a) - pose[0]) - pose[2])
            self.info = "Facing the charger"
            if self.phase == "face":
                if abs(err) > math.radians(12) and now - self.since < 15.0:
                    return 0.0, 0.0, math.copysign(TURN, err)
                self._enter("settle", now)
            elif now - self.since >= 1.0:
                self._enter("dock", now)
        return "stop"

    def docked(self, dock_phase, dock_result, now):
        """The docking run ended."""
        if dock_phase == "docked":
            self.phase, self.result, self.info = "home", "On the charger", "On the charger"
        elif dock_result in self.RETRY and self.tries + 1 < self.TRIES:
            self.tries += 1
            self.log("[home] %s - trying from another spot (%d/%d)" % (dock_result, self.tries + 1, self.TRIES))
            self._enter("go", now)
        else:
            self.fail(dock_result or "Docking failed")
