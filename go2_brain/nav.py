"""
Navigation: obstacle map (LiDAR + camera), free wandering, following a person, safety filter.
Coordinates: X forward, Y left (from the body centre), Z height above the floor. Angle: positive = left.
"""
import math
import random

import numpy as np

ROBOT_HALF_LEN = 0.36   # body centre to nose/tail (Go2 0.70 m + 1 cm)
ROBOT_HALF_W = 0.19     # Go2 width 0.31 m + leg swing
CORRIDOR = ROBOT_HALF_W + 0.05   # half width of the motion corridor: a 0.5 m passage counts as "open" (Go2 width 0.31 m)
OBS_MIN_H, OBS_MAX_H = 0.10, 0.75
MAX_R = 5.0


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Obstacles:
    def __init__(self, lidar_pts=None, cam_pts=None):
        """lidar_pts: in body coordinates (Z from the body), cam_pts: Z from the floor."""
        sets = []
        self.ground_z = None
        self.has_lidar = lidar_pts is not None and len(lidar_pts) > 0
        self.has_cam = cam_pts is not None and len(cam_pts) > 0
        if self.has_lidar:
            p = lidar_pts
            r = np.hypot(p[:, 0], p[:, 1])
            near = p[(r > 0.5) & (r < 2.5), 2]
            if near.size > 50:
                # floor = median of the lowest band (the 5th percentile takes the low side of the noise)
                lo = np.percentile(near, 5)
                self.ground_z = float(np.median(near[near < lo + 0.08]))
            else:
                self.ground_z = -0.32
            q = p.copy()
            q[:, 2] -= self.ground_z
            sets.append(q)
        if self.has_cam:
            sets.append(cam_pts)
        pts = np.concatenate(sets) if sets else np.zeros((0, 3), np.float32)
        # the robot's own body/legs (ROBOT_HALF_* are already larger than the Go2) - anything outside is an obstacle,
        # or the planner would not see obstacles close to the body
        body = (np.abs(pts[:, 0]) < ROBOT_HALF_LEN) & (np.abs(pts[:, 1]) < ROBOT_HALF_W)
        keep = (pts[:, 2] > OBS_MIN_H) & (pts[:, 2] < OBS_MAX_H) & ~body
        self.xy = pts[keep, :2]
        # Sets are concatenated LiDAR first, then camera. Points added later
        # must never be treated as station camera returns.
        n_raw = len(lidar_pts) if self.has_lidar else 0
        self.camera_rows = slice(int(np.count_nonzero(keep[:n_raw])), len(self.xy))
        # LiDAR coverage: which directions are seen at all (any height, floor included).
        # The Go2's L1 LiDAR hardly sees behind the body - an unseen direction must not count as "free".
        self._cov_ang = np.zeros(0, np.float32)
        if self.has_lidar:
            r = np.hypot(lidar_pts[:, 0], lidar_pts[:, 1])
            sel = (r > 0.4) & (r < 2.5)
            self._cov_ang = np.arctan2(lidar_pts[sel, 1], lidar_pts[sel, 0])
        self.n_lidar = int(len(lidar_pts)) if self.has_lidar else 0
        self.n_cam = int(len(cam_pts)) if self.has_cam else 0
        self._cache = {}
        self._solid = None

    def clearance(self, angles):
        """Free distance along a robot-wide corridor in each direction (from the edge of the body)."""
        angles = np.atleast_1d(np.asarray(angles, np.float32))
        if len(self.xy) == 0:
            return np.full(angles.shape, MAX_R, np.float32)
        c, s = np.cos(angles)[:, None], np.sin(angles)[:, None]
        x, y = self.xy[:, 0][None], self.xy[:, 1][None]
        fwd = x * c + y * s
        lat = -x * s + y * c
        d = np.where((np.abs(lat) < CORRIDOR) & (fwd > 0), fwd, MAX_R).min(1)
        # the body length is taken off forwards/backwards, the width sideways
        edge = np.abs(np.cos(angles)) * ROBOT_HALF_LEN + np.abs(np.sin(angles)) * ROBOT_HALF_W
        return np.maximum(d - edge, 0.0)

    def solid(self):
        """The same without lone points: a thing gives several points close together, noise does not."""
        if self._solid is None:
            o = Obstacles()
            o.has_lidar, o.has_cam, o._cov_ang, o.ground_z = self.has_lidar, self.has_cam, self._cov_ang, self.ground_z
            p = self.xy[(self.xy[:, 0] > 0) & (np.abs(self.xy).max(1) < 2.0)]
            if len(p):
                d = np.hypot(p[:, None, 0] - p[None, :, 0], p[:, None, 1] - p[None, :, 1]) if len(p) < 700 else None
                o.xy = p if d is None else p[((d < 0.12).sum(1) >= 3) | (p[:, 0] < ROBOT_HALF_LEN + 0.25)]   # right at its nose every point counts
            self._solid = o
        return self._solid

    def clear(self, angle):
        key = round(float(angle), 3)
        if key not in self._cache:
            self._cache[key] = float(self.clearance([angle])[0])
        return self._cache[key]

    MIN_SEEN = 300  # fewer LiDAR points than this in the sector: the direction is "not seen"

    def add_points(self, xy):
        """Extra obstacle points (e.g. from memory - for the sides the LiDAR does not see now)."""
        if len(xy):
            self.xy = np.concatenate([self.xy, np.asarray(xy, np.float32)])
            self._cache = {}

    def seen_mask(self, angles):
        """For every angle: does the LiDAR see that direction (±30°)? (fast version of seen() for many)"""
        angles = np.asarray(angles, np.float32)
        if self._cov_ang.size == 0:
            return np.zeros(angles.shape, bool)
        hist, _ = np.histogram(self._cov_ang, bins=36, range=(-math.pi, math.pi))   # 10° bins
        win = sum(np.roll(hist, k) for k in range(-3, 4))                            # ±30° window
        idx = ((angles + math.pi) / (2 * math.pi) * 36).astype(int) % 36
        return win[idx] >= self.MIN_SEEN

    def seen(self, angle, half=math.radians(30)):
        """Does the LiDAR see enough of this direction?"""
        if self._cov_ang.size == 0:
            return False
        diff = np.abs((self._cov_ang - angle + math.pi) % (2 * math.pi) - math.pi)
        return int((diff < half).sum()) >= self.MIN_SEEN


# =============================================================================
# Safety filter - EVERY autonomous command goes through here
# =============================================================================
STOP_DIST = 0.15   # closer than this to the edge of the body - moving in that direction is forbidden


def slow_dist(v):
    """The slow-down zone depends on speed: 0.3 m/s -> 0.69 m, 0.8 m/s -> 1.09 m."""
    return STOP_DIST + 0.3 + 0.8 * abs(v)


def speed_factor(clear, v):
    """0..1: speed factor from the free distance to the obstacle (clear) and the speed (v)."""
    return min(max((clear - STOP_DIST) / (slow_dist(v) - STOP_DIST), 0.0), 1.0)


def rotation_free(obs, direction, angle=0.3):
    """Turning 'angle' radians on the spot to 'direction' (+1 left, -1 right): do the body's corners stay clear?
    When the robot turns +a the points turn -a in the body frame; steps in between are checked too."""
    if len(obs.xy) == 0:
        return True
    r = np.hypot(obs.xy[:, 0], obs.xy[:, 1])
    p = obs.xy[r < math.hypot(ROBOT_HALF_LEN, ROBOT_HALF_W) + 0.05]
    if len(p) == 0:
        return True
    for a in np.linspace(angle / 3, angle, 3):
        c, s = math.cos(-direction * a), math.sin(-direction * a)
        x, y = c * p[:, 0] - s * p[:, 1], s * p[:, 0] + c * p[:, 1]
        if ((np.abs(x) < ROBOT_HALF_LEN) & (np.abs(y) < ROBOT_HALF_W)).any():
            return False
    return True


def translate_free(obs, angle, dist):
    """Body sliding straight 'dist' m towards 'angle' (no turn): does it stay clear? (the whole swept body)"""
    if len(obs.xy) == 0:
        return True
    r = np.hypot(obs.xy[:, 0], obs.xy[:, 1])
    p = obs.xy[r < math.hypot(ROBOT_HALF_LEN, ROBOT_HALF_W) + dist + 0.05]
    if len(p) == 0:
        return True
    for d in np.linspace(dist / 4, dist, 4):
        x, y = p[:, 0] - d * math.cos(angle), p[:, 1] - d * math.sin(angle)
        if ((np.abs(x) < ROBOT_HALF_LEN) & (np.abs(y) < ROBOT_HALF_W)).any():
            return False
    return True


def safety_filter(cmd, obs, keep_arc=False, rear_known=False):
    """keep_arc=True: when the forward speed is cut the turn is cut in the same ratio - the arc's shape (the path the
    planner checked) stays the same. False (following a person): the turn is kept so the robot goes on facing the target.
    rear_known=True: the robot backs up along its own trail - the way is known although the LiDAR does not see behind
    (obstacles behind were added to obs from memory and are still checked)."""
    vx, vy, wz = cmd
    vx0 = vx
    notes = []
    if not obs.has_lidar and not obs.has_cam:
        return (0.0, 0.0, 0.0), ["no sensor - stopped"]

    def limit(v, angle, need_lidar=False):
        if v == 0:
            return 0.0
        if need_lidar and not obs.has_lidar:
            notes.append("no LiDAR - no moving back/sideways")
            return 0.0
        if need_lidar and not obs.seen(angle):
            notes.append("cannot see that side (LiDAR blind zone) - no moving there")
            return 0.0
        c = obs.clear(angle)
        k = speed_factor(c, v)
        if k < 1.0:
            notes.append(f"obstacle {c:.2f} m")
        return v * k

    # forward: when turning, look for free space in the direction of motion ~0.6 s ahead (along the arc)
    fwd = max(-math.pi / 2, min(math.pi / 2, wz * 0.6))
    if vx > 0:
        vx = limit(vx, fwd)
    elif not rear_known:
        vx = limit(vx, math.pi, need_lidar=True)
    # rear_known: the planner checked the reverse arc with the exact body; here no wide corridor, only the sweep of
    # the body below (standing slightly askew in a narrow passage the corridor hit the wall and cut the backing up)
    vy = limit(vy, math.pi / 2, True) if vy > 0 else limit(vy, -math.pi / 2, True)
    if keep_arc and vx0 > 0.05:
        wz *= vx / vx0
    # sideways/back: not a corridor, the area swept by the whole body (corners too) is checked
    if vy != 0.0 and not translate_free(obs, math.copysign(math.pi / 2, vy), abs(vy) * 0.6 + 0.05):
        notes.append("narrow at the side")
        vy = 0.0
    if vx < 0.0 and not translate_free(obs, math.pi, abs(vx) * 0.6 + 0.05):
        vx = 0.0
    # turning on the spot: forbidden towards a side where something is in the area swept by the body's corners.
    # (The turn is not cut here while moving: the planner checks the arc. Cutting the turn and keeping
    #  the speed would take the robot straight into the very obstacle it is turning away from.)
    if abs(wz) > 0.01 and abs(vx) < 0.05 and not rotation_free(obs, math.copysign(1.0, wz), 0.45):
        notes.append("no room to turn (a corner would hit)")
        wz = 0.0
    return (vx, vy, wz), notes


def dock_filter(cmd, obs, tag_dist=None, station_clearance=None, side_mapped=False):
    """safety_filter for docking. The only exception: the wall carrying the tag may be approached without the
    usual slowing down (that would stall the robot before the pad). Forward is allowed while the space ahead
    matches the tag's distance; anything clearly nearer than the tag (a leg, a chair) or closer than STOP_DIST
    stops it. Reverse only retraces the way it came (rear_known), the body sweep is still checked."""
    vx, vy, wz = cmd
    if side_mapped and vx == 0 and vy != 0 and obs.has_lidar:
        # Sidestep: one LiDAR scan sees too little to the side. The caller checks the body's path on the map with
        # unknown cells blocking (check_cmd); here anything the sensors see now within the next second stops it.
        a = math.copysign(math.pi / 2, vy)
        if obs.clear(a) < STOP_DIST + 0.10 or not translate_free(obs, a, abs(vy) + 0.05):
            return (0.0, 0.0, 0.0), ["Obstacle %.2f m to the %s" % (obs.clear(a), "left" if vy > 0 else "right")]
        return (0.0, vy, wz), []
    if vx <= 0 or tag_dist is None:
        return safety_filter(cmd, obs, rear_known=True)
    if 0 < abs(vy) <= .125:             # drifting back onto the pad's line while walking in: free beside the body?
        keep = vy if translate_free(obs, math.copysign(math.pi / 2, vy), 0.10) else 0.0
        (_, _, wz), notes = safety_filter((0.0, 0.0, wz), obs)
        vy = keep
    else:
        (_, vy, wz), notes = safety_filter((0.0, vy, wz), obs)
    if not obs.has_lidar and not obs.has_cam:
        return (0.0, 0.0, 0.0), notes
    limit = max(STOP_DIST, 0.6 * tag_dist)
    c = min(obs.clear(0.0), obs.clear(wz * 0.6))
    if c < limit:
        o = obs.solid()                 # single stray points stopped it again and again (2026-12-22 22:28)
        c = min(o.clear(0.0), o.clear(wz * 0.6))
    if c < limit:
        # Never relax the close stop. Only the final aligned approach may
        # distinguish a station edge from an object in the actual travel lane.
        if c >= STOP_DIST and station_clearance is not None and abs(wz) <= .31 and abs(vy) <= .125:
            lane = station_clearance()
            if lane is not None and lane >= limit:
                return (vx, vy, wz), notes + ["Dock edge outside lane (%.2f m)" % c]
        return (0.0, 0.0, 0.0), notes + ["Obstacle %.2f m ahead (limit %.2f m)" % (c, limit)]
    return (vx, vy, wz), notes


# =============================================================================
# Free wandering (free ride)
# =============================================================================
class Wanderer:
    """
    Random wandering - a dynamic window planner (similar to DWA).
    Every step simulates a 2 s arc for ~65 (speed, turn) pairs; an arc is dropped when the robot's RECTANGULAR body
    (corners included) would touch obstacle points. The rest are scored:
    random goal direction + distance to obstacles + speed - penalty for changing the turn direction (against jitter).
    This way it passes narrow places (door, corridor), takes bends in an arc and turns on the spot only when needed.

    Dead end: when it is told to go forward but does not move (the Go2's own obstacle avoidance may hold it), when no
    arc is possible or there is no room to turn - it backs up ALONG THE WAY IT CAME. The L1 LiDAR does not see behind, so:
      - obstacles seen in the last 15 s are kept in world coordinates and added to the blind zone behind;
      - the way the robot walked (trail, last 4 m) is known to be free - it reverses only along that.
    """
    HORIZON = 2.0      # s, length of the arc
    DT = 0.2           # s, step of the check along the arc
    ACCEL = 1.0        # m/s², for the braking distance
    TURN_FREE = 0.9    # s: turning on the spot must stay free at least this long (the robot stops with ~0.3 s of inertia)
    MARGIN = 0.02      # m, extra margin around the body (turning on the spot needs ~0.86 m of width)
    MEM_SEC = 15.0     # s, obstacle memory
    REV_SPEED = 0.15   # m/s, speed for backing up
    STUCK_SEC = 2.0    # s: told to go forward, does not move -> dead end

    def __init__(self):
        self.goal_yaw = None
        self.next_change = 0.0
        self.mode = "go"          # go | turn
        self.turn_dir = 1.0
        self.last_w = 0.0
        self.stuck_since = None
        self.msg = ""
        self._last_vx = 0.0
        self._flips, self._last_sign = [], 0
        self._spin_dir = 0        # remembered side for turning on the spot (0 = none)
        self._spin_until = 0.0
        self._moved = 0.0         # way walked since the last turn on the spot, m
        self._switches = 0        # how often the side for turning on the spot changed
        self._shift_until = 0.0
        self._shift_cmd = (0.0, 0.0, 0.0)
        self._last_t = 0.0
        self._goal_t = 0.0
        self._last_cmd_v = 0.0    # last chosen forward speed (after the filter)
        self._stuck_acc = 0.0     # time added up with a forward command while the robot did not move, s
        self._spin_time = 0.0     # time turning on the spot since it last moved 0.3 m
        self._no_fwd_until = 0.0  # found that it cannot go forward - no forward until this time
        # memory, trail, backing up
        self.rear_ok = False      # the controller passes this to safety_filter(rear_known=...)
        self._mem = np.zeros((0, 2), np.float32)
        self._mem_t = np.zeros(0, np.float32)
        self._mem_upd = 0.0
        self._pose_src = None
        self._trail = []          # [(x, y)] in world coordinates, last = newest
        self._prev_pos = None
        self._rev = False
        self._rev_t0 = 0.0
        self._rev_backed = 0.0
        self._rev_yaw = 0.0       # direction of the dead end (world yaw)
        self._rev_blind = False   # there was no trail - straight back
        self._rev_prog_t = self._rev_prog_d = 0.0   # time / distance of the last progress while backing up
        self._ban_until = 0.0     # after backing up: going forward towards the dead end again is forbidden
        self._ban_yaw = 0.0
        self._ban_pos = None

    @staticmethod
    def _points(obs, r_max=3.0, cell=0.05):
        if len(obs.xy) == 0:
            return np.zeros((0, 2), np.float32)
        p = obs.xy[np.hypot(obs.xy[:, 0], obs.xy[:, 1]) < r_max]
        if len(p) == 0:
            return p
        _, idx = np.unique(np.floor(p / cell).astype(np.int32), axis=0, return_index=True)
        return p[idx]

    def _rollout(self, pts, V, W, horizon):
        """For every candidate: time of the first collision (inf if none) and least distance to the body along the arc."""
        n = int(round(horizon / self.DT))
        t = np.arange(1, n + 1, dtype=np.float32) * self.DT                       # (T,)
        th = W[:, None] * t[None]                                                   # (C,T)
        small = np.abs(W) < 1e-3
        Ws = np.where(small, 1.0, W)[:, None]
        X = np.where(small[:, None], V[:, None] * t[None], V[:, None] / Ws * np.sin(th))
        Y = np.where(small[:, None], 0.0, V[:, None] / Ws * (1.0 - np.cos(th)))
        if len(pts) == 0:
            return np.full(len(V), np.inf), np.full(len(V), MAX_R)
        dx = pts[None, None, :, 0] - X[:, :, None]                                   # (C,T,N)
        dy = pts[None, None, :, 1] - Y[:, :, None]
        c, s = np.cos(th)[:, :, None], np.sin(th)[:, :, None]
        bx = np.abs(c * dx + s * dy)
        by = np.abs(-s * dx + c * dy)
        hl, hw = ROBOT_HALF_LEN + self.MARGIN, ROBOT_HALF_W + self.MARGIN
        dist = np.hypot(np.maximum(bx - hl, 0.0), np.maximum(by - hw, 0.0)).min(-1)  # (C,T)
        coll = dist <= 0.0
        first = np.where(coll.any(1), coll.argmax(1), n)                            # step of the first collision
        ttc = np.where(first < n, first * self.DT, np.inf)                         # safe time before touching
        mask = np.arange(n)[None] < np.minimum(first, n)[:, None]
        dmin = np.where(mask, dist, MAX_R).min(1)
        dmin = np.where(first == 0, 0.0, dmin)
        return ttc, dmin

    def _new_goal(self, obs, yaw, now):
        """Random goal direction, preferring open sides (so the goal is not in a dead end)."""
        rel = np.random.uniform(-2.4, 2.4, 8).astype(np.float32)
        clr = np.array([min(obs.clear(round(float(a), 2)), 3.0) if (abs(a) < 2.0 or obs.seen(float(a))) else 1.0
                        for a in rel], np.float32)
        wgt = (clr + 0.1) ** 2
        self.goal_yaw = wrap(yaw + float(np.random.choice(rel, p=wgt / wgt.sum())))
        self.next_change = now + random.uniform(6.0, 15.0)
        self._goal_t = now

    # ------------------------------------------------------------ memory and trail
    def _remember(self, obs, x, y, yaw, now):
        """Writes the present obstacle points to memory in world coordinates every 0.5 s (5 cm grid)."""
        if now - self._mem_upd < 0.5:
            return
        self._mem_upd = now
        c, s = math.cos(yaw), math.sin(yaw)
        p = obs.xy[np.hypot(obs.xy[:, 0], obs.xy[:, 1]) < 3.0] if len(obs.xy) else obs.xy
        w = np.stack([x + c * p[:, 0] - s * p[:, 1], y + s * p[:, 0] + c * p[:, 1]], 1).astype(np.float32)
        mem = np.concatenate([w, self._mem])                       # new ones first
        mt = np.concatenate([np.full(len(w), now, np.float32), self._mem_t])
        keep = (now - mt < self.MEM_SEC) & (np.hypot(mem[:, 0] - x, mem[:, 1] - y) < 4.0)
        mem, mt = mem[keep], mt[keep]
        if len(mem):
            _, idx = np.unique(np.floor(mem / 0.05).astype(np.int32), axis=0, return_index=True)  # the newest stays
            mem, mt = mem[idx], mt[idx]
        self._mem, self._mem_t = mem, mt

    def _augment(self, obs, x, y, yaw):
        """Adds remembered obstacles to obs in directions the LiDAR does NOT SEE NOW (behind).
        On the visible sides fresh data counts (or the "shadow" of people who left would stay)."""
        if len(self._mem) == 0:
            return
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = self._mem[:, 0] - x, self._mem[:, 1] - y
        b = np.stack([c * dx + s * dy, -s * dx + c * dy], 1)
        r = np.hypot(b[:, 0], b[:, 1])
        inside = (np.abs(b[:, 0]) < ROBOT_HALF_LEN) & (np.abs(b[:, 1]) < ROBOT_HALF_W)
        b = b[(r < 3.0) & ~inside]
        if len(b):
            unseen = ~obs.seen_mask(np.arctan2(b[:, 1], b[:, 0]))
            obs.add_points(b[unseen])

    def _track(self, x, y):
        """Trail of the way walked (a point every 10 cm, last 4 m). Deleted when the odometry jumps."""
        if self._prev_pos is not None and math.hypot(x - self._prev_pos[0], y - self._prev_pos[1]) > 0.5:
            self._trail = []
        self._prev_pos = (x, y)
        if self._rev:
            return
        if not self._trail or math.hypot(x - self._trail[-1][0], y - self._trail[-1][1]) >= 0.1:
            self._trail.append((x, y))
            self._trail = self._trail[-40:]

    def _trail_len(self, x, y):
        pts = [(x, y)] + self._trail[::-1]
        return sum(math.hypot(a[0] - b[0], a[1] - b[1]) for a, b in zip(pts, pts[1:]))

    def observe(self, obs, pose, now):
        """Keeps the trail and the obstacle memory up to date also when wandering is off (joystick/remote) - so it can
        back out when someone drove it into a dead end by hand and then switches wandering on."""
        if pose is None:
            return
        x, y, pyaw, src = pose
        if src != self._pose_src:
            self._mem, self._mem_t, self._trail, self._pose_src = self._mem[:0], self._mem_t[:0], [], src
        self._remember(obs, x, y, pyaw, now)
        self._track(x, y)

    def reset(self):
        """Resets the planner's state but keeps the trail and the obstacle memory."""
        keep = {k: getattr(self, k) for k in ("_mem", "_mem_t", "_mem_upd", "_pose_src", "_trail", "_prev_pos")}
        self.__init__()
        self.__dict__.update(keep)

    def debug(self):
        """Short internal state for the log."""
        return {"trail": len(self._trail), "mem": int(len(self._mem)), "rev": self._rev, "blind": self._rev_blind,
                "backed": round(self._rev_backed, 2), "stuck": round(self._stuck_acc, 1),
                "spin": round(self._spin_time, 1), "ban": self._ban_until > self._last_t}

    def busy(self):
        """Backing up or stuck - no random pause now."""
        return self._rev or self._stuck_acc > 0.0 or self._spin_time > 1.0

    # ------------------------------------------------------------ backing up
    def _start_reverse(self, x, y, yaw, now):
        """Starts backing up along the way it came (the trail must be at least 0.3 m)."""
        while self._trail and math.hypot(self._trail[-1][0] - x, self._trail[-1][1] - y) < 0.15:
            self._trail.pop()
        self._rev_blind = self._trail_len(x, y) < 0.3
        if self._rev_blind:
            # the way it came is not known (carried here, odometry reset): straight back 0.8 m.
            # The LiDAR does not see behind - only remembered obstacles are checked, so slowly.
            c, s_ = math.cos(yaw), math.sin(yaw)
            self._trail = [(x - d * c, y - d * s_) for d in (0.8, 0.7, 0.6, 0.5, 0.4, 0.3, 0.2)]
        self._rev, self._rev_t0, self._rev_backed, self._rev_yaw = True, now, 0.0, yaw
        self._rev_prog_t, self._rev_prog_d = now, 0.0
        self._spin_dir, self._switches, self._spin_time = 0, 0, 0.0
        self.stuck_since = None
        return True

    def _end_reverse(self, obs, yaw, now, x=None, y=None):
        """Backing up is done: a new goal away from the dead end, turn to the open side.
        Until the robot is 1 m away (at most 20 s) going forward towards the dead end (±70°) is forbidden -
        or the planner goes back to the way that looks most open: into the dead end."""
        self._rev = False
        self._ban_yaw, self._ban_until = self._rev_yaw, now + 20.0
        self._ban_pos = (x, y) if x is not None else None
        self.goal_yaw = wrap(self._rev_yaw + math.pi + random.uniform(-0.8, 0.8))
        self.next_change, self._goal_t = now + random.uniform(8.0, 14.0), now
        want = wrap(self.goal_yaw - yaw)
        side = 1 if want >= 0 else -1
        if not rotation_free(obs, side, 0.45) and rotation_free(obs, -side, 0.45):
            side = -side
        self._commit_turn(obs, now, side, 4.0)
        self._no_fwd_until = 0.0

    def _reverse_step(self, obs, pts, x, y, yaw, now):
        if self._prev_rev_pos is not None:
            self._rev_backed += math.hypot(x - self._prev_rev_pos[0], y - self._prev_rev_pos[1])
        self._prev_rev_pos = (x, y)
        if self._rev_backed - self._rev_prog_d >= 0.04:
            self._rev_prog_t, self._rev_prog_d = now, self._rev_backed
        while self._trail and math.hypot(self._trail[-1][0] - x, self._trail[-1][1] - y) < 0.15:
            self._trail.pop()
        # is there room to turn - by the planner's OWN test (body with margin, ~100° on the spot)
        ttc, _ = self._rollout(pts, np.zeros(2, np.float32), np.array([0.7, -0.7], np.float32), 2.4)
        can_turn = bool((ttc == np.inf).any())
        # back until there is room to turn (at most 3 m / 25 s); stop when the trail ends or it cannot go back either
        if (not self._trail or self._rev_backed >= 3.0 or now - self._rev_t0 > 25.0
                or now - self._rev_prog_t > 3.0       # has not moved back for 3 s (the Go2's own obstacle avoidance may hold it)
                or (self._rev_backed >= 0.4 and can_turn)):
            self._end_reverse(obs, yaw, now, x, y)
            return None
        tx, ty = self._trail[-1][0] - x, self._trail[-1][1] - y
        c, s = math.cos(yaw), math.sin(yaw)
        bx, by = c * tx + s * ty, -s * tx + c * ty
        e = wrap(math.atan2(by, bx) - math.pi)            # how far the trail point is off straight behind
        w = max(-0.5, min(0.5, 1.2 * e))
        vmax = 0.1 if self._rev_blind else self.REV_SPEED
        v = -vmax if abs(e) < 0.6 else -0.05                # first turn the rear towards the trail
        # the reverse arc is checked with the body (obstacles behind are in obs from memory)
        for vv, ww in ((v, w), (v, 0.0), (-0.05, 0.0)):
            ttc, _ = self._rollout(pts, np.array([vv], np.float32), np.array([ww], np.float32), 1.2)
            if ttc[0] == np.inf:
                self.rear_ok = True
                self.msg = ("dead end - backing up slowly, straight" if self._rev_blind else
                            "dead end - backing up the way I came") + f" ({self._rev_backed:.1f} m)"
                return self._out(vv, 0.0, ww)
        self._end_reverse(obs, yaw, now, x, y)              # no way back either
        return None

    _prev_rev_pos = None

    # ------------------------------------------------------------ main step
    def step(self, obs, yaw, speed, now, vel=None, pose=None):
        self.rear_ok = False
        dt = min(max(now - self._last_t, 0.0), 0.5)     # time since the last step (for all branches)
        self._last_t = now
        x = y = None
        if pose is not None:
            x, y, pyaw, src = pose
            if src != self._pose_src:                        # the odometry source changed - the old memory is useless
                self._mem, self._mem_t, self._trail, self._pose_src = self._mem[:0], self._mem_t[:0], [], src
            self._remember(obs, x, y, pyaw, now)
            self._augment(obs, x, y, pyaw)
            self._track(x, y)
            yaw = pyaw
        elif self._rev:
            self._rev = False
        if self.goal_yaw is None or now > self.next_change:
            self._new_goal(obs, yaw, now)
        want = wrap(self.goal_yaw - yaw)
        # the goal runs into an obstacle close by (dead end) - pick a new one (at most every 2 s)
        if now - self._goal_t > 2.0 and abs(want) < 2.0 and obs.clear(round(want, 2)) < 0.8:
            self._new_goal(obs, yaw, now)
            want = wrap(self.goal_yaw - yaw)
        horizon = max(self.HORIZON, 1.2 / max(speed, 0.1))   # look at least 1.2 m ahead
        # only points within the radius it can reach in this time are needed (halves the computing on the Jetson)
        pts = self._points(obs, r_max=speed * horizon + 0.6)

        if self._rev:
            out = self._reverse_step(obs, pts, x, y, yaw, now)
            if out is not None:
                return out
        else:
            self._prev_rev_pos = None

        # getting out of a "pocket": it can hardly turn either way on the spot -> slide 15-20 cm to the open side
        if now < self._shift_until:
            self.msg = "little room to turn - sliding sideways/forward"
            return self._out(*self._shift_cmd)
        wz_max = 0.5 + 0.7 * speed

        # stuck: told to go forward, does not move (obstacle, the Go2's own obstacle avoidance, slippery floor) ->
        # counts as a dead end: back up the way it came; without a trail forbid going forward for a while
        # (the time adds up while a forward command does not move the robot and is reset only when it really walks -
        #  the counter survives noise that makes the command flicker around the limit)
        if vel is not None and abs(vel[0]) >= 0.04:
            self._stuck_acc = 0.0
        elif vel is not None and self._last_cmd_v > 0.02:
            self._stuck_acc += dt
        self.stuck_since = (now - self._stuck_acc) if self._stuck_acc > 0 else None
        if self._stuck_acc > self.STUCK_SEC:
            self._stuck_acc = 0.0
            self.stuck_since = None
            if x is not None and self._start_reverse(x, y, yaw, now):
                out = self._reverse_step(obs, pts, x, y, yaw, now)
                if out is not None:
                    return out
            self._no_fwd_until = now + 4.0
            self._commit_turn(obs, now, None, 4.0)

        vs = speed * np.array([0.0, 0.25, 0.5, 0.75, 1.0], np.float32)
        ws = np.linspace(-wz_max, wz_max, 13).astype(np.float32)
        V, W = [a.ravel() for a in np.meshgrid(vs, ws)]
        # Every candidate is scored as it is after the safety filter (if planner and filter disagree
        # the robot freezes). What is returned is the ORIGINAL command: when the controller filters it
        # the result is exactly the command scored here (it is not reduced twice).
        V0, W0 = V, W
        filt = np.array([safety_filter((float(v), 0.0, float(w)), obs, keep_arc=True)[0] for v, w in zip(V0, W0)],
                        np.float32)
        V, W = filt[:, 0], filt[:, 2]
        ttc, dmin = self._rollout(pts, V, W, horizon)
        idle = (V < 0.02) & (np.abs(W) < 0.05)            # standing on the spot after the filter is not wandering

        # allowed: braking distance + margin is shorter than the way to the collision; turning on the spot free for at least TURN_FREE s
        travel = V * np.minimum(ttc, horizon)
        brake = V * V / (2 * self.ACCEL) + 0.15
        ok = np.where(V > 0.02, (ttc == np.inf) | (travel >= brake), ttc >= self.TURN_FREE) & ~idle
        # The side for turning on the spot is "sticky": until the robot has moved 0.4 m (or not turned for 5 s)
        # all turns on the spot go the same way. It changes only when that side is physically blocked.
        if self._moved > 0.4 or now > self._spin_until:
            self._spin_dir = 0
            self._switches = 0
        if self._spin_dir:
            same = ok & ((V > 0.02) | (np.sign(W) == self._spin_dir))
            if same.any():
                ok = same
        if now < self._no_fwd_until:
            ok &= V <= 0.02                                   # cannot go forward (checked) - only turning
        if now < self._ban_until:
            if self._ban_pos is not None and x is not None and \
                    math.hypot(x - self._ban_pos[0], y - self._ban_pos[1]) > 1.0:
                self._ban_until = 0.0                         # far enough from the dead end
            else:
                hd = np.abs(np.vectorize(wrap)(yaw + np.clip(W, -math.pi, math.pi) - self._ban_yaw))
                ok &= (V <= 0.02) | (hd > 1.2)                # not forward towards the dead end - turn first

        # dead end: no motion is possible, or it has been turning on the spot for long without moving -> back up
        dead = (not ok.any()) or (self._spin_time > 6.0)
        if dead and x is not None and self._start_reverse(x, y, yaw, now):
            out = self._reverse_step(obs, pts, x, y, yaw, now)
            if out is not None:
                return out
        if not ok.any():
            return self._unwedge(obs)

        # Score:
        #   prog  - how far it can really go in 2 s (creeping towards an obstacle is not "progress")
        #   head  - how close the direction it faces after 1 s is to the random goal (weighted by progress)
        #   open  - free distance in the direction it faces after 1 s (so it turns to the open side)
        #   dmin  - distance to obstacles along the arc;  flip - penalty for changing the turn side (against jitter)
        prog = np.minimum(travel, speed * horizon) / max(speed * horizon, 1e-3)
        th1 = np.clip(W * 1.0, -math.pi, math.pi)
        head = np.abs(np.vectorize(wrap)(want - th1)) / math.pi
        opn = np.array([min(obs.clear(round(float(a), 2)), 2.0) / 2.0 for a in th1], np.float32)
        score = (0.8 * prog + 0.7 * (1.0 - head) * (0.3 + 0.7 * prog)
                 + 0.4 * np.minimum(dmin, 0.8) / 0.8 + 0.5 * opn)
        flip = (np.abs(W) > 0.3) & (abs(self.last_w) > 0.3) & (np.sign(W) != np.sign(self.last_w))
        score -= 0.5 * flip
        score[~ok] = -1e9
        i = int(np.argmax(score))
        v, w = float(V[i]), float(W[i])
        out_v, out_w = float(V0[i]), float(W0[i])

        # it can only turn on the spot: remember the side (no jitter), turn at full speed
        if v < 0.02:
            if not self._spin_dir or np.sign(w) not in (0, self._spin_dir):
                if self._spin_dir:
                    self._switches += 1          # that side is blocked now - the turn side changes
                    if self._switches >= 2:      # changed twice without moving -> dead end: back up, or slide
                        if x is not None and self._start_reverse(x, y, yaw, now):
                            out = self._reverse_step(obs, pts, x, y, yaw, now)
                            if out is not None:
                                return out
                        self._start_shift(obs, now)
                        return self._out(*self._shift_cmd)
                self._spin_dir = int(np.sign(w)) if abs(w) > 0.05 else self._open_side(obs)
            self.turn_dir = self._spin_dir
            self._spin_until, self._moved = now + 5.0, 0.0
            alt = ok & (V0 == 0) & (np.sign(W) == self.turn_dir)
            if alt.any():
                j = int(np.argmax(np.where(alt, np.abs(W), -1)))
                out_v, out_w, w = 0.0, float(W0[j]), float(W[j])
            v = 0.0
            self.msg = "looking for a way (turning)"
        else:
            self.mode = "go"
            self.msg = f"wandering, direction {math.degrees(w * 1.0):+.0f}°"

        # safety net: 4+ times left<->right on the spot (at low speed) within 4 s -> 3 s turning only one way.
        # Small corrections while walking (±0.2 rad/s) are not jitter.
        sg = (1 if w > 0.3 else (-1 if w < -0.3 else 0)) if v < 0.25 * speed + 1e-6 else 0
        if sg and self._last_sign and sg != self._last_sign:
            self._flips = [t for t in self._flips if now - t < 4.0] + [now]
            if len(self._flips) >= 4:
                self._commit_turn(obs, now, None, 3.0)
        if sg:
            self._last_sign = sg
        self.last_w = w
        self._moved += max(v, 0.0) * dt
        self._spin_time = self._spin_time + dt if v < 0.02 else (0.0 if self._moved > 0.3 else self._spin_time)
        r = self._out(out_v, 0.0, out_w)
        self._last_cmd_v = v          # forward speed after the filter (what is really sent)
        return r

    def _start_shift(self, obs, now):
        """A short slide to the most open side (forward / left / right / back if visible)."""
        best, best_c = None, STOP_DIST + 0.08
        for ang in (0.0, math.pi / 2, -math.pi / 2, math.pi):
            if ang != 0.0 and not obs.seen(ang):
                continue
            if not translate_free(obs, ang, 0.22):
                continue
            c = obs.clear(ang)
            if c > best_c:
                best, best_c = ang, c
        self._switches = 0
        self._spin_dir = 0
        if best is None:
            self._shift_cmd, self._shift_until = (0.0, 0.0, 0.0), now + 0.5
            return
        self._shift_cmd = (0.15 * math.cos(best), 0.15 * math.sin(best), 0.0)
        self._shift_until = now + 1.2

    @staticmethod
    def _open_side(obs):
        left = obs.clearance(np.radians(np.arange(30, 181, 15))).mean()
        right = obs.clearance(np.radians(np.arange(-180, -29, 15))).mean()
        return 1 if left >= right else -1

    def _commit_turn(self, obs, now, direction, hold):
        """Firm turn on the spot: only one way for 'hold' seconds (when jittering/stuck)."""
        self._spin_dir = int(direction) if direction else self._open_side(obs)
        self.turn_dir = self._spin_dir
        self._spin_until, self._moved = now + hold, 0.0
        self._flips, self._last_sign = [], 0
        self.stuck_since = None

    def _unwedge(self, obs):
        """No arc is safe (corners would hit): forward or back a little to make room."""
        if obs.clear(0.0) > STOP_DIST + 0.05:
            self.msg = "tight - a little forward"
            return self._out(0.1, 0.0, 0.0)
        if obs.seen(math.pi) and obs.clear(math.pi) > STOP_DIST + 0.05:
            self.msg = "tight - a little back"
            return self._out(-0.1, 0.0, 0.0)
        self.msg = "stuck - use the remote"
        return self._out(0.0, 0.0, 0.0)

    def _out(self, vx, vy, wz):
        self._last_vx = vx
        self._last_cmd_v = vx
        return vx, vy, wz


# =============================================================================
# Following a person
# =============================================================================
class Follower:
    def __init__(self, keep_dist=1.5):
        self.keep_dist = keep_dist

    def step(self, target_angle, target_dist, speed, search_dir=None):
        """
        target_angle: angle to the target (rad, positive = left), target_dist: m (may be None)
        Returns (vx, vy, wz).
        """
        wz_max = 0.6 + 0.8 * speed
        if target_angle is None:
            if search_dir is not None:
                return 0.0, 0.0, search_dir * 0.6
            return 0.0, 0.0, 0.0
        wz = max(-wz_max, min(wz_max, 2.0 * target_angle))
        vx = 0.0
        if target_dist is not None:
            err = target_dist - self.keep_dist
            if abs(err) > 0.15:
                vx = max(-0.5 * speed - 0.1, min(speed, 0.9 * err))
            # with a large angle error turn first
            if abs(target_angle) > math.radians(30):
                vx *= 0.3
        return vx, 0.0, wz
