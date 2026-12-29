"""Line up with the pad BEFORE stepping on it, then walk straight in.

Turning on the pad hardly works, turning 1.2 m away is easy (user, 2026-12-22). So at STAGE_M the robot stands
still, measures its angle and sideways offset from the tag's four corners, turns square to the tag, sidesteps
onto the pad's line and measures again. Moves are followed with LiDAR odometry, so the tag may leave the image.

l   = sideways distance from the robot to the tag's centre line, + = the tag line is to the left
yaw = how far the robot must turn left to face the wall squarely, deg
Robot, read again with the lens corrected: every dock that charged stood at l +0.01 to +0.11, yaw +4 to -5 (9 docks).
"""
import math
from statistics import median

LINE_L = 0.0                    # m, the middle of the tag. Was 0.04, the middle of the places that charged: he had stood too far right in all of them,
#                                 so the error confirmed itself. The owner sees him right of the pad; by LiDAR its edges are 25 cm left and 23 cm right of the tag
STAGE_M = 1.20                  # m camera to tag: off the pad, and near enough for a steady angle
MIN_STAGE_M = 1.00              # m: closer than this there is no room to line up any more
MAX_SIDE = 0.90                 # m, longest sidestep
GO_L, GO_YAW = 0.08, 7.0        # good enough to walk in: the rest is steered out on the way
CHARGE_L = 0.04                 # m, middle of the places that charged: only for "may he lie down here", never the aim
PAD_L, PAD_YAW = 0.09, 9.0      # good enough to lie down, around CHARGE_L
SIDE_V, WALK_V = 0.25, 0.25     # m/s
STEER = 0.20                    # rad/s, gentle steering while walking in (never a turn on the spot)
LEAN = math.radians(8)          # turned away from square to get back onto the line, if there is no room beside it
FAR_YAW = 1.4                   # deg: from 1.1 m away the tag's corners read this much too far left, against close up (28 walk-ins, 2026-12-24 to 29: 1.8 +- 0.9 deg).
#                                 Over the 0.7 m he walks in that made him believe 1.8 cm too little; 1.4 brings it to 0 +- 1.4 cm
CRAB_V = 0.12                   # m/s sideways while walking in: it pulls 5-10 cm to the right on the way (2026-12-22)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def clip(v, m):
    return max(-m, min(m, v))


class Samples:
    """Tag poses (D, l, yaw_deg) taken standing still. result() is None until they agree."""
    MIN_N, MIN_S = 8, 1.2

    def __init__(self):
        self.v = []

    def add(self, now, tag_pose):
        if tag_pose and all(map(math.isfinite, tag_pose)) and (not self.v or self.v[-1][1] != tuple(tag_pose)):
            self.v.append((now, tuple(tag_pose)))

    def result(self, patient=False):
        """(l, yaw), medians. A small far tag can flip between two angles: then the spread is large -> None.
        patient: it has looked for long, so many samples may make up for the spread."""
        if len(self.v) < self.MIN_N or self.v[-1][0] - self.v[0][0] < self.MIN_S:
            return None
        l, yaw = [p[1] for _, p in self.v], [p[2] for _, p in self.v]
        ml, my = median(l), median(yaw)
        k = 4.0 if patient and len(self.v) >= 14 else 1.0
        if median(abs(a - my) for a in yaw) > 2.0 * k or median(abs(a - ml) for a in l) > 0.04 * k:
            return None
        return ml, my


class Turner:
    """Turn on the spot to a heading. It goes on turning after the stop command by an amount that differs from robot to
    robot and floor to floor: that is measured at every stop, and the next stop comes that much earlier."""
    W, MIN_ON, REST = 0.50, 0.25, 0.7

    def __init__(self):
        self.coast = math.radians(4)
        self.dir = 0
        self.t = self.yaw = None
        self.stuck = False            # told to turn, but it does not

    def step(self, now, yaw, err, tol):
        """-> turning speed, 0.0 = wait and see, None = there"""
        if self.dir:
            if abs(wrap(yaw - self.from_yaw)) > 0.05:
                self.from_yaw, self.moved = yaw, now
            self.stuck = now - self.moved > 2.5
            if now - self.t < self.MIN_ON or err * self.dir > self.coast:
                return self.dir * self.W
            self.stop, self.dir, self.t, self.yaw = self.dir, 0, now, yaw
            return 0.0
        if self.yaw is not None:
            if now - self.t < self.REST:
                return 0.0
            self.coast = min(max(0.5 * self.coast + 0.5 * wrap(yaw - self.yaw) * self.stop, 0.0), math.radians(25))
            self.yaw = None
        if abs(err) <= tol:
            return None
        self.dir, self.t = (1 if err > 0 else -1), now
        self.from_yaw, self.moved, self.stuck = yaw, now, False
        return self.dir * self.W


class Line:
    """The pad's line in the odometry frame, from one measurement."""

    def __init__(self, pose, l, yaw_deg):
        self.heading = wrap(pose[2] + math.radians(yaw_deg))
        self.t = (-math.sin(self.heading), math.cos(self.heading))
        self.c = self.t[0] * pose[0] + self.t[1] * pose[1] + (l - LINE_L)
        self.no_side = False        # something is beside it
        self.pull = 0.0             # m/s sideways that holds it on the line although it pulls to one side

    def errors(self, pose):
        """(m to go sideways, + = left; rad to turn, + = left)"""
        return self.c - self.t[0] * pose[0] - self.t[1] * pose[1], wrap(self.heading - pose[2])

    def see(self, pose, cam_x, depth, bearing):
        """Correct the line from the direction of the tag. That stays right while walking; the angle read from the corners does not."""
        side, turn = self.errors(pose)
        px, py = cam_x + depth, depth * math.tan(bearing)
        off = -math.sin(turn) * px + math.cos(turn) * py - LINE_L - side
        if abs(off) < 0.15:
            self.c += 0.15 * off

    def steer(self, pose):
        """(m/s sideways, rad/s) while walking in"""
        side, turn = self.errors(pose)
        self.pull = clip(self.pull + 0.15 * side, 0.10)
        if self.no_side:
            return 0.0, round(clip(1.5 * (turn + clip(2.5 * side + self.pull, LEAN)), STEER), 3)
        return round(clip(3.0 * side + self.pull, CRAB_V), 3), round(clip(1.5 * turn, STEER), 3)

    def along(self, pose):
        return math.cos(self.heading) * pose[0] + math.sin(self.heading) * pose[1]


def ok_to_go(l, yaw, fixes=0):
    """Steps under ~6 cm hardly move the robot: after each correction accept a little more."""
    return abs(l - LINE_L) <= min(GO_L + 0.01 * fixes, 0.11) and abs(yaw) <= min(GO_YAW + 0.5 * fixes, 9.0)


def ok_on_pad(l, yaw):
    return abs(l - CHARGE_L) <= PAD_L and abs(yaw) <= PAD_YAW
