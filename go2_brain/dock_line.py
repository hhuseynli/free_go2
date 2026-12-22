"""Line up with the pad BEFORE stepping on it, then walk straight in.

Turning on the pad hardly works, turning 1.2 m away is easy (user, 2026-12-22). So at STAGE_M the robot stands
still, measures its angle and sideways offset from the tag's four corners, turns square to the tag, sidesteps
onto the pad's line and measures again. Moves are followed with LiDAR odometry, so the tag may leave the image.

l   = sideways distance from the robot to the tag's centre line, + = the tag line is to the left
yaw = how far the robot must turn left to face the wall squarely, deg
Seen on the robot: taught spot l +0.06 yaw -1 charged; l +0.12 yaw -7 charged late; l +0.15 yaw -7 charged; l +0.23 yaw -14 did not.
"""
import math
from statistics import median

LINE_L = 0.06                   # m, l at the taught pad position
STAGE_M = 1.20                  # m camera to tag: off the pad, and near enough for a steady angle
MIN_STAGE_M = 1.00              # m: closer than this there is no room to line up any more
MAX_SIDE = 0.90                 # m, longest sidestep
GO_L, GO_YAW = 0.05, 4.0        # good enough to walk in
PAD_L, PAD_YAW = 0.12, 10.0     # good enough to lie down: 9 cm / 7 deg charged, 17 cm / 14 deg did not
SIDE_V, WALK_V = 0.25, 0.25     # m/s
STEER = 0.06                    # rad/s, gentle steering while walking in (never a turn on the spot)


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

    def result(self):
        """(l, yaw), medians. A small far tag can flip between two angles: then the spread is large -> None."""
        if len(self.v) < self.MIN_N or self.v[-1][0] - self.v[0][0] < self.MIN_S:
            return None
        l, yaw = [p[1] for _, p in self.v], [p[2] for _, p in self.v]
        ml, my = median(l), median(yaw)
        if median(abs(a - my) for a in yaw) > 2.0 or median(abs(a - ml) for a in l) > 0.04:
            return None
        return ml, my


class Line:
    """The pad's line in the odometry frame, from one measurement."""

    def __init__(self, pose, l, yaw_deg):
        self.heading = wrap(pose[2] + math.radians(yaw_deg))
        self.t = (-math.sin(self.heading), math.cos(self.heading))
        self.c = self.t[0] * pose[0] + self.t[1] * pose[1] + (l - LINE_L)

    def errors(self, pose):
        """(m to go sideways, + = left; rad to turn, + = left)"""
        return self.c - self.t[0] * pose[0] - self.t[1] * pose[1], wrap(self.heading - pose[2])

    def along(self, pose):
        return math.cos(self.heading) * pose[0] + math.sin(self.heading) * pose[1]


def ok_to_go(l, yaw, fixes=0):
    """Steps under ~6 cm hardly move the robot: after each correction accept a little more, still inside the pad limits."""
    return abs(l - LINE_L) <= min(GO_L + 0.01 * fixes, 0.08) and abs(yaw) <= min(GO_YAW + 0.5 * fixes, 6.0)


def ok_on_pad(l, yaw):
    return abs(l - LINE_L) <= PAD_L and abs(yaw) <= PAD_YAW
