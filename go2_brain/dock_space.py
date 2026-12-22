"""Plan a single short forward move to clear a blocked turn towards the dock."""
import math

import numpy as np

from gridnav import RES, FP_FINE, check_cmd, footprint_collides, wrap
from nav import CORRIDOR, ROBOT_HALF_LEN, ROBOT_HALF_W, Obstacles, safety_filter

DISTANCES = (0.15, 0.20, 0.25)
SPEED = 0.18
MARGIN = 0.04          # in addition to the grid's half-cell allowance
BRAKE = 0.025          # cut velocity before the target, then recheck at rest


def valid_pose(view, pose):
    return (view is not None and pose is not None and len(pose) >= 4
            and pose[3] == "lidar" and all(math.isfinite(a) for a in pose[:3]))


def route_clear(view, pose, p, remaining, obs):
    """Check the straight sweep and the future turn. Unknown grid cells block both."""
    if not valid_pose(view, pose) or not obs.has_lidar or not obs.seen(0.0):
        return False
    if not p.get("locked") or p["dist"] - remaining < 0.75:
        return False
    # The tag moves towards the edge of the image during a straight advance.
    offset = p["dist"] * math.tan(math.radians(p["e_b"]))
    angle = math.atan2(offset, p["dist"] - remaining)
    if abs(angle) > math.radians(34):
        return False
    if obs.clear(0.0) < remaining + 0.50:
        return False
    x, y, yaw = pose[:3]
    # Include stopping travel and a small angular reserve around the target.
    line = np.linspace(0, remaining + 0.05, 16)
    turn = np.linspace(0, angle + math.copysign(math.radians(5), angle), 21)
    advance = np.r_[line, np.full(len(turn), remaining)]
    headings = yaw + np.r_[np.zeros(len(line)), turn]
    bad, _ = footprint_collides(view, x + math.cos(yaw) * advance, y + math.sin(yaw) * advance,
                               headings, MARGIN, pts=FP_FINE, unknown_blocks=True)
    return not bad.any()


def forward_command(view, pose, obs):
    """Repositioning does not use the dock-wall exception to obstacle slowing."""
    cmd, _ = safety_filter((SPEED, 0.0, 0.0), obs)
    cmd, _ = check_cmd(view, pose, cmd, obs.xy, margin=MARGIN)
    return cmd if cmd[0] >= SPEED - 1e-6 else None


class Advance:
    """LiDAR odometry relative to the original pose, independent of camera range."""
    def __init__(self, now, pose, distance):
        self.start = pose[:3]
        self.distance = distance
        self.started = now
        self.last_progress = now
        self.best = 0.0

    def progress(self, pose, now):
        x, y, yaw = self.start
        dx, dy = pose[0] - x, pose[1] - y
        along = math.cos(yaw) * dx + math.sin(yaw) * dy
        sideways = -math.sin(yaw) * dx + math.cos(yaw) * dy
        if (abs(sideways) > 0.05 or abs(wrap(pose[2] - yaw)) > math.radians(6)
                or along < -0.03 or along > self.distance + 0.05):
            return None
        if along > self.best + 0.01:
            self.best, self.last_progress = along, now
        if now - self.last_progress > 1.0 or now - self.started > 3.0:
            return None
        return along


def station_corridor(view, pose, p, obs, target_m):
    """Return a dock-specific clearance only for a verified, straight final approach.

    The normal 48 cm strip can clip a side panel outside the body sweep.
    Keep raw LiDAR/camera points and map intact for all other collision checks.
    """
    if (not valid_pose(view, pose) or not obs.has_lidar or not p.get("locked")
            or not p.get("centred") or not target_m < p["dist"] <= 1.30
            or not abs(p["e_b"]) <= (12.0 if "steer" in p else 3.5) or not obs.seen(0.0)):
        return None

    d = p["dist"]
    remaining = d - target_m
    bearing = math.radians(p["e_b"])
    # Lined up with the pad (dock_line) it walks along its heading, not towards the tag.
    path = math.radians(p.get("steer", p["e_b"]))
    x, y, yaw = pose[:3]
    c, s = math.cos(yaw), math.sin(yaw)
    # Check for a mapped surface at the tag or the wall just behind it.
    # Offsets in metres from the robot centre, with the front camera 30 cm ahead.
    tag_x, tag_y = 0.30 + d, d * math.tan(bearing)
    ix, iy = np.nonzero(view.occ)
    dx = view.ox + (ix + .5) * RES - x
    dy = view.oy + (iy + .5) * RES - y
    ax, ay = c * dx + s * dy, -s * dx + c * dy
    backing = (ax >= tag_x - .08) & (ax <= tag_x + .20) & (abs(ay - tag_y) <= .14)
    if np.count_nonzero(backing) < 3:
        return None

    # Check every part of the body along the remaining straight path plus braking
    # allowance. A second sweep covers the small correction towards the tag.
    advance = np.linspace(0., remaining + .06, 32)
    for heading in (yaw, yaw + path):
        bad, _ = footprint_collides(view, x + math.cos(heading) * advance,
                                   y + math.sin(heading) * advance, np.full_like(advance, heading),
                                   .04, pts=FP_FINE, unknown_blocks=True)
        if bad.any():
            return None

    # Strip measured from the leading edge of the body. Cover both straight travel
    # and the heading correction. Never discard a return inside the swept lane.
    px, py = obs.xy.T
    margin = ROBOT_HALF_W + .02   # 21 cm each side, 4.5 cm beyond the legs
    path_y = np.maximum(px, 0.) * math.tan(path)
    inside = (py >= np.minimum(0., path_y) - margin) & (py <= np.maximum(0., path_y) + margin)
    # Recorded side returns were at body x = tag depth - 2 to 6 cm and
    # |y| = 22 to 24 cm. Do not exempt other side obstacles or isolated hits.
    flank = (~inside & (np.abs(px - d) <= .09) & (np.abs(py) <= CORRIDOR + .04))
    flank[:obs.camera_rows.start] = False
    flank[obs.camera_rows.stop:] = False
    if np.count_nonzero(flank) < 4:
        return None
    forward = px[(px > 0.) & inside]
    # Keep extra stopping room for all returns inside the actual lane.
    if len(forward) and float(forward.min()) - ROBOT_HALF_LEN < remaining + .15:
        return None
    # Re-run the original straight and steered clearance checks with only
    # the matching flank removed. This temporary view does not affect the map.
    lane = Obstacles()
    lane.xy = obs.xy[~flank]
    return min(lane.clear(0.0), lane.clear(p["cmd"][2] * .6))
