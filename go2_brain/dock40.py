"""Closed-loop docking for the Go2 front camera. Only wander.Controller sends commands.

The station carries one 100 mm tag36h11, ID 0 (filtered by dock_vision.TagFinder).
Range is optical depth from the camera, not clearance from the robot body.
"""
import math
from statistics import median

import numpy as np

import dock_line as dl
import dock_space
from gridnav import FP_FINE, footprint_collides
from dock_vision import FOCAL_PX, LENS_F, TAG_SIZE_M, bearing

TARGET_M = 0.40
STOP_M = 0.37     # m, reading at the tag to stand at: 0.33-0.41 all charged
CAM_X = 0.30      # m, camera ahead of the body centre
CENTER_DEG = 3.5
FINAL_DEG = 4.0
FINAL_M = 0.03
TURN = 0.50       # rad/s. Smaller commands can stall the Go2 when standing.
NEAR = 0.18       # m/s, minimum reliable walking speed on this robot
FAR = 0.25


def plan(tags):
    """Use consecutive recent detections. The newest must also pass the final gate."""
    if not tags:
        return {"ok": False, "why": "No tag"}
    samples = []
    for t in tags[-3:]:
        # OpenCV side lengths are numpy scalars. Keep all status values JSON-native.
        width = float(t["img"][0])
        side, cx = float(t["side"]), float(t["cx"])
        if not (width > 0 and 0 < side < width and 0 <= cx < width):
            return {"ok": False, "why": "Invalid tag geometry"}
        f = FOCAL_PX * width / 1920.0
        samples.append((f * TAG_SIZE_M / side, math.degrees(bearing(t))))
    dist, angle = map(median, zip(*samples))
    # Use the most recent measurement for braking and turning. The filter otherwise
    # adds a full frame of lag, enough to turn past centre at short range.
    last_d, last_b = samples[-1]
    error = dist - TARGET_M
    locked = len(samples) >= 2
    centred = abs(last_b) <= CENTER_DEG
    at = locked and all(abs(d - TARGET_M) <= FINAL_M + 0.0005 and abs(b) <= FINAL_DEG
                        for d, b in samples)
    # Align before advancing. Near the pad, turn on the spot rather than cutting a corner.
    vx = wz = 0.0
    too_close = min(dist, last_d) < TARGET_M - FINAL_M - 0.0005
    if locked and not too_close:
        if not centred:
            wz = math.copysign(TURN, last_b)
        elif min(last_d, dist) > TARGET_M + 0.01 and abs(angle) <= FINAL_DEG:
            vx = NEAR if error < 0.30 else FAR
            wz = 0.0 if abs(last_b) < 1.0 else math.radians(last_b)
    return {"ok": True, "locked": locked, "dist": round(dist, 3), "e_d": round(error, 3),
            "e_b": round(last_b, 2), "e_yaw": round(last_b, 2), "e_l": 0.0, "centred": centred,
            "at_dock": at, "too_close": too_close, "cmd": (vx, 0.0, round(wz, 3))}


class DockRun:
    """Search, approach and dock. When something goes wrong it helps itself (at most RECOVERIES times, TIMEOUT_S in all):
    backs up off the pad and lines up again, searches the other way round or moves over when it cannot turn, stands up
    again when lying there gave no charge. It gives up only when that runs out, or on STOP / remote / no sensors.

    search -> lock -> align/approach to 1.2 m -> measure -> square -> sidestep -> measure -> straight -> settle -> lie.
    SQUARE_UP=False is the old way: only centre the tag in the image, whatever the angle."""
    SQUARE_UP = True
    # Turning blurs the camera (tag seen in 0 of 111 checks during a non-stop sweep): turn a step, stop, look.
    STEP = math.radians(30)     # the image is ~80 deg wide, so every direction gets two sharp looks
    LOOK_S = 1.0                # s standing still per look
    SEARCH_S = 70.0
    TIMEOUT_S = 600.0
    RECOVERIES = 8
    LIE_AGAIN = 2               # that many more when it already lies on the pad without charge
    SHIFTS = 3
    BACK_TO_M = 1.55            # m from the tag, room to line up again
    MOVE_V = 0.25
    TURN_STALL_S = 2.0          # turning, but the heading does not change: something is in the way
    BLOCKED_S = 3.0             # ... and walking forward: give a person time to step aside
    BLOCKED_FWD_S = 8.0
    CAMERA_S = 8.0
    GETUP_S = 5.0
    BLIND_S = 12.0              # standing still without a LiDAR position before it gives up
    LOST_S = 4.0
    VERIFY_S = 30.0    # one good dock showed charge current only 27 s after lying down
    SETTLE_S = 1.5
    STABLE_S = 0.6

    def __init__(self, now, log=print):
        self.log = log
        self.phase = "search"
        self.started = self.since = self.last_seen = now
        self.last_yaw = None
        self.swept = 0.0
        self.now = now
        self.recoveries = self.shifts = 0
        self.last_dist = self.last_bearing = None
        self.pose = self.view = None
        self.pace, self.stopped = [], None
        self.blocked_for = 0.0     # s, running down again while it moves
        self.brake = 0.25          # s, it rolls on this long after the stop command: measured at every stop
        self.turner = dl.Turner()
        self.aim = None            # heading of the tag, from its last sighting
        self.detour = False        # wander.py can drive round things: give the job back to it
        self.move = None           # (start pose, body direction, metres, what for)
        self._new_search(now, 1)
        self.lidar_off = False
        self.stable = self.blocked_since = self.reference = None
        self.result = ""
        self.edge_logged = False
        self.block_reason = ""
        self.advance = None
        self.camera_lost = None
        self.line = self.samples = None    # dock_line.Line / Samples
        self.fixes = self.walks = 0
        self.range = None                  # (tag distance, odometry along the line) at the last sighting
        self.no_pose = None
        self.filter_p = None               # what the obstacle filter should assume about the tag while walking in

    def _new_search(self, now, direction):
        self.search_t, self.dir, self.flips = now, direction, 0
        self.swept = self.lo = self.hi = self.step_from = 0.0
        self.last_yaw, self.look_t = None, now
        self.turn_ref = None
        self.seen = False

    def _restart(self, now, direction=None):
        """Forget the last attempt and look for the tag again, first towards where it was seen last."""
        if direction is None:
            direction = -1 if (self.last_bearing or 0) < 0 else 1
        self._new_search(now, direction)
        self.stable = self.reference = self.blocked_since = self.advance = self.line = self.filter_p = None
        self.fixes = self.walks = 0
        self._enter("search", now)

    def _free(self, ux, uy, metres, unknown=False):
        """(how far the body can move in this body direction over seen, free floor; clearance there)"""
        x, y, a = self.pose[:3]
        c, s = math.cos(a), math.sin(a)
        d = np.arange(.05, metres + .101, .05)
        xs, ys = x + (c * ux - s * uy) * d, y + (s * ux + c * uy) * d
        bad, _ = footprint_collides(self.view, xs, ys, np.full(len(d), a), 0.02, pts=FP_FINE, unknown_blocks=not unknown)
        # what touches the body already (the pad under it, a frame beside it) does not count
        now_bad, _ = footprint_collides(self.view, np.array(x), np.array(y), np.array(a), 0.02, pts=FP_FINE, unknown_blocks=not unknown)
        hit = (bad & ~now_bad[None]).any(-1)
        n = int(hit.argmax()) if hit.any() else len(d)
        free = min(max(0.0, n * .05 - .10), metres)                     # 10 cm to stop
        return free, float(self.view.dist_at(np.array(x + (c * ux - s * uy) * free), np.array(y + (s * ux + c * uy) * free)))

    def _start_move(self, now, ux, uy, metres, why):
        self.stable = self.reference = self.blocked_since = self.line = self.filter_p = None
        self.move = (self.pose[:3], (ux, uy), metres, why)
        self._enter("move", now)
        self.since = now
        self.log("[dock40] moving %s %.0f cm: %s" % (
            "back" if ux < 0 else "forward" if ux > 0 else "left" if uy > 0 else "right", 100 * metres, why))
        return "stop", None, why

    def _make_space(self, now, why):
        """No room to turn here: go to the most open of the four sides."""
        if self.shifts >= self.SHIFTS or self.pose is None or self.view is None:
            return self.fail(why)
        self.shifts += 1
        best = None
        for ux, uy in ((-1, 0), (0, 1), (0, -1), (1, 0)):
            if ux > 0 and self.last_dist is not None and self.last_dist < 1.8:
                continue                                                # not towards the pad
            free, room = self._free(ux, uy, 0.35)
            if free >= 0.20 and (best is None or room > best[0] + 0.03):
                best = (room, ux, uy, free)
        if best is None:
            return self.fail(why + ", no free side")
        return self._start_move(now, best[1], best[2], best[3], why)

    def _again(self, why):
        """Something went wrong: put it right instead of asking for help."""
        now = self.now
        spare = self.LIE_AGAIN if self.phase == "lie" else 0             # so close to charging: not the end because of earlier trouble
        if self.recoveries >= self.RECOVERIES + spare:
            return self.fail(why)
        self.recoveries += 1
        self.log("[dock40] %s - trying again (%d/%d)" % (why, self.recoveries, self.RECOVERIES))
        if self.phase == "lie":
            self._enter("getup", now)
            self.balanced = False
            return "stop", "standup", "No charge · standing up to try again"
        if self.last_dist is not None and self.last_dist < 1.45 and self.pose is not None and self.view is not None:
            free, _ = self._free(-1, 0, min(max(self.BACK_TO_M - self.last_dist, .30), 1.2))
            if free >= 0.20:
                return self._start_move(now, -1, 0, free, why)
            return self._make_space(now, why)
        if why.startswith("Turn") or why.startswith("No clear path"):
            return self._make_space(now, why)
        self._restart(now)
        return "stop", None, why

    def _moving(self, now, pose):
        if pose is None:
            if now - self.since > self.BLIND_S:
                return self.fail("No fresh LiDAR pose")
            return "stop", None, "Waiting for LiDAR pose"
        (x, y, a), (ux, uy), metres, why = self.move
        c, s = math.cos(a), math.sin(a)
        dx, dy = pose[0] - x, pose[1] - y
        done = ux * (c * dx + s * dy) + uy * (-s * dx + c * dy)
        turn = dl.wrap(a - pose[2])
        if now - self.since < 0.6:
            return "stop", None, why
        stuck = not self._progress(now, metres - done, 0.02) or (
            self.blocked_since is not None and now - self.blocked_since >= self.BLOCKED_S)
        if done >= metres - 0.03 or stuck and done >= 0.15:
            if self.last_dist is not None:
                self.last_dist -= ux * done
            self._restart(now)
            return "stop", None, "Looking for tag 0"
        if stuck:
            self.blocked_since = None
            return self._make_space(now, "Cannot move that way")
        return ((ux * self.MOVE_V, uy * self.MOVE_V, round(dl.clip(1.2 * turn, 0.2), 3)), None,
                "Moving %s · %.0f / %.0f cm" % ("back" if ux < 0 else "over" if uy else "forward", 100 * done, 100 * metres))

    def active(self):
        return self.phase not in ("failed", "docked")

    def _enter(self, phase, now):
        if self.phase != phase:
            self.log("[dock40] " + phase)
            self.phase, self.since = phase, now
            self.stable = self.reference = None
            if phase in ("measure", "settle"):
                self.samples = dl.Samples()

    def _progress(self, now, left, step):
        """False once `left` has not shrunk by `step` for 5 s."""
        if self.reference is None or left < self.reference[0] - step:
            self.reference = (left, now)
        return now - self.reference[1] <= 5.0

    def _lined_up(self, now, p, still, pose):
        """Phases that follow the pad's line. Everything here is relative to one measurement at rest."""
        self.filter_p = None
        if pose is None:
            self.stable = None
            if self.no_pose is None:
                self.no_pose = now
            if now - self.no_pose > self.BLIND_S:
                return self.fail("No fresh LiDAR pose")
            return "stop", None, "Waiting for LiDAR pose"
        self.no_pose = None
        seen = bool(p["ok"] and p.get("locked"))
        if seen:
            self.last_seen = now

        if self.phase == "measure":
            if still and seen and now - self.since > 0.8:           # after the body sway
                self.samples.add(now, p.get("pose"))
            if seen and now - self.since > 2.0 and p["dist"] < 0.9 and (abs(p["e_b"]) > 12.0 or len(self.samples.v) < 5):
                return self._again("Too close to line up.")
            got = self.samples.result(now - self.since > 5.0)
            if got is None:
                if now - self.since > 10.0:
                    self.log("[dock40] %d looks: %s" % (len(self.samples.v), ["%.2f/%.0f" % (q[1][1], q[1][2]) for q in self.samples.v[::6]]))
                    return self._again("Cannot measure the angle to the tag")
                return "stop", None, "Measuring the angle"
            l, yaw = got
            side = l - dl.LINE_L
            self.log("[dock40] measured at %.2f m: %.0f cm %s of the pad line, turned %.1f deg" % (
                p["dist"] if seen else 0.0, abs(side) * 100, "right" if side > 0 else "left", abs(yaw)))
            self.line = dl.Line(pose, l, yaw - dl.FAR_YAW)
            if dl.ok_to_go(l, yaw, self.fixes):
                if not seen:
                    return "stop", None, "Measuring the angle"
                self.range = (p["dist"], self.line.along(pose))
                self._enter("straight", now)
                return "stop", None, "Lined up"
            # already square and nearly there: a small last sidestep still fits a bit closer (22:18: 6 cm off at 0.98 m)
            small = abs(side) < 0.20 and abs(yaw) < 8.0
            if not seen or p["dist"] < (0.85 if small else dl.MIN_STAGE_M):
                return self._again("Too close to line up.")
            self.fixes += 1              # further aside than MAX_SIDE: in several sidesteps, looking for the tag in between
            self.line.c -= side - dl.clip(side, dl.MAX_SIDE)
            if self.fixes > 6:
                return self._again("Could not line up in 6 tries")
            self._enter("square", now)
            return "stop", None, "Turning square to the pad"

        side, turn = self.line.errors(pose)
        deg = abs(math.degrees(turn))
        if self.phase == "square":
            w = self.turner.step(now, pose[2], turn, math.radians(5))
            if w is None:
                self._enter("sidestep" if abs(side) > dl.GO_L else "measure", now)
                return "stop", None, "Square to the pad"
            if self.turner.stuck:
                self.turner = dl.Turner()
                return self._again("Turn stalled")
            if w == 0.0:
                return "stop", None, "Turning square"
            return (0.0, 0.0, w), None, "Turning square · %.0f°" % deg
        if self.phase == "sidestep":
            if abs(side) <= 0.04:
                self._enter("measure", now)
                return "stop", None, "On the pad line"
            if deg > 14.0:
                self._enter("square", now)
                return "stop", None, "Turned while sidestepping"
            if not self._progress(now, abs(side), 0.02):
                return self._again("Sidestep stalled")
            return ((0.0, math.copysign(dl.SIDE_V, side), round(dl.clip(0.9 * turn, 0.2), 3)), None,
                    "Sidestep %s · %.0f cm" % ("left" if side > 0 else "right", abs(side) * 100))

        # straight / settle: distance from the tag, carried over short gaps by odometry
        along = self.line.along(pose)
        if seen:
            self.range = (p["dist"], along)
        dist = self.range[0] - (along - self.range[1])
        if self.phase == "straight":
            if now - self.last_seen > 0.6:
                if now - self.last_seen >= self.LOST_S:
                    return self._again("Tag lost")
                return "stop", None, "Tag lost · holding position"
            self.pace = [q for q in self.pace if now - q[0] < 0.8] + [(now, along)]
            speed = (along - self.pace[0][1]) / (now - self.pace[0][0]) if now - self.pace[0][0] > 0.4 else 0.2
            if dist <= STOP_M + self.brake * max(speed, 0.05):
                self.stopped = (dist, max(speed, 0.05))
                self._enter("settle", now)
                return "stop", None, "Settling"
            if seen:
                self.line.see(pose, CAM_X, p["dist"] * LENS_F / FOCAL_PX, math.radians(p["e_b"]))
                side, turn = self.line.errors(pose)
                deg = abs(math.degrees(turn))
            if deg > 16.0 or abs(side) > (0.20 if dist > 0.9 else 0.13):
                return self._again("Drifted off the pad line")
            if not self._progress(now, dist, 0.015):
                return self._again("No progress towards tag")
            cmd = (dl.WALK_V,) + self.line.steer(pose)
            self.filter_p = {"dist": dist, "e_b": p["e_b"] if seen else 0.0, "locked": True, "centred": True,
                             "steer": math.degrees(turn), "cmd": cmd}
            return cmd, None, "Walking straight in · %.0f cm" % (100 * dist)

        # settle
        if still and seen:
            self.samples.add(now, p.get("pose") if now - self.since > 0.8 else None)
        in_range = seen and TARGET_M - 0.085 <= dist <= TARGET_M + 0.03
        self.stable = (self.stable if self.stable is not None else now) if still and in_range else None
        if self.stable is not None and now - self.stable >= self.STABLE_S:
            got = self.samples.result()
            if got is not None:
                l, yaw = got
                self._learn_brake(dist)
                self.log("[dock40] on the pad: %.0f cm from the tag, %+.0f cm off the line, turned %+.1f deg" % (
                    dist * 100, (l - dl.LINE_L) * 100, yaw))
                if not dl.ok_on_pad(l, yaw):
                    return self._again("On the pad but off its line.")
                self._enter("lie", now)
                return "stop", "standdown", "Lying down"
        if now - self.since > self.SETTLE_S and seen and still and not in_range:
            self._learn_brake(dist)
            if dist < TARGET_M:
                return self._again("Too close to the tag")
            self.walks += 1
            if self.walks > 3:
                return self._again("Cannot stop at the right distance")
            self._enter("straight", now)
            return "stop", None, "A bit further"
        if now - self.since > 8.0:
            return self._again("Could not confirm the position on the pad")
        return "stop", None, "Checking alignment"

    def _learn_brake(self, dist):
        if self.stopped is not None:
            self.brake = min(max(0.4 * self.brake + 0.6 * (self.stopped[0] - dist) / self.stopped[1], 0.0), 0.7)
            self.stopped = None

    def _to_tag(self, now, p, still, pose):
        """Far from the pad: turn towards the tag, then walk at it. The heading comes from the odometry, so a blurred
        picture while turning does not matter and it does not swing past the tag."""
        b = math.radians(p["e_b"])
        if self.turner.dir == 0 or self.aim is None:
            self.aim = dl.wrap(pose[2] + b)
        err = dl.wrap(self.aim - pose[2])
        if self.phase != "align" and abs(b) <= math.radians(15):
            self._enter("approach", now)
            if self.blocked_since is not None:
                self.reference = None                        # waiting for a person is not "no progress"
            if not self._progress(now, p["dist"], 0.015):
                return self._again("No progress towards tag")
            wz = dl.clip(1.2 * b, 0.35)
            return (dl.WALK_V, 0.0, 0.0 if abs(wz) < 0.03 else round(wz, 3)), None, "Approaching"
        self._enter("align", now)
        w = self.turner.step(now, pose[2], err, math.radians(6))
        if w is None:
            self.phase, self.reference = "approach", None
            return "stop", None, "Facing the tag"
        if self.turner.stuck:
            self.turner = dl.Turner()
            return self._again("Turn stalled")
        return ("stop" if w == 0.0 else (0.0, 0.0, w)), None, "Centring tag"

    def fail(self, why):
        self.phase, self.result = "failed", why
        self.log("[dock40] " + why)
        return "stop", None, why

    def turn_limited(self, now, p):
        """Called only when the obstacle filters cut an in-place tag alignment turn."""
        if self.advance is not None:
            return self._again("Turn still blocked after repositioning")
        if (p["dist"] if "dist" in p else self.last_dist or 0.0) < 0.95:
            return self._again("Turn blocked too close to the pad")
        self._enter("turn_check", now)
        return "stop", None, "Checking room to turn"

    def _make_room(self, now, p, still, view, pose, obs):
        if not dock_space.valid_pose(view, pose) or obs is None:
            return self._again("Reposition stopped: no fresh LiDAR pose")
        if not p.get("locked"):
            if self.phase in ("turn_check", "recheck") and now - self.since < 2.0:
                return "stop", None, "Waiting for a stable tag"
            return self._again("Reposition stopped: tag lost")
        if self.phase == "turn_check":
            if now - self.since > 2.0:
                return self._again("Could not stop before repositioning")
            if not still or now - self.since < 0.35:
                return "stop", None, "Stopping before repositioning"
            if p["centred"]:
                self._enter("align", now)
                return "stop", None, "Tag centred"
            for distance in dock_space.DISTANCES:
                if dock_space.route_clear(view, pose, p, distance, obs):
                    self.advance = dock_space.Advance(now, pose, distance)
                    self._enter("reposition", now)
                    self.log("[dock40] turn blocked, moving forward %.0f cm" % (100 * distance))
                    break
            else:
                return self._again("No clear path to a turning point")
        if self.phase == "recheck":
            if now - self.since > 2.0:
                return self._again("Could not stabilise at turning point")
            if still and now - self.since >= 0.6:
                self._enter("align", now)
            return "stop", None, "Rechecking tag after repositioning"

        moved = self.advance.progress(pose, now)
        if moved is None:
            return self._again("Reposition stalled or drifted")
        remaining = self.advance.distance - moved
        if remaining <= dock_space.BRAKE or p["centred"]:
            self._enter("recheck", now)
            return "stop", None, "Stopping at turning point"
        if not dock_space.route_clear(view, pose, p, remaining, obs):
            return self._again("Turning path no longer clear")
        cmd = dock_space.forward_command(view, pose, obs)
        if cmd is None:
            return self._again("Reposition blocked")
        return cmd, None, "Making room to turn · %.0f / %.0f cm" % (100 * moved, 100 * self.advance.distance)

    def step(self, now, p, yaw, charging, camera_ok=True, still=True, view=None, pose=None, obs=None):
        """Return (velocity tuple or 'stop', one-shot posture action, panel message)."""
        if not self.active():
            return "stop", None, self.result
        self.blocked_for = max(0.0, self.blocked_for + (1.0 if self.blocked_since is not None else -0.5) * min(now - self.now, 0.5))
        self.now = now
        if pose is not None:
            self.pose = pose
        if view is not None:
            self.view = view
        if self.phase == "getup":
            if charging is True:                    # it does charge after all: down again
                self._enter("lie", now)
                return "stop", "standdown", "Charging after all"
            if now - self.since >= 3.0 and not self.balanced:
                self.balanced = True
                return "stop", "balancestand", "Standing up"
            if now - self.since < self.GETUP_S:
                return "stop", None, "Standing up"
            if pose is None:
                return self.fail("Standing pose unavailable") if now - self.since > 15 else ("stop", None, "Standing up")
            free, _ = self._free(-1, 0, 1.0)
            return self._start_move(now, -1, 0, free, "No charge on the pad") if free >= .2 else self._make_space(now, "No charge on the pad")
        if self.phase == "lie":
            if charging is True:
                self._enter("docked", now)
                self.result = "Charging confirmed"
                return "stop", None, self.result
            if now - self.since >= self.VERIFY_S:
                return self._again("No charging confirmed after 30 s. Check pad contact.")
            return "stop", None, "Waiting for charge current"
        if charging is not False:
            return self.fail("Already charging" if charging else "Battery data unavailable")
        if now - self.started >= self.TIMEOUT_S:
            return self.fail("Docking timed out")
        if p.get("ok"):
            self.last_dist, self.last_bearing = p["dist"], p["e_b"]
        if self.phase == "move":
            return self._moving(now, pose)
        if self.phase in ("approach", "lost", "align") and self.blocked_for > self.BLOCKED_FWD_S and self.last_dist is not None:
            self.blocked_for = 0.0                              # it does not go away: on the map there is a way round it
            return self.fail("Path blocked by something in front of the charger") if self.detour else self._again("Path blocked")
        if self.blocked_since is not None and self.phase != "search" and now - self.blocked_since >= (
                self.BLOCKED_FWD_S if self.phase in ("approach", "straight") else self.BLOCKED_S):
            self.blocked_since = None
            return self._again("Path blocked" + (": " + self.block_reason if self.block_reason else ""))
        if not camera_ok:
            # Stop on the first missing frame. Allow startup / short capture gaps
            # while stationary, never count them as stable alignment.
            self.stable = self.reference = None
            if self.camera_lost is None:
                self.camera_lost = now
            if self.phase == "search" and self.look_t is not None:
                self.look_t = now                   # a look without pictures does not count
            if self.phase == "search" and now - self.started < 5.0:
                waiting = True
            else:
                waiting = now - self.camera_lost < self.CAMERA_S and self.phase != "reposition"
            if waiting:
                return "stop", None, "Waiting for front camera"
            self.camera_lost = None
            return self._again("Front camera unavailable")
        self.camera_lost = None
        if self.phase in ("turn_check", "reposition", "recheck"):
            return self._make_room(now, p, still, view, pose, obs)
        if self.phase in ("measure", "square", "sidestep", "straight") or (self.phase == "settle" and self.line):
            return self._lined_up(now, p, still, pose)
        if not p["ok"] and self.phase == "align" and self.aim is not None and pose is not None and now - self.last_seen < 3.0:
            w = self.turner.step(now, pose[2], dl.wrap(self.aim - pose[2]), math.radians(6))   # goes on turning to where the tag was
            return ("stop" if not w else (0.0, 0.0, w)), None, "Centring tag"
        if not p["ok"]:
            self.stable = self.reference = None
            if self.seen:
                self._enter("lost", now)
                if now - self.last_seen >= self.LOST_S:
                    return self._again("Tag lost")
                return "stop", None, "Tag lost · holding position"
            if self.phase == "lock":                # a glimpse that was not confirmed: go on searching from here
                if now - self.last_seen < 1.5:
                    return "stop", None, "Confirming tag"
                self._enter("search", now)
                self.look_t, self.step_from = now, self.swept
            if p["why"] != "No tag":
                return self.fail(p["why"])
            if not math.isfinite(yaw):
                return self.fail("No heading")
            if self.last_yaw is not None:
                delta = yaw - self.last_yaw
                self.swept += math.atan2(math.sin(delta), math.cos(delta))
            self.last_yaw = yaw
            self.lo, self.hi = min(self.lo, self.swept), max(self.hi, self.swept)
            if self.hi - self.lo >= 2 * math.pi or now - self.search_t >= self.SEARCH_S:
                return self.fail("Tag 0 not found")
            if self.look_t is not None:
                if now - self.look_t < self.LOOK_S:
                    return "stop", None, "Looking for tag 0 · %.0f°" % math.degrees(self.swept)
                self.look_t, self.step_from, self.turn_ref = None, self.swept, (self.swept, now)
            fresh_side = self.swept >= self.hi - 0.02 if self.dir > 0 else self.swept <= self.lo + 0.02
            if not fresh_side:                      # turning back over what it has already looked at
                self.step_from = self.swept
            if abs(self.swept - self.step_from) >= self.STEP:
                self.look_t = now
                return "stop", None, "Looking for tag 0 · %.0f°" % math.degrees(self.swept)
            if self.dir * (self.swept - self.turn_ref[0]) > math.radians(5):
                self.turn_ref = (self.swept, now)
            elif now - self.turn_ref[1] > self.TURN_STALL_S:
                self.blocked_since = None
                self.flips += 1
                if self.flips >= 2:
                    return self._make_space(now, "No room to turn")
                self.dir = -self.dir
                self.log("[dock40] cannot turn %s, searching the other way" % ("right" if self.dir > 0 else "left"))
                self.turn_ref = (self.swept, now)
                return "stop", None, "Searching the other way"
            return (0.0, 0.0, self.dir * TURN), None, "Searching %s · %.0f°" % (
                "left" if self.dir > 0 else "right", math.degrees(self.swept))

        if not p["locked"]:
            self.stable = None
            if now - self.last_seen >= self.LOST_S and self.phase != "search":
                return self._again("Unstable tag")
            if self.phase == "search":
                self._enter("lock", now)
                self.last_seen = now
            return "stop", None, "Confirming tag"
        self.seen = True
        self.last_seen = now
        if self.phase in ("search", "lock"):
            self.blocked_since = None
        # closer than MIN_STAGE_M it is already at the pad: never turn there, just check whether it is lined up
        if self.SQUARE_UP and p["dist"] <= dl.STAGE_M and (abs(p["e_b"]) <= 15.0 or p["dist"] < dl.MIN_STAGE_M):
            self._enter("measure", now)
            return "stop", None, "Measuring the angle"
        if self.SQUARE_UP and pose is not None:
            cmd = self._to_tag(now, p, still, pose)
            if cmd is not None:
                return cmd
        # Allow body sway to subside. Require a continuous run of centred, stationary
        # observations before issuing StandDown, never just a single in-range frame.
        if self.phase == "settle":
            if p["at_dock"] and still:
                if self.stable is None:
                    self.stable = now
                if now - self.since >= self.SETTLE_S and now - self.stable >= self.STABLE_S:
                    self._enter("lie", now)
                    return "stop", "standdown", "Lying down"
            else:
                self.stable = None
            if now - self.since < self.SETTLE_S or p["at_dock"]:
                return "stop", None, "Checking alignment"
        if p["too_close"]:
            return self._again("Too close to the tag")
        if not any(p["cmd"]):
            self._enter("settle", now)
            return "stop", None, "Settling"
        phase = "approach" if p["cmd"][0] else "align"
        self._enter(phase, now)
        progress = p["dist"] if phase == "approach" else abs(p["e_b"])
        threshold = 0.015 if phase == "approach" else 1.5
        if self.reference is None or progress < self.reference[0] - threshold:
            self.reference = (progress, now)
        elif now - self.reference[1] > 5.0:
            return self._again("No progress towards tag")
        return p["cmd"], None, "Approaching" if phase == "approach" else "Centring tag"
