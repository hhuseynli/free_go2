"""Closed-loop docking for the Go2 front camera. Only wander.Controller sends commands.

The station carries one 100 mm tag36h11, ID 0 (filtered by dock_vision.TagFinder).
Range is optical depth from the camera, not clearance from the robot body.
"""
import math
from statistics import median

import dock_line as dl
import dock_space
from dock_vision import FOCAL_PX, TAG_SIZE_M

TARGET_M = 0.40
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
        samples.append((f * TAG_SIZE_M / side, math.degrees(math.atan2(width / 2 - cx, f))))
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
    """One bounded search and approach. No recovery or automatic retries.

    search -> lock -> align/approach to 1.2 m -> measure -> square -> sidestep -> measure -> straight -> settle -> lie.
    SQUARE_UP=False is the old way: only centre the tag in the image, whatever the angle."""
    SQUARE_UP = True
    # Turning blurs the camera (tag seen in 0 of 111 checks during a non-stop sweep): turn a step, stop, look.
    STEP = math.radians(30)     # the image is ~80 deg wide, so every direction gets two sharp looks
    LOOK_S = 1.0                # s standing still per look
    SEARCH_S = 70.0
    TIMEOUT_S = 200.0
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
        self.look_t = now          # start of the current look; None while turning a step
        self.step_from = 0.0
        self.seen = False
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
            if now - self.no_pose > 1.5:
                return self.fail("No fresh LiDAR pose")
            return "stop", None, "Waiting for LiDAR pose"
        self.no_pose = None
        seen = bool(p["ok"] and p.get("locked"))
        if seen:
            self.last_seen = now

        if self.phase == "measure":
            if still and seen and now - self.since > 0.8:           # after the body sway
                self.samples.add(now, p.get("pose"))
            got = self.samples.result()
            if got is None:
                if now - self.since > 8.0:
                    return self.fail("Cannot measure the angle to the tag")
                return "stop", None, "Measuring the angle"
            l, yaw = got
            side = l - dl.LINE_L
            self.log("[dock40] measured at %.2f m: %.0f cm %s of the pad line, turned %.1f deg" % (
                p["dist"] if seen else 0.0, abs(side) * 100, "right" if side > 0 else "left", abs(yaw)))
            self.line = dl.Line(pose, l, yaw)
            if dl.ok_to_go(l, yaw):
                if not seen:
                    return "stop", None, "Measuring the angle"
                self.range = (p["dist"], self.line.along(pose))
                self._enter("straight", now)
                return "stop", None, "Lined up"
            if not seen or p["dist"] < dl.MIN_STAGE_M:
                return self.fail("Too close to line up. Move it back to about 1.5 m.")
            if abs(side) > dl.MAX_SIDE:
                return self.fail("Too far to the side. Start more in front of the pad.")
            self.fixes += 1
            if self.fixes > 4:
                return self.fail("Could not line up in 4 tries")
            self._enter("square", now)
            return "stop", None, "Turning square to the pad"

        side, turn = self.line.errors(pose)
        deg = abs(math.degrees(turn))
        if self.phase == "square":
            if deg <= 3.0:
                self._enter("sidestep" if abs(side) > dl.GO_L else "measure", now)
                return "stop", None, "Square to the pad"
            if not self._progress(now, deg, 1.0):
                return self.fail("Turn stalled")
            return (0.0, 0.0, math.copysign(TURN, turn)), None, "Turning square · %.0f°" % deg
        if self.phase == "sidestep":
            if abs(side) <= 0.03:
                self._enter("measure", now)
                return "stop", None, "On the pad line"
            if deg > 10.0:
                self._enter("square", now)
                return "stop", None, "Turned while sidestepping"
            if not self._progress(now, abs(side), 0.02):
                return self.fail("Sidestep stalled")
            return ((0.0, math.copysign(dl.SIDE_V, side), round(dl.clip(1.2 * turn, 0.3), 3)), None,
                    "Sidestep %s · %.0f cm" % ("left" if side > 0 else "right", abs(side) * 100))

        # straight / settle: distance from the tag, carried over short gaps by odometry
        along = self.line.along(pose)
        if seen:
            self.range = (p["dist"], along)
        dist = self.range[0] - (along - self.range[1])
        if self.phase == "straight":
            if now - self.last_seen > 0.6:
                if now - self.last_seen >= self.LOST_S:
                    return self.fail("Tag lost")
                return "stop", None, "Tag lost · holding position"
            if dist <= TARGET_M + 0.01:
                self._enter("settle", now)
                return "stop", None, "Settling"
            if deg > 12.0 or abs(side) > 0.12:
                return self.fail("Drifted off the pad line")
            if not self._progress(now, dist, 0.015):
                return self.fail("No progress towards tag")
            wz = dl.clip(1.2 * turn + 1.5 * side, dl.STEER)
            cmd = (dl.WALK_V, 0.0, 0.0 if abs(wz) < 0.02 else round(wz, 3))
            self.filter_p = {"dist": dist, "e_b": p["e_b"] if seen else 0.0, "locked": True, "centred": True,
                             "steer": math.degrees(turn), "cmd": cmd}
            return cmd, None, "Walking straight in · %.0f cm" % (100 * dist)

        # settle
        if still and seen:
            self.samples.add(now, p.get("pose") if now - self.since > 0.8 else None)
        in_range = seen and TARGET_M - 0.09 <= dist <= TARGET_M + 0.045
        self.stable = (self.stable if self.stable is not None else now) if still and in_range else None
        if self.stable is not None and now - self.stable >= self.STABLE_S:
            got = self.samples.result()
            if got is not None:
                l, yaw = got
                self.log("[dock40] on the pad: %.0f cm from the tag, %+.0f cm off the line, turned %+.1f deg" % (
                    dist * 100, (l - dl.LINE_L) * 100, yaw))
                if not dl.ok_on_pad(l, yaw):
                    return self.fail("On the pad but off its line. Move it back to about 1.5 m.")
                self._enter("lie", now)
                return "stop", "standdown", "Lying down"
        if now - self.since > self.SETTLE_S and seen and still and not in_range:
            if dist < TARGET_M:
                return self.fail("Too close. Reposition before retrying.")
            self.walks += 1
            if self.walks > 3:
                return self.fail("Cannot stop at the right distance")
            self._enter("straight", now)
            return "stop", None, "A bit further"
        if now - self.since > 8.0:
            return self.fail("Could not confirm the position on the pad")
        return "stop", None, "Checking alignment"

    def fail(self, why):
        self.phase, self.result = "failed", why
        self.log("[dock40] " + why)
        return "stop", None, why

    def turn_limited(self, now, p):
        """Called only when the obstacle filters cut an in-place tag alignment turn."""
        if self.advance is not None:
            return self.fail("Turn still blocked after repositioning")
        if p["dist"] < 0.95:
            return self.fail("Turn blocked too close to the pad")
        self._enter("turn_check", now)
        return "stop", None, "Checking room to turn"

    def _make_room(self, now, p, still, view, pose, obs):
        if not dock_space.valid_pose(view, pose) or obs is None:
            return self.fail("Reposition stopped: no fresh LiDAR pose")
        if not p.get("locked"):
            if self.phase in ("turn_check", "recheck") and now - self.since < 2.0:
                return "stop", None, "Waiting for a stable tag"
            return self.fail("Reposition stopped: tag lost")
        if self.phase == "turn_check":
            if now - self.since > 2.0:
                return self.fail("Could not stop before repositioning")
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
                return self.fail("No clear path to a turning point")
        if self.phase == "recheck":
            if now - self.since > 2.0:
                return self.fail("Could not stabilise at turning point")
            if still and now - self.since >= 0.6:
                self._enter("align", now)
            return "stop", None, "Rechecking tag after repositioning"

        moved = self.advance.progress(pose, now)
        if moved is None:
            return self.fail("Reposition stalled or drifted")
        remaining = self.advance.distance - moved
        if remaining <= dock_space.BRAKE or p["centred"]:
            self._enter("recheck", now)
            return "stop", None, "Stopping at turning point"
        if not dock_space.route_clear(view, pose, p, remaining, obs):
            return self.fail("Turning path no longer clear")
        cmd = dock_space.forward_command(view, pose, obs)
        if cmd is None:
            return self.fail("Reposition blocked")
        return cmd, None, "Making room to turn · %.0f / %.0f cm" % (100 * moved, 100 * self.advance.distance)

    def step(self, now, p, yaw, charging, camera_ok=True, still=True, view=None, pose=None, obs=None):
        """Return (velocity tuple or 'stop', one-shot posture action, panel message)."""
        if not self.active():
            return "stop", None, self.result
        if self.phase == "lie":
            if charging is True:
                self._enter("docked", now)
                self.result = "Charging confirmed"
                return "stop", None, self.result
            if now - self.since >= self.VERIFY_S:
                return self.fail("No charging confirmed after 30 s. Check pad contact.")
            return "stop", None, "Waiting for charge current"
        if charging is not False:
            return self.fail("Already charging" if charging else "Battery data unavailable")
        if now - self.started >= self.TIMEOUT_S:
            return self.fail("Docking timed out")
        if self.blocked_since is not None and now - self.blocked_since >= 3.0:
            return self.fail("Path blocked" + (": " + self.block_reason if self.block_reason else ""))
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
                waiting = now - self.camera_lost < 2.5 and self.phase != "reposition"
            if waiting:
                return "stop", None, "Waiting for front camera"
            return self.fail("Front camera unavailable")
        self.camera_lost = None
        if self.phase in ("turn_check", "reposition", "recheck"):
            return self._make_room(now, p, still, view, pose, obs)
        if self.phase in ("measure", "square", "sidestep", "straight") or (self.phase == "settle" and self.line):
            return self._lined_up(now, p, still, pose)
        if not p["ok"]:
            self.stable = self.reference = None
            if self.seen:
                self._enter("lost", now)
                if now - self.last_seen >= self.LOST_S:
                    return self.fail("Tag lost")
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
            elapsed = now - self.started
            if self.swept >= 2 * math.pi or elapsed >= self.SEARCH_S:
                return self.fail("Tag 0 not found")
            if elapsed > 8.0 and self.swept < math.radians(5):
                return self.fail("Search turn stalled")
            if self.look_t is not None:
                if now - self.look_t < self.LOOK_S:
                    return "stop", None, "Looking for tag 0 · %.0f°" % math.degrees(self.swept)
                self.look_t, self.step_from = None, self.swept
            elif self.swept - self.step_from >= self.STEP:
                self.look_t = now
                return "stop", None, "Looking for tag 0 · %.0f°" % math.degrees(self.swept)
            return (0.0, 0.0, TURN), None, "Searching · %.0f°" % math.degrees(self.swept)

        if not p["locked"]:
            self.stable = None
            if now - self.last_seen >= self.LOST_S and self.phase != "search":
                return self.fail("Unstable tag")
            if self.phase == "search":
                self._enter("lock", now)
                self.last_seen = now
            return "stop", None, "Confirming tag"
        self.seen = True
        self.last_seen = now
        # closer than MIN_STAGE_M it is already at the pad: never turn there, just check whether it is lined up
        if self.SQUARE_UP and p["dist"] <= dl.STAGE_M and (p["centred"] or p["dist"] < dl.MIN_STAGE_M):
            self._enter("measure", now)
            return "stop", None, "Measuring the angle"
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
            return self.fail("Too close. Reposition before retrying.")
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
            return self.fail("No progress towards tag")
        return p["cmd"], None, "Approaching" if phase == "approach" else "Centring tag"
