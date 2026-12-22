"""Closed-loop docking for the Go2 front camera. Only wander.Controller sends commands.

The station carries one 100 mm tag36h11, ID 0 (filtered by dock_vision.TagFinder).
Range is optical depth from the camera, not clearance from the robot body.
"""
import math
from statistics import median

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
    """One bounded search and approach. No blind translations, recovery or automatic retries."""
    SEARCH_S = 35.0
    TIMEOUT_S = 100.0
    LOST_S = 4.0
    VERIFY_S = 15.0
    SETTLE_S = 1.5
    STABLE_S = 0.6

    def __init__(self, now, log=print):
        self.log = log
        self.phase = "search"
        self.started = self.since = self.last_seen = now
        self.last_yaw = None
        self.swept = 0.0
        self.seen = False
        self.lidar_off = False
        self.stable = self.blocked_since = self.reference = None
        self.result = ""
        self.edge_logged = False
        self.block_reason = ""
        self.advance = None
        self.camera_lost = None

    def active(self):
        return self.phase not in ("failed", "docked")

    def _enter(self, phase, now):
        if self.phase != phase:
            self.log("[dock40] " + phase)
            self.phase, self.since = phase, now
            self.stable = self.reference = None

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
                return self.fail("No charging confirmed after 15 s. Check pad contact.")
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
            if self.phase == "search":
                waiting = now - self.started < 5.0
            else:
                waiting = now - self.camera_lost < 1.0 and self.phase != "reposition"
            if waiting:
                return "stop", None, "Waiting for front camera"
            return self.fail("Front camera unavailable")
        self.camera_lost = None
        if self.phase in ("turn_check", "reposition", "recheck"):
            return self._make_room(now, p, still, view, pose, obs)
        if not p["ok"]:
            self.stable = self.reference = None
            if self.seen:
                self._enter("lost", now)
                if now - self.last_seen >= self.LOST_S:
                    return self.fail("Tag lost")
                return "stop", None, "Tag lost · holding position"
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
            if elapsed > 5.0 and self.swept < math.radians(5):
                return self.fail("Search turn stalled")
            if elapsed < 0.6:
                return "stop", None, "Checking for tag 0"
            return (0.0, 0.0, TURN), None, "Searching · %.0f°" % math.degrees(self.swept)

        self.seen = True
        if not p["locked"]:
            self.stable = None
            if now - self.last_seen >= self.LOST_S and self.phase != "search":
                return self.fail("Unstable tag")
            if self.phase == "search":
                self._enter("lock", now)
                self.last_seen = now
            return "stop", None, "Confirming tag"
        self.last_seen = now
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
