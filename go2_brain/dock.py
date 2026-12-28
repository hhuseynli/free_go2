"""
Docking from the AprilTag alone (front camera); the LiDAR wall is not used.

As the user asked (2026-12-22): when the robot sees the tag it turns to keep it centred in the image and
walks at it until the tag is STOP_DIST (33 cm) from the camera, then turns on the spot until the tag is
centred, holds still 1 s and lies down (DockRun); charging decides whether that worked. The distance comes
from the tag's size in pixels (rough focal length; the taught docked spot read 0.34 m).
tag_view() (robot pose from the four corners) is kept for diagnostics, not used for driving.
"""
import json
import math
import os
import threading
import time

import numpy as np

import dock_vision

HERE = os.path.dirname(os.path.abspath(__file__))
TEACH_FILE = os.path.join(HERE, "dock", "dock_teach.json")

CAM_X = 0.30            # m, front camera ahead of the body centre (rough; see docstring)
FOCAL_PX = 1100.0       # same rough guess as dock_vision
TAG_STALE = 0.6         # s

# Speeds seen on the robot (2026-12-22): forward 0.10 stood still, 0.18 walked; turning 0.15 stood still and
# 0.30 only crept (1 deg in 5 s). So near the tag the speed stays high and the PULSE LENGTH sets the distance.
V_WALK, V_PULSE = 0.25, 0.18        # m/s: walking in, short steps near the tag
W_TURN = 0.50                       # rad/s, turning on the spot
W_WALK_MAX = 0.30                   # rad/s, steering while walking
PULSE_MIN, PULSE_MAX = 0.35, 0.60   # s of motion per pulse
NEAR_DIST = 0.25                    # m still to go: closer than this, walk at V_PULSE


TAG_SIZE_M = 0.100     # black square of the printed tag
SMOOTH_S = 0.3         # s of frames whose median is used (short: it lags the robot's turning)


def tag_view(tag):
    """(D, l, yaw_deg, n, t) of the robot against the tag, from its corners. None if the pose fails."""
    import cv2
    h = TAG_SIZE_M / 2
    obj = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float64)   # lt, rt, rb, lb
    lb, rb, rt, lt = tag["corners"]
    img = np.array([lt, rt, rb, lb], np.float64)
    w, hh = tag["img"]
    k, dist = dock_vision.lens(w, hh)
    # ITERATIVE, not IPPE: OpenCV 4.1.1's IPPE returned a wrong pose (2.7 px off, 12 deg) for exact corners
    ok, rvec, tvec = cv2.solvePnP(obj, img, k, dist, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        return None
    r = cv2.Rodrigues(rvec)[0]
    tv = tvec.ravel()
    nc = -r[:, 2]                                   # camera frame (x right, y down, z ahead): into the tag
    n = np.array([nc[2], -nc[0]])
    if np.linalg.norm(n) < 0.5:
        return None
    n = n / np.linalg.norm(n)
    p = np.array([CAM_X + tv[2], -tv[0]])            # tag centre in the body frame
    t = np.array([-n[1], n[0]])
    return float(n @ p), float(t @ p), math.degrees(math.atan2(n[1], n[0])), n, t


def bearing(tag):
    """Tag direction from the camera, rad, + = left."""
    return math.atan2(tag["img"][0] / 2.0 - tag["cx"], FOCAL_PX)


def load_teach(path=TEACH_FILE):
    with open(path) as f:
        rec = json.load(f)
    if not rec.get("tag"):
        raise ValueError("teach file has no tag")
    v = tag_view(rec["tag"])
    if v is None:
        raise ValueError("taught tag pose failed")
    return {"D": v[0], "l": v[1], "yaw": v[2], "time": rec.get("time", ""),
            "bearing": bearing(rec["tag"]), "side": rec["tag"]["side"]}


STOP_DIST = 0.33       # m: walk at the tag until it is this far from the camera (user, 2026-12-22)
# Stopping rocks the body back 3-5 cm (2026-12-22 20:19 run), so walk on until the tag reads a bit too close;
# standing still it then reads about STOP_DIST. The dock that charged stood at +2 cm, one at +4 cm did not.
DIST_TOL = (-0.05, -0.01)      # m around STOP_DIST: stop driving
DIST_TOL_OUT = (-0.065, 0.03)  # m: standing still, counts as in place
CENTER_DEG = 6.0       # deg: tag counts as centred (the pad charged with the robot 8-11 deg off)
CENTER_OUT_DEG = 8.0   # deg: once centred, re-align only beyond this
WALK_MAX_DEG = 15.0    # deg: turn on the spot first if the tag is further off-centre than this


def tag_dist(side):
    """Camera to tag, m, from the tag's size in pixels (same rough focal length everywhere)."""
    return FOCAL_PX * TAG_SIZE_M / side


def plan(tags, teach=None):
    """Tag-only docking, as the user asked: walk at the tag keeping it centred until it is STOP_DIST away,
    then turn on the spot until it is centred. Pure function; tags = recent detections, newest last
    (their median is used). teach is not needed any more (kept for the callers).
    Returns dict: ok, why, far (still walking in), e_d (m still to go, + = forward), e_l (0), e_yaw
    (deg to turn, + = left), aimed (inner band: stop), at_dock (outer band: may lie down),
    cmd (vx, vy, wz), pulse (s to hold cmd before standing and looking again, 0 = keep going)."""
    if not tags:
        return {"ok": False, "why": "no tag"}
    side = float(np.median([t["side"] for t in tags]))
    br = float(np.median([bearing(t) for t in tags]))                   # rad, + = tag is to the left
    b = math.degrees(br)
    d = tag_dist(side)
    e_d = d - STOP_DIST
    far = e_d > DIST_TOL[1]
    aimed = DIST_TOL[0] <= e_d <= DIST_TOL[1] and abs(b) < CENTER_DEG
    at_dock = DIST_TOL_OUT[0] <= e_d <= DIST_TOL_OUT[1] and abs(b) < CENTER_OUT_DEG

    def pulse(amount, speed):
        return min(PULSE_MAX, max(PULSE_MIN, abs(amount) / speed))

    vx = wz = hold = 0.0
    if aimed:
        pass
    elif far and abs(b) <= WALK_MAX_DEG:                    # walk in, steering at the tag
        vx = V_PULSE if e_d < NEAR_DIST else V_WALK         # no pulses: each stop rocked it straight back
        wz = 0.0 if abs(b) < 2.0 else max(-W_WALK_MAX, min(W_WALK_MAX, br))
    elif e_d < DIST_TOL[0]:                                 # too close: back up
        vx, hold = -V_PULSE, pulse(e_d, V_PULSE)
    else:                                                   # turn on the spot
        wz, hold = math.copysign(W_TURN, br), pulse(br, W_TURN)
    return {"ok": True, "why": "", "far": far, "e_b": round(b, 1), "e_d": round(e_d, 3), "e_l": 0.0,
            "e_yaw": round(b, 1), "at_dock": at_dock, "aimed": aimed, "dist": round(d, 3),
            "cmd": (round(vx, 3), 0.0, round(wz, 3)), "pulse": round(hold, 2)}


class DockRun:
    """One docking job. Decides only; wander.py executes. step() -> (cmd, action, info):
    cmd    None (send nothing) | "stop" | (vx, vy, wz)
    action None | "standdown" | "standup" | "lidar_off" | "lidar_on"
    phase  approach -> settle -> lie -> docked | (failed attempt) standup -> backoff -> approach ... | failed
    Never decides on its own to ignore the remote: wander.py aborts the run when anyone else takes over."""

    LOST_S = 6.0          # s without a usable plan -> attempt failed
    ATTEMPT_S = 90.0      # s per attempt, approach to lying
    STALL_S = 3.0         # s inside the outer band without getting closer -> good enough
    SETTLE_S = 1.5        # s standing still before lying down; stopping sways the body (tag jumps 3-6 deg for ~1 s)
    VERIFY_S = 15.0       # s after lying down to see charging
    STANDUP_S = 5.0
    BACKOFF_S = 2.0       # s backwards at BACKOFF_V before trying again
    BACKOFF_V = -0.20       # slower than ~0.18 the Go2 does not move at all
    PULSE_WAIT_S = 1.3    # s standing after a pulse: the sway is over and the tag median is all new frames
    NOT_MOVING_S = 5.0    # s of steady driving without the tag changing -> stop and say so
    NOT_MOVING_PULSE_S = 8.0   # same while pulsing (~4 pulses)
    MOVED_M, MOVED_DEG = 0.015, 1.5
    LIDAR_OFF_S = 10.0    # s of charging before the LiDAR goes off
    LIDAR_ON_SOC = 85     # %: LiDAR on again, ready for undocking at 90 %
    MAX_ATTEMPTS = 3

    def __init__(self, now, log=print):
        self.log = log
        self.phase, self.attempt = "approach", 1
        self.t_phase = self.t_attempt = self.t_ok = now
        self.best, self.t_best = None, now
        self.lidar_off = False
        self.result = ""
        self.blocked = False                   # set by wander.py: the safety filter stopped the last command
        self.ref, self.t_ref = None, now       # last (e_d, e_yaw) that differed: is the robot moving?
        self.pulse = None                      # (cmd, end of motion, end of wait)

    def active(self):
        return self.phase not in ("docked", "failed")

    def _go(self, phase, now, msg=""):
        self.phase, self.t_phase = phase, now
        if phase == "approach":
            self.t_ok = self.t_best = now          # every approach starts with a fresh clock
            self.ref = self.pulse = None
            self.blocked = False
        if msg:
            self.log("[dock] " + msg)

    def _fail_attempt(self, now, why, lying):
        self.log("[dock] attempt %d failed: %s" % (self.attempt, why))
        if self.attempt >= self.MAX_ATTEMPTS:
            self.result = "failed after %d attempts: %s" % (self.attempt, why)
            self._go("failed", now, "GIVING UP - " + self.result)
            return "stop", None
        self.attempt += 1
        self.t_attempt = now
        if lying:
            self._go("standup", now, "standing up for attempt %d" % self.attempt)
            return None, "standup"
        self._go("backoff", now, "backing off for attempt %d" % self.attempt)
        return "stop", None

    def _drive(self, now, plan, info):
        """The plan's command, in pulses where it asks for them; ends the run if the robot does not move."""
        hold = plan.get("pulse", 0.0)
        here = (plan["e_d"], plan["e_yaw"])
        if (self.ref is None or self.blocked or abs(here[0] - self.ref[0]) > self.MOVED_M
                or abs(here[1] - self.ref[1]) > self.MOVED_DEG):
            self.ref, self.t_ref = here, now
        elif now - self.t_ref > (self.NOT_MOVING_PULSE_S if hold else self.NOT_MOVING_S):
            self.result = "NOT MOVING: %s sent, tag does not change" % (tuple(plan["cmd"]),)
            self._go("failed", now, "GIVING UP - " + self.result)
            return "stop", None, self.result
        if not hold:
            self.pulse = None
            return tuple(plan["cmd"]), None, info
        if self.pulse is None or now >= self.pulse[2]:
            self.pulse = (tuple(plan["cmd"]), now + hold, now + hold + self.PULSE_WAIT_S)
        return (self.pulse[0] if now < self.pulse[1] else "stop"), None, info

    def step(self, now, plan, charging, lying, soc=None):
        ph, dt = self.phase, now - self.t_phase
        ok = bool(plan and plan.get("ok"))
        if ok:
            self.t_ok = now
        if ph == "approach":
            if now - self.t_attempt > self.ATTEMPT_S:
                return self._fail_attempt(now, "took too long", lying) + ("",)
            if not ok:
                self.ref = self.pulse = None
                if now - self.t_ok > self.LOST_S:
                    # cannot see the dock: retrying blind makes no sense - stop and give up
                    self.result = "cannot see the dock: " + (plan or {}).get("why", "")
                    self._go("failed", now, "GIVING UP - " + self.result)
                    return "stop", None, self.result
                return "stop", None, "waiting: " + (plan or {}).get("why", "")
            err = abs(plan["e_d"]) + abs(plan["e_l"]) + math.radians(abs(plan["e_yaw"])) * 0.3
            if self.best is None or err < self.best - 0.005:
                self.best, self.t_best = err, now
            stalled = plan["at_dock"] and now - self.t_best > self.STALL_S
            if plan["aimed"] or stalled:
                self._go("settle", now, "in place (%+.0f / %+.0f cm, %+.1f deg)%s" % (
                    plan["e_d"] * 100, plan["e_l"] * 100, plan["e_yaw"], " - stopped improving" if stalled else ""))
                return "stop", None, "in place, settling"
            return self._drive(now, plan, "walking to the tag" if plan.get("far") else "centring")
        if ph == "settle":
            if dt >= self.SETTLE_S and ok and not plan["at_dock"]:      # judged after the sway, not during it
                self.best = None
                self._go("approach", now, "moved out of place while settling")
                return "stop", None, "re-aligning"
            if not ok and now - self.t_ok > 2.0:
                self._go("approach", now)
                return "stop", None, "lost the view while settling"
            if dt >= self.SETTLE_S and ok:
                self._go("lie", now, "lying down")
                return "stop", "standdown", "lying down"
            return "stop", None, "settling"
        if ph == "lie":
            if charging:
                self._go("docked", now, "CHARGING - docked on attempt %d" % self.attempt)
                self.result = "docked"
                return None, None, "docked, charging"
            if dt > self.VERIFY_S:
                # it did lie down: always stand up first (sport mode was seen to read 0 while lying)
                return self._fail_attempt(now, "no charging %.0f s after lying down" % self.VERIFY_S, True) + ("",)
            return None, None, "lying, waiting for charging (%.0f s)" % dt
        if ph == "standup":
            if dt > self.STANDUP_S:
                self._go("backoff", now)
            return None, None, "standing up"
        if ph == "backoff":
            if dt > self.BACKOFF_S:
                self.best = None
                self._go("approach", now, "approaching again")
                return "stop", None, "approaching again"
            return (self.BACKOFF_V, 0.0, 0.0), None, "backing off"
        if ph == "docked":
            if not charging and charging is not None:
                return None, ("lidar_on" if self.lidar_off else None), "docked but NOT charging"
            if not self.lidar_off and dt > self.LIDAR_OFF_S and (soc is None or soc < self.LIDAR_ON_SOC):
                self.lidar_off = True
                return None, "lidar_off", "docked, charging"
            if self.lidar_off and soc is not None and soc >= self.LIDAR_ON_SOC:
                self.lidar_off = False
                self.log("[dock] %d%%: LiDAR on, ready to undock" % soc)
                return None, "lidar_on", "charged to %d%%" % soc
            return None, None, "docked, charging" + (" (LiDAR off)" if self.lidar_off else "")
        return "stop", None, "gave up: " + self.result


class DockSensors:
    """Own thread: front-camera tag detection, at most `rate` Hz. Runs while docking is enabled or someone
    watches the front view (frames()). Keeps the detections of the last SMOOTH_S seconds."""

    def __init__(self, robot, log=print, rate=8.0):
        self.robot, self.log, self.period = robot, log, 1.0 / rate
        self.lock = threading.Lock()
        self.enabled = threading.Event()
        self.recent = []                  # [(t, tag)]
        self.frame_t = 0.0
        self.misses = 0                   # frames in a row without the tag
        self.err = ""
        self._cam = self._finder = None
        self.viewers = 0
        self.jcond = threading.Condition()
        self.jpeg, self.jpeg_n = None, 0
        threading.Thread(target=self._run, name="dock", daemon=True).start()

    def set_enabled(self, on):
        (self.enabled.set if on else self.enabled.clear)()

    def latest(self, now=None, after=0.0):
        """A fresh empty frame means search. A stale camera must never trigger a turn."""
        now = time.monotonic() if now is None else now
        with self.lock:
            if self.err or self.frame_t <= after or now - self.frame_t > 0.40:
                return [], self.err or "No fresh front frame"
            return [t for ts, t in self.recent if ts > after], ""

    def _record(self, captured, tag, error=""):
        with self.lock:
            self.frame_t, self.err = captured, error
            self.misses = 0 if tag is not None else self.misses + 1
            if error or self.misses > 1:
                self.recent = []
            elif tag is None:              # one blurred frame while moving: keep the last sightings, never old ones
                self.recent = [(ts, t) for ts, t in self.recent if captured - ts < SMOOTH_S]
            else:
                self.recent = [(ts, t) for ts, t in self.recent if captured - ts < SMOOTH_S]
                self.recent.append((captured, tag))

    raw_at, keep = 0.0, False                    # time.time() of raw; keep: cars.py looks at every one of them
    raw, raw_n, raw_viewers = None, 0, 0         # newest front picture without drawings, while somebody watches (both.py)

    def watch(self, d):
        with self.lock:
            self.raw_viewers += d

    def frames(self):
        """MJPEG generator for the panel: annotated front-camera JPEGs as they come."""
        with self.lock:
            self.viewers += 1
        last = -1
        try:
            while True:
                with self.jcond:
                    if self.jpeg_n == last:
                        self.jcond.wait(2.0)
                    j, n = self.jpeg, self.jpeg_n
                if j is not None and n != last:
                    last = n
                    yield j
        finally:
            with self.lock:
                self.viewers -= 1

    def _publish(self, img, tag):
        import cv2
        from dock_vision import annotate
        out = annotate(img, tag)
        out = cv2.resize(out, (640, int(out.shape[0] * 640 / out.shape[1])), interpolation=cv2.INTER_AREA)
        ok, buf = cv2.imencode(".jpg", out, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            with self.jcond:
                self.jpeg, self.jpeg_n = buf.tobytes(), self.jpeg_n + 1
                self.jcond.notify_all()

    WATCH_S = 0.066                              # s between pictures while somebody watches: 15 a second instead of 8

    def _run(self):
        tag_t, quick = -1e9, False
        while True:
            with self.lock:
                viewing, plain = self.viewers > 0, self.raw_viewers > 0
            enabled = self.enabled.is_set()
            if not (enabled or viewing or plain):
                time.sleep(0.2)
                continue
            t0 = time.monotonic()
            try:
                if self._cam is None:
                    from dock_vision import FrontCamera, TagFinder
                    self._cam, self._finder = FrontCamera(), TagFinder()
                img = self._cam.grab()
                if plain and (self.keep or not enabled) and not viewing and img is not None:      # somebody watches: a quick picture, the tag only as often as always
                    self.raw, self.raw_n, self.raw_at = img, self.raw_n + 1, time.time() - (time.monotonic() - t0)
                    if t0 - tag_t < self.period - 0.02:
                        time.sleep(max(0.0, self.WATCH_S - (time.monotonic() - t0)))
                        continue
                    tag_t, quick = t0, True
                else:
                    tag_t, quick = t0, False
                tag = self._finder.find(img) if img is not None else None
                # Timestamp the request, not the end of a potentially slow video RPC.
                self._record(t0, tag, "" if img is not None else "No front frame")
                if (plain or self.keep) and img is not None and not quick:
                    self.raw, self.raw_n, self.raw_at = img, self.raw_n + 1, time.time() - (time.monotonic() - t0)
                if viewing and img is not None:
                    self._publish(img, tag)
            except Exception as e:
                self._record(t0, None, str(e) or "Camera error")
                self.log("[dock] sensor error: %r" % e)
                time.sleep(1.0)
            time.sleep(max(0.0, (self.WATCH_S if quick else self.period) - (time.monotonic() - t0)))
