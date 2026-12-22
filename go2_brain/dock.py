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

HERE = os.path.dirname(os.path.abspath(__file__))
TEACH_FILE = os.path.join(HERE, "dock", "dock_teach.json")

CAM_X = 0.30            # m, front camera ahead of the body centre (rough; see docstring)
FOCAL_PX = 1100.0       # same rough guess as dock_vision
TAG_STALE = 0.6         # s

# shadow command: proportional, capped; "at dock" inside the tolerances
K_LIN, K_YAW = 0.8, 1.0
V_MAX, W_MAX = 0.25, 0.50          # m/s, rad/s
# "in place": room for foot placement; the pad charged with the robot 8-10 deg off the taught heading.
TOL_D, TOL_L, TOL_YAW = 0.04, 0.04, 8.0    # m, m, deg  (outer: good enough to lie down)
AIM_D, AIM_L, AIM_YAW = 0.025, 0.025, 4.0  # m, m, deg  (inner: stop driving at once)
# 2026-12-22 run: Move(0.1, 0, 0) and Move(0, 0, 0.15) alone left the Go2 standing (tag size / bearing frozen
# for 20-44 s); Move(0.1, 0, 0.23) did move it. So nothing below these:
V_MIN, W_MIN = 0.18, 0.30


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
    k = np.array([[FOCAL_PX, 0, w / 2.0], [0, FOCAL_PX, hh / 2.0], [0, 0, 1]], np.float64)
    # ITERATIVE, not IPPE: OpenCV 4.1.1's IPPE returned a wrong pose (2.7 px off, 12 deg) for exact corners
    ok, rvec, tvec = cv2.solvePnP(obj, img, k, None, flags=cv2.SOLVEPNP_ITERATIVE)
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
DIST_TOL = (-0.06, 0.03)   # m around STOP_DIST that counts as "there"; closer than that -> back up slowly
CENTER_DEG = 3.5       # deg: stop turning inside this
CENTER_OK_DEG = 7.0    # deg: still "in place" (the pad charged 8-11 deg off); no flicker at the 3.5 edge
WALK_MAX_DEG = 15.0    # deg: turn on the spot first if the tag is further off-centre than this


def tag_dist(side):
    """Camera to tag, m, from the tag's size in pixels (same rough focal length everywhere)."""
    return FOCAL_PX * TAG_SIZE_M / side


def plan(tags, teach=None):
    """Tag-only docking, as the user asked: walk at the tag keeping it centred until it is STOP_DIST away,
    then turn on the spot until it is centred. Pure function; tags = recent detections, newest last
    (their median is used). teach is not needed any more (kept for the callers).
    Returns dict: ok, why, far (still walking in), e_d (m still to go, + = forward), e_l (0), e_yaw
    (deg to turn, + = left), at_dock, aimed, cmd (vx, vy, wz)."""
    if not tags:
        return {"ok": False, "why": "no tag"}
    side = float(np.median([t["side"] for t in tags]))
    b = math.degrees(float(np.median([bearing(t) for t in tags])))      # + = tag is to the left
    d = tag_dist(side)
    e_d = d - STOP_DIST
    turn = 0.0 if abs(b) < CENTER_DEG else math.copysign(min(W_MAX, max(W_MIN, abs(K_YAW * math.radians(b)))), b)
    centred = abs(b) < CENTER_DEG
    centred_ok = abs(b) < CENTER_OK_DEG
    there = DIST_TOL[0] <= e_d <= DIST_TOL[1]
    if e_d > DIST_TOL[1]:                                   # walk in, keep the tag centred
        vx = 0.0 if abs(b) > WALK_MAX_DEG else min(V_MAX, max(V_MIN, K_LIN * e_d))
        return {"ok": True, "why": "", "far": True, "e_b": round(b, 1), "e_d": round(e_d, 3), "e_l": 0.0,
                "e_yaw": round(b, 1), "at_dock": False, "aimed": False, "dist": round(d, 3),
                "cmd": (round(vx, 3), 0.0, round(turn, 3))}
    vx = -V_MIN if e_d < DIST_TOL[0] else 0.0             # too close: back up slowly
    return {"ok": True, "why": "", "far": False, "e_b": round(b, 1), "e_d": round(e_d, 3), "e_l": 0.0,
            "e_yaw": round(b, 1), "at_dock": there and centred_ok, "aimed": there and centred, "dist": round(d, 3),
            "cmd": (round(vx, 3), 0.0, 0.0 if vx else round(turn, 3))}


class DockRun:
    """One docking job. Decides only; wander.py executes. step() -> (cmd, action, info):
    cmd    None (send nothing) | "stop" | (vx, vy, wz)
    action None | "standdown" | "standup" | "lidar_off" | "lidar_on"
    phase  approach -> settle -> lie -> docked | (failed attempt) standup -> backoff -> approach ... | failed
    Never decides on its own to ignore the remote: wander.py aborts the run when anyone else takes over."""

    LOST_S = 6.0          # s without a usable plan -> attempt failed
    ATTEMPT_S = 90.0      # s per attempt, approach to lying
    STALL_S = 3.0         # s inside the outer band without getting closer -> good enough
    SETTLE_S = 1.0        # s standing still in place before lying down
    VERIFY_S = 15.0       # s after lying down to see charging
    STANDUP_S = 5.0
    BACKOFF_S = 3.0       # s backwards at BACKOFF_V before trying again
    BACKOFF_V = -0.20       # slower than ~0.18 the Go2 does not move at all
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

    def active(self):
        return self.phase not in ("docked", "failed")

    def _go(self, phase, now, msg=""):
        self.phase, self.t_phase = phase, now
        if phase == "approach":
            self.t_ok = self.t_best = now          # every approach starts with a fresh clock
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

    def step(self, now, plan, charging, lying, soc=None):
        ph, dt = self.phase, now - self.t_phase
        ok = bool(plan and plan.get("ok"))
        if ok:
            self.t_ok = now
        if ph == "approach":
            if now - self.t_attempt > self.ATTEMPT_S:
                return self._fail_attempt(now, "took too long", lying) + ("",)
            if not ok:
                if now - self.t_ok > self.LOST_S:
                    # cannot see the dock: retrying blind makes no sense - stop and give up
                    self.result = "cannot see the dock: " + (plan or {}).get("why", "")
                    self._go("failed", now, "GIVING UP - " + self.result)
                    return "stop", None, self.result
                return "stop", None, "waiting: " + (plan or {}).get("why", "")
            if plan.get("far"):
                return tuple(plan["cmd"]), None, "heading for the tag (%s)" % plan["why"]
            err = abs(plan["e_d"]) + abs(plan["e_l"]) + math.radians(abs(plan["e_yaw"])) * 0.3
            if self.best is None or err < self.best - 0.005:
                self.best, self.t_best = err, now
            stalled = plan["at_dock"] and now - self.t_best > self.STALL_S
            if plan["aimed"] or stalled:
                self._go("settle", now, "in place (%+.0f / %+.0f cm, %+.1f deg)%s" % (
                    plan["e_d"] * 100, plan["e_l"] * 100, plan["e_yaw"], " - stopped improving" if stalled else ""))
                return "stop", None, "in place, settling"
            return tuple(plan["cmd"]), None, "driving to the dock"
        if ph == "settle":
            if ok and not plan["at_dock"]:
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
        self.err = ""
        self._cam = self._finder = None
        self.viewers = 0
        self.jcond = threading.Condition()
        self.jpeg, self.jpeg_n = None, 0
        threading.Thread(target=self._run, name="dock", daemon=True).start()

    def set_enabled(self, on):
        (self.enabled.set if on else self.enabled.clear)()

    def latest(self, now=None):
        """(recent tags newest last - empty if none in TAG_STALE, error text)."""
        now = time.monotonic() if now is None else now
        with self.lock:
            if not self.recent or now - self.recent[-1][0] > TAG_STALE:
                return [], self.err
            return [t for ts, t in self.recent if now - ts < SMOOTH_S], self.err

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

    def _run(self):
        while True:
            with self.lock:
                viewing = self.viewers > 0
            enabled = self.enabled.is_set()
            if not (enabled or viewing):
                time.sleep(0.2)
                continue
            t0 = time.monotonic()
            try:
                if self._cam is None:
                    from dock_vision import FrontCamera, TagFinder
                    self._cam, self._finder = FrontCamera(), TagFinder()
                img = self._cam.grab()
                tag = self._finder.find(img) if img is not None else None
                if viewing and img is not None:
                    self._publish(img, tag)
                now = time.monotonic()
                with self.lock:
                    if tag is not None:
                        self.recent = [(ts, t) for ts, t in self.recent if now - ts < SMOOTH_S] + [(now, tag)]
                    self.err = "" if img is not None else "kamera kadrı gəlmir"
            except Exception as e:  # noqa: BLE001  never let the thread die
                with self.lock:
                    if self.err != str(e):
                        self.log("[dok] sensor xətası: %r" % e)
                    self.err = str(e)
                time.sleep(1.0)
            time.sleep(max(0.0, self.period - (time.monotonic() - t0)))
