"""
Docking: compare the live view (front-camera tag + LiDAR wall) with the taught one (dock/dock_teach.json)
and work out how the robot would have to move to get back to the taught spot.

SHADOW ONLY for now: nothing here sends motion. wander.py shows the result on the panel.

Geometry (body frame: x forward, y left, metres):
  wall   line n.p = D from the LiDAR; n points from the robot to the wall (dock_teach.fit_wall)
  tag    ray from the front camera (CAM_X ahead of the body centre) at bearing b = atan((W/2 - cx) / FOCAL_PX);
         where it meets the wall is the tag point p; its coordinate along the wall direction t = (-n_y, n_x)
         is l = t.p
  move   to get back: translate (D - D0) * n + (l - l0) * t, turn (yaw - yaw0)   [0 = taught]
The taught and the live view go through the same camera model, so an uncalibrated focal length or CAM_X
changes the path a little but not where it ends.
"""
import json
import math
import os
import threading
import time

import numpy as np

from dock_teach import fit_wall

HERE = os.path.dirname(os.path.abspath(__file__))
TEACH_FILE = os.path.join(HERE, "dock", "dock_teach.json")

CAM_X = 0.30            # m, front camera ahead of the body centre (rough; see docstring)
FOCAL_PX = 1100.0       # same rough guess as dock_vision
TAG_STALE = 0.6         # s
WALL_STALE = 0.6        # s
MIN_INLIERS = 150
MAX_RMS = 0.025
MAX_WALL_YAW = 40.0    # deg: the dock wall is roughly ahead; anything else is a side wall

# shadow command: proportional, capped; "at dock" inside the tolerances
K_LIN, K_YAW = 0.8, 1.0
V_MAX, W_MAX = 0.10, 0.25          # m/s, rad/s
# "in place": room for foot placement; the pad charged with the robot 8-10 deg off the taught heading.
TOL_D, TOL_L, TOL_YAW = 0.04, 0.04, 8.0    # m, m, deg  (outer: good enough to lie down)
AIM_D, AIM_L, AIM_YAW = 0.025, 0.025, 4.0  # m, m, deg  (inner: stop driving at once)
V_MIN, W_MIN = 0.05, 0.15                   # the Go2 barely moves below these


def tag_point(cx, img_w, n, d):
    """Tag position on the wall in the body frame, or None if the ray does not meet the wall ahead."""
    b = math.atan2(img_w / 2.0 - cx, FOCAL_PX)
    u = np.array([math.cos(b), math.sin(b)])
    c = np.array([CAM_X, 0.0])
    den = float(n @ u)
    if den < 0.2:                       # nearly parallel to the wall
        return None
    s = (d - float(n @ c)) / den
    if s <= 0:
        return None
    return c + s * u


def view_coords(tag, wall):
    """(D, l, yaw_deg, n, t) from one tag measurement and one wall fit, or None."""
    n = np.asarray(wall["normal"], np.float64)
    n = n / np.linalg.norm(n)
    p = tag_point(tag["cx"], tag["img"][0], n, wall["dist"])
    if p is None:
        return None
    t = np.array([-n[1], n[0]])
    return wall["dist"], float(t @ p), wall["yaw_deg"], n, t


def load_teach(path=TEACH_FILE):
    with open(path) as f:
        rec = json.load(f)
    if not rec.get("tag") or not rec.get("wall"):
        raise ValueError("teach file has no tag or no wall")
    v = view_coords(rec["tag"], rec["wall"])
    if v is None:
        raise ValueError("taught tag ray does not meet the taught wall")
    return {"D": v[0], "l": v[1], "yaw": v[2], "time": rec.get("time", ""),
            "bearing": bearing(rec["tag"]), "side": rec["tag"]["side"]}


def bearing(tag):
    """Tag direction from the camera, rad, + = left."""
    return math.atan2(tag["img"][0] / 2.0 - tag["cx"], FOCAL_PX)


FAR_SIDE = 0.5        # far mode drives only while the tag is smaller than this x taught size (~0.7 m away)


def far_plan(tag, teach, why):
    """Tag seen but no usable wall yet (too far / wall not in view): turn to put the tag where it was when
    taught and walk slowly at it. Never for the last part: that needs the wall."""
    if tag["side"] >= FAR_SIDE * teach["side"]:
        return {"ok": False, "why": "close to the tag but " + why}
    e_b = math.degrees(bearing(tag) - teach["bearing"])
    wz = 0.0 if abs(e_b) < 3.0 else math.copysign(min(W_MAX, max(W_MIN, abs(K_YAW * math.radians(e_b)))), e_b)
    vx = V_MAX if abs(e_b) < 15.0 else 0.0
    return {"ok": True, "far": True, "why": why, "e_b": round(e_b, 1), "at_dock": False, "aimed": False,
            "cmd": (round(vx, 3), 0.0, round(wz, 3))}


def plan(tag, wall, teach):
    """Errors against the taught view and the command the robot would get. Pure function.
    Returns dict: ok, why, e_d (m, + = still too far from the wall), e_l (m, + = must go left along the wall),
    e_yaw (deg, + = must turn left), at_dock, cmd (vx, vy, wz) in the body frame."""
    if tag is None:
        return {"ok": False, "why": "no tag"}
    if wall is None:
        return far_plan(tag, teach, "no wall found")
    if abs(wall["yaw_deg"]) > MAX_WALL_YAW:
        return far_plan(tag, teach, "no wall ahead (side wall %.0f deg)" % wall["yaw_deg"])
    if wall["inliers"] < MIN_INLIERS or wall["rms"] > MAX_RMS:
        return far_plan(tag, teach, "weak wall (%d pts, rms %.0f mm)" % (wall["inliers"], wall["rms"] * 1e3))
    v = view_coords(tag, wall)
    if v is None:
        return far_plan(tag, teach, "tag not on the wall")
    d, l, yaw, n, t = v
    e_d, e_l, e_yaw = d - teach["D"], l - teach["l"], yaw - teach["yaw"]
    move = e_d * n + e_l * t                    # body-frame translation still needed
    aim_xy = abs(e_d) < AIM_D and abs(e_l) < AIM_L
    aim_yaw = abs(e_yaw) < AIM_YAW
    vx, vy = K_LIN * move
    sp = math.hypot(vx, vy)
    if aim_xy:
        vx = vy = 0.0
    elif sp > 0:
        sp2 = min(V_MAX, max(V_MIN, sp))
        vx, vy = vx * sp2 / sp, vy * sp2 / sp
    wz = 0.0 if aim_yaw else math.copysign(min(W_MAX, max(W_MIN, abs(K_YAW * math.radians(e_yaw)))), e_yaw)
    at = abs(e_d) < TOL_D and abs(e_l) < TOL_L and abs(e_yaw) < TOL_YAW
    return {"ok": True, "why": "", "e_d": round(e_d, 3), "e_l": round(e_l, 3), "e_yaw": round(e_yaw, 1),
            "at_dock": at, "aimed": aim_xy and aim_yaw,
            "cmd": (round(float(vx), 3), round(float(vy), 3), round(wz, 3)),
            "D": round(d, 3), "l": round(l, 3)}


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
    BACKOFF_V = -0.08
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
    """Own thread: front-camera tag + LiDAR wall fit, at most `rate` Hz. Runs while docking is enabled
    or someone watches the front view (frames()); the wall fit only while enabled."""

    def __init__(self, robot, log=print, rate=8.0):
        self.robot, self.log, self.period = robot, log, 1.0 / rate
        self.lock = threading.Lock()
        self.enabled = threading.Event()
        self.tag = self.wall = None
        self.tag_t = self.wall_t = 0.0
        self.err = ""
        self._cam = self._finder = None
        self.viewers = 0
        self.jcond = threading.Condition()
        self.jpeg, self.jpeg_n = None, 0
        threading.Thread(target=self._run, name="dock", daemon=True).start()

    def set_enabled(self, on):
        (self.enabled.set if on else self.enabled.clear)()

    def latest(self, now=None):
        now = time.monotonic() if now is None else now
        with self.lock:
            tag = self.tag if now - self.tag_t < TAG_STALE else None
            wall = self.wall if now - self.wall_t < WALL_STALE else None
            return tag, wall, self.err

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
                wall = None
                if enabled:
                    # the L1 covers only part of the view per frame: use the last ~0.8 s, like the map does
                    wall = fit_wall(self.robot.lidar_points_base(), iters=150, max_yaw=MAX_WALL_YAW)
                if wall is not None:
                    wall = {k: v for k, v in wall.items() if not k.startswith("_")}
                now = time.monotonic()
                with self.lock:
                    if tag is not None:
                        self.tag, self.tag_t = tag, now
                    if wall is not None:
                        self.wall, self.wall_t = wall, now
                    self.err = "" if img is not None else "kamera kadrı gəlmir"
            except Exception as e:  # noqa: BLE001  never let the thread die
                with self.lock:
                    if self.err != str(e):
                        self.log("[dok] sensor xətası: %r" % e)
                    self.err = str(e)
                time.sleep(1.0)
            time.sleep(max(0.0, self.period - (time.monotonic() - t0)))
