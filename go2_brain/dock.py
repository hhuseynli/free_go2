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
TOL_D, TOL_L, TOL_YAW = 0.02, 0.02, 1.5    # m, m, deg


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
    return {"D": v[0], "l": v[1], "yaw": v[2], "time": rec.get("time", "")}


def plan(tag, wall, teach):
    """Errors against the taught view and the command the robot would get. Pure function.
    Returns dict: ok, why, e_d (m, + = still too far from the wall), e_l (m, + = must go left along the wall),
    e_yaw (deg, + = must turn left), at_dock, cmd (vx, vy, wz) in the body frame."""
    if tag is None:
        return {"ok": False, "why": "tag yoxdur"}
    if wall is None:
        return {"ok": False, "why": "divar tapılmadı"}
    if abs(wall["yaw_deg"]) > MAX_WALL_YAW:
        return {"ok": False, "why": "qabaqda divar yoxdur (yan divar %.0f°)" % wall["yaw_deg"]}
    if wall["inliers"] < MIN_INLIERS or wall["rms"] > MAX_RMS:
        return {"ok": False, "why": "divar zəif (%d nöqtə, rms %.0f mm)" % (wall["inliers"], wall["rms"] * 1e3)}
    v = view_coords(tag, wall)
    if v is None:
        return {"ok": False, "why": "tag divarda deyil"}
    d, l, yaw, n, t = v
    e_d, e_l, e_yaw = d - teach["D"], l - teach["l"], yaw - teach["yaw"]
    move = e_d * n + e_l * t                    # body-frame translation still needed
    vx, vy = K_LIN * move
    sc = max(1.0, math.hypot(vx, vy) / V_MAX)
    vx, vy = vx / sc, vy / sc
    wz = max(-W_MAX, min(W_MAX, K_YAW * math.radians(e_yaw)))
    at = abs(e_d) < TOL_D and abs(e_l) < TOL_L and abs(e_yaw) < TOL_YAW
    return {"ok": True, "why": "", "e_d": round(e_d, 3), "e_l": round(e_l, 3), "e_yaw": round(e_yaw, 1),
            "at_dock": at, "cmd": (0.0, 0.0, 0.0) if at else (round(float(vx), 3), round(float(vy), 3), round(wz, 3)),
            "D": round(d, 3), "l": round(l, 3)}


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
                    wall = fit_wall(self.robot.lidar_points_base(), iters=150)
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
