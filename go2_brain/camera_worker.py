"""
Camera worker: Intel RealSense (colour + depth) -> obstacle points, person/pose detection,
following a person who raises a hand, and an MJPEG picture for the web panel.

Runs in its own thread: the control loop (wander.py, 10 Hz) does not wait for the camera, it only reads the
last result (latest()). The detector runs only while following is on or somebody watches the camera.
"""
import math
import os
import threading
import time

import cv2
import numpy as np

from nav import OBS_MAX_H, OBS_MIN_H, ROBOT_HALF_LEN, ROBOT_HALF_W

SKELETON = [(5, 7), (7, 9), (6, 8), (8, 10), (5, 6), (5, 11), (6, 12), (11, 12),
            (11, 13), (13, 15), (12, 14), (14, 16), (0, 5), (0, 6)]
DEPTH_MAX = 5.0       # m, upper limit of the depth colours
STREAM_FPS = 10.0     # frame rate sent to the panel


def txt(img, s, pos, color=(255, 255, 255), scale=0.6):
    cv2.putText(img, s, pos, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(img, s, pos, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)


def is_body(p):
    """The model also calls plants and vases a person, with up to 75 % certainty, but it finds no joints in them:
    0-2 sure ones, against 6-13 in people. Whoever is greeted or walked up to must have a body."""
    return int((np.asarray(p["kp"])[:, 2] > .6).sum()) >= 4


def person_depth(depth, box):
    """Distance to somebody for the picture in the app: the near part of the box, not the wall beside an arm."""
    x1, y1, x2, y2 = [int(v) for v in box]
    w, h = x2 - x1, y2 - y1
    p = depth[max(0, y1 + h // 6):max(1, y2 - h // 5), max(0, x1 + w // 5):max(1, x2 - w // 5)]
    p = p[(p > .25) & (p < 8)]
    return float(np.percentile(p, 30)) + .08 if p.size > 40 else None


class SimCamera:
    """Fake camera for --sim (panel test): synthetic picture, constant depth, no obstacle points."""

    def __init__(self, W=640, H=480):
        self.W, self.H = W, H
        self.fx, self.fy, self.cx, self.cy = 615.0, 615.0, W / 2, H / 2
        self.height, self.name = 0.30, "SIMULATION"
        self._t0 = time.time()

    def latest(self):
        t = time.time()
        img = np.zeros((self.H, self.W, 3), np.uint8)
        img[:] = (40, 34, 28)
        x = int((math.sin(t - self._t0) * 0.4 + 0.5) * self.W)
        cv2.circle(img, (x, self.H // 2), 40, (0, 160, 255), -1)
        txt(img, "SIMULATED CAMERA", (20, 40))
        depth = np.full((self.H, self.W), 2.5, np.float32)
        depth[:, : self.W // 3] = 1.2
        time.sleep(1 / 15)
        return img, depth, t

    def points_ground(self, depth):
        return np.zeros((0, 3), np.float32)

    def depth_at_box(self, depth, box):
        return None

    def pitch_deg(self):
        return 0.0

    def stop(self):
        pass


class CameraWorker:
    STALE = 0.5   # s: camera results older than this are not used

    def __init__(self, args, log, sim=False):
        self.log = log
        self.lock = threading.Lock()
        self.cam = None
        self.detector = None
        self.error = ""
        self.tracking = False
        self._reset_req = False
        self.watch_t = -1e9       # the app shows the people around: the detector runs, five times a second is enough
        self._watched = 0.0
        self.seek, self._near_box = False, None      # "come here": the nearest person, hand raised or not
        self.snap = None
        self.viewers = 0
        self.jpeg, self.jpeg_n = None, 0
        self.jcond = threading.Condition()
        self.fps, self.proc_ms, self.det_ms = 0.0, 0.0, 0.0
        self.running = True
        from perception import HandRaiseTracker
        self.tracker = HandRaiseTracker()
        try:
            if sim:
                self.cam = SimCamera()
            else:
                from perception import Camera
                self.cam = Camera(cam_height=args.cam_height, cam_x=args.cam_x)
            log("Camera opened: " + getattr(self.cam, "name", "RealSense"))
        except Exception as e:  # noqa: BLE001
            self.error = str(e)
            log("Camera did not open ({}) - no following and no camera picture".format(e))
            return
        threading.Thread(target=self._run, args=(args.model,), daemon=True).start()

    # ------------------------------------------------------------ public API
    @property
    def ok(self):
        return self.cam is not None

    def can_track(self):
        return self.cam is not None and self.detector is not None

    def set_tracking(self, on):
        with self.lock:
            if self.tracking != on:
                self._reset_req = True      # the tracker is changed only in the camera thread
            self.tracking = on

    def set_seek(self, on):
        with self.lock:
            if self.seek != on:
                self.seek, self._near_box = on, None

    def watch(self, seconds=3.0):
        self.watch_t = time.monotonic() + seconds

    def _nearest(self, people):
        """The biggest person in the picture; once chosen, stay with that one."""
        from perception import iou
        if not people:
            return None
        same = [p for p in people if self._near_box is not None and iou(p["box"], self._near_box) > 0.2]
        p = max(same or people, key=lambda q: (q["box"][2] - q["box"][0]) * (q["box"][3] - q["box"][1]))
        self._near_box = p["box"]
        return p

    def latest(self):
        """(snapshot, age s) or None. snapshot: pts, ang, dist, search, people, state, msg."""
        with self.lock:
            s = self.snap
        if s is None:
            return None
        return s, time.time() - s["t"]

    def status(self):
        with self.lock:
            s, tracking = self.snap, self.tracking
        c = self.cam
        out = {"ok": c is not None, "error": self.error, "detector": self.detector is not None,
               "tracking": tracking, "fps": round(self.fps, 1), "proc_ms": round(self.proc_ms),
               "det_ms": round(self.det_ms), "viewers": self.viewers}
        if c is not None:
            out["pitch"] = round(c.pitch_deg(), 1)
            out["height"] = round(float(c.height), 2)
        if s is not None:
            out.update({"age": round(time.time() - s["t"], 2), "people": s["people"], "state": s["state"],
                        "msg": s["msg"], "dist": None if s["dist"] is None else round(s["dist"], 2),
                        "n_obs": s["n_obs"]})
        return out

    def stream_frames(self):
        """Generator for MJPEG: JPEG bytes whenever a new frame arrives."""
        with self.lock:
            self.viewers += 1
        last = -1
        try:
            while self.running:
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

    def stop(self):
        self.running = False
        if self.cam is not None:
            try:
                self.cam.stop()
            except Exception:  # noqa: BLE001
                pass

    # ------------------------------------------------------------ thread
    def _run(self, model):
        # TensorRT/CUDA is created in this thread and used only here
        if model and os.path.exists(model):
            try:
                from perception import PoseDetector
                self.detector = PoseDetector(model)
                self.log("Pose model loaded: " + os.path.basename(model))
            except Exception as e:  # noqa: BLE001
                self.log("Pose model not loaded: {}".format(e))
        else:
            self.log("Pose model not found ({}) - following will not work".format(model))

        last_t, last_pub, t_prev = 0.0, 0.0, time.time()
        while self.running:
            try:
                color, depth, t = self.cam.latest()
                if color is None or t == last_t:
                    time.sleep(0.005)
                    continue
                last_t = t
                t0 = time.time()
                due = self.viewers > 0 and t0 - last_pub >= 1.0 / STREAM_FPS
                if due:
                    last_pub = t0
                self._process(color, depth, t, due)
                now = time.time()
                self.proc_ms = 0.8 * self.proc_ms + 0.2 * (now - t0) * 1000
                self.fps = 0.9 * self.fps + 0.1 / max(now - t_prev, 1e-3)
                t_prev = now
            except Exception as e:  # noqa: BLE001
                self.log("Camera ERROR: {!r}".format(e))
                time.sleep(0.5)

    def _process(self, color, depth, t, publish):
        cam = self.cam
        pts = cam.points_ground(depth)
        with self.lock:
            tracking, viewing, seek = self.tracking, self.viewers > 0, self.seek
            reset, self._reset_req = self._reset_req, False
        if reset:
            self.tracker.reset()
        people, target, looked = [], None, False
        mono = time.monotonic()
        watch = mono < self.watch_t and mono - self._watched >= 0.18
        if self.detector is not None and (tracking or viewing or seek or watch):
            self._watched, looked = mono, True
            t1 = time.time()
            people = self.detector(color)
            self.det_ms = 0.8 * self.det_ms + 0.2 * (time.time() - t1) * 1000
            if tracking:
                target = self.tracker.update(people, color, time.time())
        near = self._nearest([p for p in people if is_body(p)]) if seek else None
        colours = None
        if near is not None:
            from perception import torso_hist
            colours = torso_hist(color, near["box"])
            near = (-math.atan2((near["box"][0] + near["box"][2]) / 2 - cam.cx, cam.fx), cam.depth_at_box(depth, near["box"]))
        persons = []
        if seek:
            from perception import hands_up
            persons = [(-math.atan2((p["box"][0] + p["box"][2]) / 2 - cam.cx, cam.fx), cam.depth_at_box(depth, p["box"]),
                        hands_up(p["kp"], p["box"])) for p in people if is_body(p)]
        seen = None                    # for the app only (scene.py). Everything that moves the robot reads "persons", "near", "people"
        if looked:
            from perception import hands_up
            seen = [(-math.atan2((p["box"][0] + p["box"][2]) / 2 - cam.cx, cam.fx), person_depth(depth, p["box"]), hands_up(p["kp"], p["box"]) > 0) for p in people if is_body(p)]
        if watch and not (tracking or viewing or seek):
            people = []                # as before: without a reason to look, it knows of nobody
        ang = dist = search = None
        if target is not None:
            cx = (target["box"][0] + target["box"][2]) / 2
            ang = -math.atan2(cx - cam.cx, cam.fx)
            dist = cam.depth_at_box(depth, target["box"])
        elif tracking and self.tracker.state == "SEARCH":
            search = 1.0 if self.tracker.last_side < 0 else -1.0
        # obstacle points (for the panel; the control loop gives the full (N,3) array to Obstacles)
        keep = (pts[:, 2] > OBS_MIN_H) & (pts[:, 2] < OBS_MAX_H) & \
               ~((np.abs(pts[:, 0]) < ROBOT_HALF_LEN) & (np.abs(pts[:, 1]) < ROBOT_HALF_W))
        snap = {"t": t, "pts": pts, "obs_xy": pts[keep, :2], "n_obs": int(keep.sum()),
                "ang": ang, "dist": dist, "search": search, "near": near, "colours": colours, "persons": persons, "seen": seen, "people": len(people),
                "state": self.tracker.state if tracking else "", "msg": self.tracker.msg if tracking else ""}
        with self.lock:
            self.snap = snap
        if publish:
            self._publish(self._render(color, depth, people, target, dist, tracking))

    # ------------------------------------------------------------ picture
    def _render(self, color, depth, people, target, dist, tracking):
        from perception import hands_up
        img = color.copy()
        for p in people:
            up = hands_up(p["kp"], p["box"])
            col = (0, 255, 0) if p is target else ((0, 200, 255) if up >= 1 else (200, 200, 200))
            x1, y1, x2, y2 = [int(v) for v in p["box"]]
            cv2.rectangle(img, (x1, y1), (x2, y2), col, 3 if p is target else 1)
            k = p["kp"]
            for a, b in SKELETON:
                if k[a, 2] > 0.4 and k[b, 2] > 0.4:
                    cv2.line(img, (int(k[a, 0]), int(k[a, 1])), (int(k[b, 0]), int(k[b, 1])), col, 2)
            if p is target:
                txt(img, "TARGET" + (" {:.2f} m".format(dist) if dist else ""), (x1, max(20, y1 - 8)), col)
            elif up >= 1:
                txt(img, "hand up", (x1, max(20, y1 - 8)), col)
        if tracking:
            txt(img, "FOLLOWING: " + self.tracker.state, (10, 25), (0, 255, 0))

        d8 = np.clip(depth * (255.0 / DEPTH_MAX), 0, 255).astype(np.uint8)
        dv = cv2.applyColorMap(255 - d8, cv2.COLORMAP_JET)
        dv[depth <= 0] = 0
        if target is not None:
            x1, y1, x2, y2 = [int(v) for v in target["box"]]
            cv2.rectangle(dv, (x1, y1), (x2, y2), (255, 255, 255), 2)
        txt(dv, "Depth 0-{:.0f} m (red = near)".format(DEPTH_MAX), (10, 25), scale=0.55)
        if dv.shape[0] != img.shape[0]:
            dv = cv2.resize(dv, (int(dv.shape[1] * img.shape[0] / dv.shape[0]), img.shape[0]))
        return np.hstack([img, dv])

    def _publish(self, frame):
        ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            with self.jcond:
                self.jpeg = buf.tobytes()
                self.jpeg_n += 1
                self.jcond.notify_all()
