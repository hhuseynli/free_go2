"""
Kamera işçisi: Intel RealSense (rəng + dərinlik) -> maneə nöqtələri, insan/poza aşkarlama,
əl qaldıran insanı izləmə və veb panel üçün MJPEG görüntü.

Öz thread-ində işləyir: idarə dövrü (wander.py, 10 Hz) kameranı gözləmir, yalnız son nəticəni
(latest()) oxuyur. Aşkarlayıcı yalnız izləmə açıq olanda və ya kimsə kameraya baxanda işləyir.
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
DEPTH_MAX = 5.0       # m, dərinlik rənglənməsinin yuxarı həddi
STREAM_FPS = 10.0     # panelə göndərilən kadr tezliyi


def txt(img, s, pos, color=(255, 255, 255), scale=0.6):
    cv2.putText(img, s, pos, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(img, s, pos, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)


class SimCamera:
    """--sim üçün saxta kamera (panel sınağı): sintetik şəkil, sabit dərinlik, maneə nöqtəsi yoxdur."""

    def __init__(self, W=640, H=480):
        self.W, self.H = W, H
        self.fx, self.fy, self.cx, self.cy = 615.0, 615.0, W / 2, H / 2
        self.height, self.name = 0.30, "SİMULYASİYA"
        self._t0 = time.time()

    def latest(self):
        t = time.time()
        img = np.zeros((self.H, self.W, 3), np.uint8)
        img[:] = (40, 34, 28)
        x = int((math.sin(t - self._t0) * 0.4 + 0.5) * self.W)
        cv2.circle(img, (x, self.H // 2), 40, (0, 160, 255), -1)
        txt(img, "SIMULYASIYA KAMERASI", (20, 40))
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
    STALE = 0.5   # s: bundan köhnə kamera nəticəsi istifadə olunmur

    def __init__(self, args, log, sim=False):
        self.log = log
        self.lock = threading.Lock()
        self.cam = None
        self.detector = None
        self.error = ""
        self.tracking = False
        self._reset_req = False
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
            log("Kamera açıldı: " + getattr(self.cam, "name", "RealSense"))
        except Exception as e:  # noqa: BLE001
            self.error = str(e)
            log("Kamera açılmadı ({}) - izləmə və kamera görüntüsü olmayacaq".format(e))
            return
        threading.Thread(target=self._run, args=(args.model,), daemon=True).start()

    # ------------------------------------------------------------ xarici API
    @property
    def ok(self):
        return self.cam is not None

    def can_track(self):
        return self.cam is not None and self.detector is not None

    def set_tracking(self, on):
        with self.lock:
            if self.tracking != on:
                self._reset_req = True      # izləyici yalnız kamera thread-ində dəyişdirilir
            self.tracking = on

    def latest(self):
        """(snapshot, yaş s) və ya None. snapshot: pts, ang, dist, search, people, state, msg."""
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
        """MJPEG üçün generator: yeni kadr gələndə JPEG baytları."""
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
        # TensorRT/CUDA bu thread-də yaradılır və yalnız burada istifadə olunur
        if model and os.path.exists(model):
            try:
                from perception import PoseDetector
                self.detector = PoseDetector(model)
                self.log("Poza modeli yükləndi: " + os.path.basename(model))
            except Exception as e:  # noqa: BLE001
                self.log("Poza modeli yüklənmədi: {}".format(e))
        else:
            self.log("Poza modeli tapılmadı ({}) - izləmə işləməyəcək".format(model))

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
                self.log("Kamera XƏTA: {!r}".format(e))
                time.sleep(0.5)

    def _process(self, color, depth, t, publish):
        cam = self.cam
        pts = cam.points_ground(depth)
        with self.lock:
            tracking, viewing = self.tracking, self.viewers > 0
            reset, self._reset_req = self._reset_req, False
        if reset:
            self.tracker.reset()
        people, target = [], None
        if self.detector is not None and (tracking or viewing):
            t1 = time.time()
            people = self.detector(color)
            self.det_ms = 0.8 * self.det_ms + 0.2 * (time.time() - t1) * 1000
            if tracking:
                target = self.tracker.update(people, color, time.time())
        ang = dist = search = None
        if target is not None:
            cx = (target["box"][0] + target["box"][2]) / 2
            ang = -math.atan2(cx - cam.cx, cam.fx)
            dist = cam.depth_at_box(depth, target["box"])
        elif tracking and self.tracker.state == "SEARCH":
            search = 1.0 if self.tracker.last_side < 0 else -1.0
        # maneə nöqtələri (panel üçün; idarə dövrü tam (N,3) massivini Obstacles-a verir)
        keep = (pts[:, 2] > OBS_MIN_H) & (pts[:, 2] < OBS_MAX_H) & \
               ~((np.abs(pts[:, 0]) < ROBOT_HALF_LEN) & (np.abs(pts[:, 1]) < ROBOT_HALF_W))
        snap = {"t": t, "pts": pts, "obs_xy": pts[keep, :2], "n_obs": int(keep.sum()),
                "ang": ang, "dist": dist, "search": search, "people": len(people),
                "state": self.tracker.state if tracking else "", "msg": self.tracker.msg if tracking else ""}
        with self.lock:
            self.snap = snap
        if publish:
            self._publish(self._render(color, depth, people, target, dist, tracking))

    # ------------------------------------------------------------ görüntü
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
                txt(img, "HEDEF" + (" {:.2f} m".format(dist) if dist else ""), (x1, max(20, y1 - 8)), col)
            elif up >= 1:
                txt(img, "el qalxib", (x1, max(20, y1 - 8)), col)
        if tracking:
            txt(img, "IZLEME: " + self.tracker.state, (10, 25), (0, 255, 0))

        d8 = np.clip(depth * (255.0 / DEPTH_MAX), 0, 255).astype(np.uint8)
        dv = cv2.applyColorMap(255 - d8, cv2.COLORMAP_JET)
        dv[depth <= 0] = 0
        if target is not None:
            x1, y1, x2, y2 = [int(v) for v in target["box"]]
            cv2.rectangle(dv, (x1, y1), (x2, y2), (255, 255, 255), 2)
        txt(dv, "Derinlik 0-{:.0f} m (qirmizi = yaxin)".format(DEPTH_MAX), (10, 25), scale=0.55)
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
