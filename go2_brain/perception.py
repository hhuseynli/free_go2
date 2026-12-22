"""
Perception: RealSense camera, person/pose detection (YOLOv8-pose), following the person who raises a hand.
"""
import ctypes
import math
import threading
import time

import cv2
import numpy as np

# COCO keypoint indices
NOSE, L_SH, R_SH, L_EL, R_EL, L_WR, R_WR, L_HIP, R_HIP = 0, 5, 6, 7, 8, 9, 10, 11, 12


# =============================================================================
# Camera
# =============================================================================
class Camera:
    """
    RealSense D435i: colour + aligned depth + IMU.
    The IMU gives the direction of gravity -> the camera's tilt (pitch/roll) is found automatically,
    and its height above the floor is estimated from the depth image.
    """

    def __init__(self, width=640, height=480, fps=15, cam_height=None, cam_x=0.30):
        import pyrealsense2 as rs
        self.rs = rs
        self.pipeline = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)
        cfg.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
        prof = self.pipeline.start(cfg)
        dev = prof.get_device()
        self.name = dev.get_info(rs.camera_info.name)
        serial = dev.get_info(rs.camera_info.serial_number)
        self.depth_scale = dev.first_depth_sensor().get_depth_scale()
        intr = prof.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        self.fx, self.fy, self.cx, self.cy = intr.fx, intr.fy, intr.ppx, intr.ppy
        self.W, self.H = width, height
        self.align = rs.align(rs.stream.color)
        # spatial_filter takes ~16 ms/frame on the Orin Nano (holds the GIL) - not needed for obstacles
        self.hole = rs.hole_filling_filter()

        self.cam_x = cam_x
        self.fixed_height = cam_height
        self.height = cam_height if cam_height else 0.30
        self.height_ok = cam_height is not None
        self.up = np.array([0.0, -1.0, 0.0])  # "up" in camera coordinates
        self.imu_ok = False

        self.lock = threading.Lock()
        self.color = None
        self.depth = None
        self.t = 0.0
        self.running = True

        try:
            self.imu_pipe = rs.pipeline()
            icfg = rs.config()
            icfg.enable_device(serial)
            icfg.enable_stream(rs.stream.accel)
            self.imu_pipe.start(icfg, self._on_imu)
        except Exception as e:  # noqa: BLE001
            print(f"[CAM] no IMU ({e}); assuming pitch=0")
            self.imu_pipe = None

        threading.Thread(target=self._loop, daemon=True).start()

    def _on_imu(self, f):
        m = f.as_motion_frame()
        if not m:
            return
        d = m.get_motion_data()
        a = np.array([d.x, d.y, d.z])
        n = np.linalg.norm(a)
        if 6.0 < n < 15.0:  # filters out the shaking of the gait
            u = a / n
            with self.lock:
                self.up = 0.98 * self.up + 0.02 * u
                self.up /= np.linalg.norm(self.up)
                self.imu_ok = True

    def _loop(self):
        while self.running:
            try:
                fr = self.pipeline.wait_for_frames(2000)
            except Exception:  # noqa: BLE001
                continue
            fr = self.align.process(fr)
            d, c = fr.get_depth_frame(), fr.get_color_frame()
            if not d or not c:
                continue
            d = self.hole.process(d)
            depth = np.asanyarray(d.get_data()).astype(np.float32) * self.depth_scale
            color = np.asanyarray(c.get_data()).copy()
            with self.lock:
                self.color, self.depth, self.t = color, depth, time.time()

    def latest(self):
        with self.lock:
            return self.color, self.depth, self.t

    def pitch_deg(self):
        with self.lock:
            u = self.up.copy()
        # angle between the forward (z) axis and the horizon; positive = looking down
        return math.degrees(math.asin(np.clip(-u[2], -1, 1)))

    def points_ground(self, depth, step=6, max_range=4.0):
        """
        Depth -> robot coordinates: X forward (from the body centre), Y left, Z height above the floor.
        Returns (N,3).
        """
        with self.lock:
            u = self.up.copy()
        d = depth[::step, ::step]
        h, w = d.shape
        uu, vv = np.meshgrid(np.arange(w) * step, np.arange(h) * step)
        ok = (d > 0.15) & (d < max_range)
        z = d[ok]
        x = (uu[ok] - self.cx) * z / self.fx
        y = (vv[ok] - self.cy) * z / self.fy
        P = np.stack([x, y, z], 1)

        f = np.array([0.0, 0.0, 1.0]) - u[2] * u
        f /= np.linalg.norm(f) + 1e-9
        left = np.cross(u, f)
        up_c = P @ u
        fwd = P @ f
        lat = P @ left

        if not self.fixed_height:
            self._estimate_height(-up_c, vv[ok], h * step)
        Z = self.height + up_c
        return np.stack([fwd + self.cam_x, lat, Z], 1).astype(np.float32)

    def _estimate_height(self, drop, v, img_h):
        # The floor is the lowest surface: in the lower half of the picture it is the deepest well-filled part
        # of the histogram of "distance below the camera".
        sel = drop[(v > img_h * 0.5) & (drop > 0.08) & (drop < 1.0)]
        if sel.size < 200:
            return
        hist, edges = np.histogram(sel, bins=np.arange(0.08, 1.0, 0.01))
        good = np.where(hist > 0.03 * sel.size)[0]
        if good.size == 0:
            return
        cand = edges[good[-1]] + 0.005
        if 0.10 < cand < 0.9:
            self.height = cand if not self.height_ok else 0.95 * self.height + 0.05 * cand
            self.height_ok = True

    def depth_at_box(self, depth, box):
        x1, y1, x2, y2 = [int(v) for v in box]
        w, h = x2 - x1, y2 - y1
        rx1, rx2 = x1 + int(w * 0.3), x2 - int(w * 0.3)
        ry1, ry2 = y1 + int(h * 0.2), y1 + int(h * 0.55)
        patch = depth[max(0, ry1):max(1, ry2), max(0, rx1):max(1, rx2)]
        vals = patch[(patch > 0.2) & (patch < 8.0)]
        return float(np.median(vals)) if vals.size > 20 else None

    def stop(self):
        self.running = False
        time.sleep(0.1)
        self.pipeline.stop()
        if self.imu_pipe:
            self.imu_pipe.stop()


# =============================================================================
# YOLOv8-pose detector (TensorRT on the Jetson, OpenCV DNN on a PC)
# =============================================================================
class _TrtBackend:
    def __init__(self, path):
        import tensorrt as trt
        for lib in ("libcudart.so", "/usr/local/cuda/lib64/libcudart.so"):
            try:
                self.cuda = ctypes.CDLL(lib)
                break
            except OSError:
                continue
        self.cuda.cudaMalloc.argtypes = [ctypes.POINTER(ctypes.c_void_p), ctypes.c_size_t]
        self.cuda.cudaMemcpy.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.c_size_t, ctypes.c_int]
        logger = trt.Logger(trt.Logger.WARNING)
        with open(path, "rb") as f:
            self.engine = trt.Runtime(logger).deserialize_cuda_engine(f.read())
        self.ctx = self.engine.create_execution_context()
        self.bindings, self.host, self.dev, self.is_in = [], [], [], []
        for i in range(self.engine.num_bindings):
            shape = tuple(self.engine.get_binding_shape(i))
            dtype = trt.nptype(self.engine.get_binding_dtype(i))
            arr = np.zeros(shape, dtype)
            ptr = ctypes.c_void_p()
            if self.cuda.cudaMalloc(ctypes.byref(ptr), arr.nbytes) != 0:
                raise RuntimeError("cudaMalloc failed")
            self.host.append(arr)
            self.dev.append(ptr)
            self.bindings.append(ptr.value)
            self.is_in.append(self.engine.binding_is_input(i))

    def __call__(self, x):
        for h, d, inp in zip(self.host, self.dev, self.is_in):
            if inp:
                np.copyto(h, x.astype(h.dtype))
                self.cuda.cudaMemcpy(d, h.ctypes.data, h.nbytes, 1)
        self.ctx.execute_v2(self.bindings)
        for h, d, inp in zip(self.host, self.dev, self.is_in):
            if not inp:
                self.cuda.cudaMemcpy(h.ctypes.data, d, h.nbytes, 2)
                return h.astype(np.float32)


class _CvBackend:
    def __init__(self, path):
        self.net = cv2.dnn.readNetFromONNX(path)

    def __call__(self, x):
        self.net.setInput(x)
        return self.net.forward()


class PoseDetector:
    def __init__(self, path, size=640, conf=0.45):
        self.size, self.conf = size, conf
        self.backend = _TrtBackend(path) if path.endswith(".engine") else _CvBackend(path)

    def __call__(self, bgr):
        h0, w0 = bgr.shape[:2]
        r = min(self.size / w0, self.size / h0)
        nw, nh = int(round(w0 * r)), int(round(h0 * r))
        dx, dy = (self.size - nw) // 2, (self.size - nh) // 2
        canvas = np.full((self.size, self.size, 3), 114, np.uint8)
        canvas[dy:dy + nh, dx:dx + nw] = cv2.resize(bgr, (nw, nh))
        x = canvas[:, :, ::-1].transpose(2, 0, 1)[None].astype(np.float32) / 255.0
        out = self.backend(np.ascontiguousarray(x)).reshape(56, -1).T
        out = out[out[:, 4] > self.conf]
        if out.size == 0:
            return []
        cx, cy, w, h = out[:, 0], out[:, 1], out[:, 2], out[:, 3]
        boxes = np.stack([cx - w / 2, cy - h / 2, w, h], 1)
        idx = cv2.dnn.NMSBoxes(boxes.tolist(), out[:, 4].tolist(), self.conf, 0.5)
        idx = np.array(idx).reshape(-1)
        people = []
        for i in idx:
            bx, by, bw, bh = boxes[i]
            box = np.array([(bx - dx) / r, (by - dy) / r, (bx + bw - dx) / r, (by + bh - dy) / r])
            box[[0, 2]] = box[[0, 2]].clip(0, w0 - 1)
            box[[1, 3]] = box[[1, 3]].clip(0, h0 - 1)
            k = out[i, 5:].reshape(17, 3).copy()
            k[:, 0] = (k[:, 0] - dx) / r
            k[:, 1] = (k[:, 1] - dy) / r
            people.append({"box": box, "score": float(out[i, 4]), "kp": k})
        return people


# =============================================================================
# Following the person who raises a hand
# =============================================================================
def hands_up(kp, box, kconf=0.4):
    """0 - no hand raised, 1 - one hand, 2 - both hands (the wrist is well above the shoulder)."""
    margin = 0.12 * (box[3] - box[1])
    n = 0
    for wr, sh in ((L_WR, L_SH), (R_WR, R_SH)):
        if kp[wr, 2] > kconf and kp[sh, 2] > kconf and kp[wr, 1] < kp[sh, 1] - margin:
            n += 1
    return n


def iou(a, b):
    x1, y1 = max(a[0], b[0]), max(a[1], b[1])
    x2, y2 = min(a[2], b[2]), min(a[3], b[3])
    inter = max(0, x2 - x1) * max(0, y2 - y1)
    ua = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / ua if ua > 0 else 0.0


def torso_hist(bgr, box):
    x1, y1, x2, y2 = [int(v) for v in box]
    w, h = x2 - x1, y2 - y1
    roi = bgr[y1 + int(h * 0.2):y1 + int(h * 0.6), x1 + int(w * 0.25):x2 - int(w * 0.25)]
    if roi.size < 30:
        return None
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    hist = cv2.calcHist([hsv], [0, 1], None, [16, 16], [0, 180, 0, 256])
    cv2.normalize(hist, hist)
    return hist


def hist_sim(a, b):
    if a is None or b is None:
        return 0.0
    return float(cv2.compareHist(a, b, cv2.HISTCMP_CORREL))


class HandRaiseTracker:
    """
    WAIT   -> when somebody raises a hand for ~0.7 s, picks them as the target (LOCKED)
    LOCKED -> follows the target by box overlap + colour of the clothes
              if the target raises BOTH hands for ~1 s -> lets go (WAIT)
    SEARCH -> when the target is lost, turns to the side where it was last seen (10 s), then WAIT
    """

    LOCK_TIME, RELEASE_TIME, LOST_TIME, SEARCH_TIME = 0.7, 1.0, 0.8, 10.0

    def __init__(self):
        self.reset()

    def reset(self):
        self.state = "WAIT"
        self.box = None
        self.hist = None
        self.cand_box, self.cand_t0 = None, 0.0
        self.release_t0 = None
        self.last_seen = 0.0
        self.last_side = 0.0  # + right, - left (in the picture)
        self.search_t0 = 0.0
        self.msg = "Waiting for a person to raise a hand"

    def update(self, people, bgr, now):
        W = bgr.shape[1]
        for p in people:
            p["up"] = hands_up(p["kp"], p["box"])

        if self.state == "WAIT":
            raised = [p for p in people if p["up"] >= 1]
            if not raised:
                self.cand_box = None
                return None
            best = max(raised, key=lambda p: iou(p["box"], self.cand_box) if self.cand_box is not None else 0)
            if self.cand_box is None or iou(best["box"], self.cand_box) < 0.2:
                self.cand_box, self.cand_t0 = best["box"], now
            self.cand_box = best["box"]
            if now - self.cand_t0 >= self.LOCK_TIME:
                self._lock(best, bgr, now)
                return best
            self.msg = f"Hand raised... {now - self.cand_t0:.1f}s"
            return None

        # LOCKED or SEARCH: find the target
        match, score = None, 0.0
        for p in people:
            h = torso_hist(bgr, p["box"])
            s_hist = hist_sim(h, self.hist)
            if self.state == "LOCKED":
                ov = iou(p["box"], self.box)
                cdist = abs((p["box"][0] + p["box"][2]) / 2 - (self.box[0] + self.box[2]) / 2) / W
                if ov < 0.1 and cdist > 0.25:
                    continue
                s = ov + 0.5 * max(s_hist, 0) + (0.3 - cdist)
            else:  # SEARCH: only by colour, or somebody new raising a hand
                s = s_hist if s_hist > 0.6 else (0.5 if p["up"] >= 1 else -1)
            if s > score:
                match, score, match_hist = p, s, h

        if match is not None:
            self.box = match["box"]
            if match_hist is not None and self.hist is not None:
                self.hist = cv2.addWeighted(self.hist, 0.9, match_hist, 0.1, 0)
            self.last_seen = now
            self.last_side = (match["box"][0] + match["box"][2]) / 2 / W - 0.5
            self.state = "LOCKED"
            if match["up"] == 2:
                self.release_t0 = self.release_t0 or now
                if now - self.release_t0 > self.RELEASE_TIME:
                    self.reset()
                    self.msg = "Both hands raised - following stopped"
                    return None
                self.msg = "Both hands: stopping..."
            else:
                self.release_t0 = None
                self.msg = "Following"
            match["target"] = True
            return match

        if self.state == "LOCKED" and now - self.last_seen > self.LOST_TIME:
            self.state, self.search_t0 = "SEARCH", now
        if self.state == "SEARCH":
            if now - self.search_t0 > self.SEARCH_TIME:
                self.reset()
                self.msg = "Target lost. Raise a hand again"
                return None
            self.msg = f"Target lost, searching ({self.SEARCH_TIME - (now - self.search_t0):.0f}s)"
        return None

    def _lock(self, p, bgr, now):
        self.state = "LOCKED"
        self.box = p["box"]
        self.hist = torso_hist(bgr, p["box"])
        self.last_seen = now
        self.release_t0 = None
        self.msg = "Target picked - following"
