"""Names for things: chairs, tables, plants, screens... from the colour picture, about once a second, only while somebody
looks at the app. Optional: without models/yolov8n.engine (or .onnx) the app shows plain shapes from the LiDAR.
Own thread and own model, so the obstacle points of camera_worker never wait for it."""
import os
import threading
import time

import cv2
import numpy as np

from sight import front_place, shift

KIND = {15: "animal", 16: "animal", 13: "sofa", 24: "bag", 26: "bag", 28: "bag", 56: "chair", 57: "sofa", 58: "plant", 59: "sofa", 60: "table", 62: "screen", 72: "fridge"}
PERIOD = 1.0


def decode(out, r, dx, dy, conf=0.45):
    """YOLOv8 output (84, N) -> [(kind, box in the picture, score)]."""
    out = np.asarray(out).reshape(84, -1).T
    c = out[:, 4:].argmax(1)
    s = out[np.arange(len(out)), 4 + c]
    ok = (s > conf) & np.isin(c, list(KIND))
    out, c, s = out[ok], c[ok], s[ok]
    if not len(out):
        return []
    b = np.stack([out[:, 0] - out[:, 2] / 2, out[:, 1] - out[:, 3] / 2, out[:, 2], out[:, 3]], 1)
    keep = np.array(cv2.dnn.NMSBoxes((b + np.stack([c * 4096.0, c * 0.0, c * 0.0, c * 0.0], 1)).tolist(), s.tolist(), conf, 0.5)).reshape(-1)
    return [(KIND[int(c[k])], ((b[k, 0] - dx) / r, (b[k, 1] - dy) / r, (b[k, 0] + b[k, 2] - dx) / r, (b[k, 1] + b[k, 3] - dy) / r), float(s[k])) for k in keep]


class Spotter:
    def __init__(self, cam, model, log, pose=lambda t: None, worker=None):
        """cam: depth camera. worker: camera_worker.CameraWorker; its front camera is the better one for furniture."""
        self.front, self.worker = getattr(worker, "front", None), worker
        self.cam, self.log, self.pose = cam, log, pose
        self.until, self.last, self.ms, self.ok = -1e9, None, 0.0, False
        if os.path.exists(model) or os.path.exists(os.path.splitext(model)[0] + ".onnx"):
            threading.Thread(target=self._run, args=(model if os.path.exists(model) else os.path.splitext(model)[0] + ".onnx",), daemon=True).start()

    def watch(self, seconds=3.0):
        self.until = time.monotonic() + seconds

    def _boxes(self, net, color, size=640):
        h, w = color.shape[:2]
        r = min(size / w, size / h)
        nw, nh = int(round(w * r)), int(round(h * r))
        dx, dy = (size - nw) // 2, (size - nh) // 2
        img = np.full((size, size, 3), 114, np.uint8)
        img[dy:dy + nh, dx:dx + nw] = cv2.resize(color, (nw, nh))
        out = net(np.ascontiguousarray(img[:, :, ::-1].transpose(2, 0, 1)[None].astype(np.float32) / 255.0))
        return [(k, b) for k, b, _ in decode(out, r, dx, dy) if not (b[0] < 4 and b[2] > w - 4)]      # fills the picture: too near to know where it is

    def look_front(self, net, img):
        """Furniture in the front picture. The LiDAR tells how far."""
        h, w = img.shape[:2]
        up, height = self.worker.stand()
        res = []
        for kind, box in self._boxes(net, img):
            a, d, wide = front_place(box, w, h, self.worker.scan(), up, height)
            if d is not None:
                res.append((kind, *shift(a, d, self.worker.cam_x), wide))
        return res

    def look(self, net, color, depth):
        res = []
        for kind, box in self._boxes(net, color):
            # the near surface: the background also shows between the legs of a chair. What stands in front of a plant covers the pot, not the leaves
            d = self.cam.ahead(depth, box, (.15, .15, .85, .5 if kind == "plant" else .9), 25, .25, 6, 30)
            if d is not None:
                res.append((kind, self.cam.bearing(box), d, (box[2] - box[0]) * d / self.cam.fx))
        return res

    def _run(self, model):
        try:
            from perception import _CvBackend, _TrtBackend
            net = _TrtBackend(model) if model.endswith(".engine") else _CvBackend(model)
            self.ok = True
            self.log("Object model loaded: " + os.path.basename(model))
        except Exception as e:  # noqa: BLE001
            self.log("Object model not loaded: {}".format(e))
            return
        while True:
            t0 = time.monotonic()
            if t0 < self.until:
                try:
                    img = None
                    if self.front is not None:
                        self.front.want()
                        t1 = time.time()                    # a picture from now, to go with the LiDAR points from now
                        while time.time() - t1 < .7 and self.front.t < t1:
                            time.sleep(.02)
                        img, t = self.front.latest()
                    if img is not None:
                        p = self.pose(t)
                        self.last = {"t": t, "pose": p, "list": self.look_front(net, img)}
                        self.ms = (time.monotonic() - t0) * 1000
                    color, depth, t = self.cam.latest() if img is None else (None, None, 0)
                    if color is not None and time.time() - t < .5:
                        p = self.pose(t)
                        self.last = {"t": t, "pose": p, "list": self.look(net, color, depth)}
                        self.ms = (time.monotonic() - t0) * 1000
                except Exception as e:  # noqa: BLE001  never let the names stop
                    self.log("Object model: {!r}".format(e))
                    time.sleep(5)
            time.sleep(max(.05, PERIOD - (time.monotonic() - t0)))
