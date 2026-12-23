"""Names for things: chairs, tables, plants, screens... from the colour picture, about once a second, only while somebody
looks at the app. Optional: without models/yolov8n.engine (or .onnx) the app shows plain shapes from the LiDAR.
Own thread and own model, so the obstacle points of camera_worker never wait for it."""
import math
import os
import threading
import time

import cv2
import numpy as np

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


def distance(depth, box, kind=""):
    """The near surface of the thing: the background also shows between the legs of a chair."""
    x1, y1, x2, y2 = box
    if kind == "plant":                                     # what stands in front of it covers the pot, not the leaves
        y2 = y1 + .55 * (y2 - y1)
    w, h = x2 - x1, y2 - y1
    p = depth[max(0, int(y1 + .15 * h)):max(1, int(y2 - .1 * h)), max(0, int(x1 + .15 * w)):max(1, int(x2 - .15 * w))]
    p = p[(p > .25) & (p < 6)]
    return float(np.percentile(p, 25)) if p.size > 30 else None


class Spotter:
    def __init__(self, cam, model, log, pose=lambda: None):
        self.cam, self.log, self.pose = cam, log, pose
        self.until, self.last, self.ms, self.ok = -1e9, None, 0.0, False
        if os.path.exists(model) or os.path.exists(os.path.splitext(model)[0] + ".onnx"):
            threading.Thread(target=self._run, args=(model if os.path.exists(model) else os.path.splitext(model)[0] + ".onnx",), daemon=True).start()

    def watch(self, seconds=3.0):
        self.until = time.monotonic() + seconds

    def look(self, net, color, depth, size=640):
        h, w = color.shape[:2]
        r = min(size / w, size / h)
        nw, nh = int(round(w * r)), int(round(h * r))
        dx, dy = (size - nw) // 2, (size - nh) // 2
        img = np.full((size, size, 3), 114, np.uint8)
        img[dy:dy + nh, dx:dx + nw] = cv2.resize(color, (nw, nh))
        out = net(np.ascontiguousarray(img[:, :, ::-1].transpose(2, 0, 1)[None].astype(np.float32) / 255.0))
        res = []
        for kind, box, _ in decode(out, r, dx, dy):
            if box[0] < 4 and box[2] > w - 4:              # fills the picture: too near to know where it is
                continue
            d = distance(depth, box, kind)
            if d is not None:
                res.append((kind, -math.atan2((box[0] + box[2]) / 2 - self.cam.cx, self.cam.fx), d, (box[2] - box[0]) * d / self.cam.fx))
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
                    color, depth, t = self.cam.latest()
                    if color is not None and time.time() - t < .5:
                        p = self.pose()
                        self.last = {"t": t, "pose": p, "list": self.look(net, color, depth)}
                        self.ms = (time.monotonic() - t0) * 1000
                except Exception as e:  # noqa: BLE001  never let the names stop
                    self.log("Object model: {!r}".format(e))
                    time.sleep(5)
            time.sleep(max(.05, PERIOD - (time.monotonic() - t0)))
