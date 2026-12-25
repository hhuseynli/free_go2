"""Names for things: chairs, tables, plants, screens... from the colour picture, about once a second, only while somebody
looks at the app. Optional: without models/objects.engine (get_objects.sh) the app shows plain shapes from the LiDAR.
Own thread and own model, so the obstacle points of camera_worker never wait for it."""
import importlib.util
import os
import threading
import time

import cv2
import numpy as np

from sight import front_place, shift

KIND = {15: "animal", 16: "animal", 13: "sofa", 24: "bag", 26: "bag", 28: "bag", 56: "chair", 57: "sofa", 58: "plant", 59: "sofa", 60: "table", 62: "screen", 72: "fridge"}
# So sure the model must be. Measured with YOLO26m on COCO val2017, whole things over 2 % of the picture: about 9 of 10 names are right, tables 8.5, plants 8 of 10
SURE = {"chair": .5, "sofa": .5, "table": .6, "plant": .6, "screen": .5, "bag": .6, "fridge": .5, "animal": .6}
STRONG = .75                 # such a look counts twice
SIZE = 640, 384              # what the model takes (get_objects.sh): the whole front picture without grey bars
PERIOD = 1.0


def _over(a, b):
    """Overlap of two boxes, and how much of a lies in b."""
    w, h = min(a[2], b[2]) - max(a[0], b[0]), min(a[3], b[3]) - max(a[1], b[1])
    if w <= 0 or h <= 0:
        return 0.0, 0.0
    A, B = (a[2] - a[0]) * (a[3] - a[1]), (b[2] - b[0]) * (b[3] - b[1])
    return w * h / (A + B - w * h), w * h / A


def decode(out, r, dx, dy):
    """YOLOv8, 11 or 26 (without its own end) output (84, N) -> [(kind, box in the picture, score)]. One name for one thing; no bag on somebody's shoulder."""
    out = np.asarray(out).reshape(84, -1).T
    c = out[:, 4:].argmax(1)
    s = out[np.arange(len(out)), 4 + c]
    need = np.full(80, 9.0)
    need[0] = .4                                                   # people come from the pose model; here only to know what they carry
    for k, kind in KIND.items():
        need[k] = SURE[kind]
    ok = s > need[c]
    out, c, s = out[ok], c[ok], s[ok]
    res, people = [], []
    for k in np.argsort(-s):
        x, y, w, h = out[k, :4]
        box = tuple(float(v) for v in ((x - w / 2 - dx) / r, (y - h / 2 - dy) / r, (x + w / 2 - dx) / r, (y + h / 2 - dy) / r))
        if c[k] == 0:
            people.append(box)
            continue
        kind = KIND[int(c[k])]
        if all(_over(box, b)[0] < (.5 if q == kind else .7) for q, b, _ in res):        # the surest name wins
            res.append((kind, box, float(s[k])))
    return [q for q in res if q[0] != "bag" or all(_over(q[1], b)[1] < .6 for b in people)]


def pick(model):
    """The file to load, or None. On the robot only the .engine: the .onnx would run on the CPU that the walking needs."""
    if os.path.exists(model):
        return model
    onnx = os.path.splitext(model)[0] + ".onnx"
    return onnx if os.path.exists(onnx) and importlib.util.find_spec("tensorrt") is None else None


class Net:
    """The model with its picture size. Tried once with an empty picture: a wrong or broken file shows here, not later."""

    def __init__(self, path):
        from perception import _CvBackend, _TrtBackend
        self.w, self.h = SIZE
        if path.endswith(".engine"):
            self.run = _TrtBackend(path)
            self.h, self.w = next(h.shape for h, i in zip(self.run.host, self.run.is_in) if i)[2:]
        else:
            self.run = _CvBackend(path)
        out = np.asarray(self.run(np.zeros((1, 3, self.h, self.w), np.float32)))
        if out.size != 84 * (self.w * self.h * 21 // 1024) or not np.isfinite(out).all():
            raise ValueError("this is not the object model, its answer has the shape {}".format(out.shape))

    def __call__(self, color):
        """-> [(kind, box, score)]"""
        h, w = color.shape[:2]
        r = min(self.w / w, self.h / h)
        nw, nh = int(round(w * r)), int(round(h * r))
        dx, dy = (self.w - nw) // 2, (self.h - nh) // 2
        img = np.full((self.h, self.w, 3), 114, np.uint8)
        img[dy:dy + nh, dx:dx + nw] = cv2.resize(color, (nw, nh), interpolation=cv2.INTER_AREA if r < 1 else cv2.INTER_LINEAR)
        return decode(self.run(np.ascontiguousarray(img[:, :, ::-1].transpose(2, 0, 1)[None].astype(np.float32) / 255.0)), r, dx, dy)


class Spotter:
    def __init__(self, cam, model, log, pose=lambda t: None, worker=None):
        """cam: depth camera. worker: camera_worker.CameraWorker; its front camera is the better one for furniture."""
        self.front, self.worker = getattr(worker, "front", None), worker
        self.cam, self.log, self.pose = cam, log, pose
        self.until, self.last, self.ms, self.ok = -1e9, None, 0.0, False
        path = pick(model) if model else None
        if path is None:
            log("No object model ({}): shapes without names in the app. get_objects.sh makes it".format(os.path.basename(model or "none")))
        else:
            threading.Thread(target=self._run, args=(path,), name="spotter", daemon=True).start()

    def watch(self, seconds=3.0):
        self.until = time.monotonic() + seconds

    @staticmethod
    def _boxes(net, color):
        """-> [(kind, box, strong, cut)]. cut: the picture ends in the middle of it, so what it is and how wide is a guess."""
        w = color.shape[1]
        e = .01 * w
        return [(k, b, s > STRONG, b[0] < e or b[2] > w - e) for k, b, s in net(color) if not (b[0] < e and b[2] > w - e)]      # fills the picture: too near to know where it is

    def look_front(self, net, img):
        """Furniture in the front picture. The LiDAR tells how far."""
        h, w = img.shape[:2]
        up, height = self.worker.stand()
        res = []
        for kind, box, strong, cut in self._boxes(net, img):
            a, d, wide = front_place(box, w, h, self.worker.scan(), up, height)
            if d is not None:
                res.append((kind, *shift(a, d, self.worker.cam_x), wide, strong, cut))
        return res

    def look(self, net, color, depth):
        res = []
        for kind, box, strong, cut in self._boxes(net, color):
            # the near surface: the background also shows between the legs of a chair. What stands in front of a plant covers the pot, not the leaves
            d = self.cam.ahead(depth, box, (.15, .15, .85, .5 if kind == "plant" else .9), 25, .25, 6, 30)
            if d is not None:
                res.append((kind, self.cam.bearing(box), d, (box[2] - box[0]) * d / self.cam.fx, strong, cut))
        return res

    def _run(self, model):
        try:
            net = Net(model)
            self.ok = True
            self.log("Object model loaded: " + os.path.basename(model))
        except Exception as e:  # noqa: BLE001
            self.log("Object model not loaded, shapes without names in the app: {!r}".format(e))
            return
        bad = 0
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
                    bad = 0
                except Exception as e:  # noqa: BLE001  one bad picture does not stop the names
                    bad += 1
                    if bad == 1:
                        self.log("Object model: {!r}".format(e))
                    if bad >= 5:
                        self.ok = False
                        self.log("Object model switched off, shapes without names in the app")
                        return
                    time.sleep(5)
            time.sleep(max(.05, PERIOD - (time.monotonic() - t0)))
