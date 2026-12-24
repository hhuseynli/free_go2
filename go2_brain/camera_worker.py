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

import gestures
from sight import FrontEye, View, from_here, front_place, one, pairs, points_there, shift, step_between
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
    0-2 sure ones, against 6-13 in people. Whoever is greeted or walked up to must have a body. The camera that looks up often sees only a head: three joints of a face are enough."""
    k = np.asarray(p["kp"])[:, 2] > .6
    return int(k.sum()) >= 4 or int(k[:5].sum()) >= 3


def trunk(p):
    """The part of a person to measure at: from shoulder to shoulder, or the face. Beside a raised arm the box shows the wall."""
    k, box = np.asarray(p["kp"]), p["box"]
    if k[5, 2] > .5 and k[6, 2] > .5 and abs(k[5, 0] - k[6, 0]) > .15 * (box[2] - box[0]):
        x1, x2, y = min(k[5, 0], k[6, 0]), max(k[5, 0], k[6, 0]), (k[5, 1] + k[6, 1]) / 2
        w = x2 - x1
        if y + .2 * w < box[3]:
            return x1 + .1 * w, y, x2 - .1 * w, min(box[3], y + .9 * w)
    f = k[:5][k[:5, 2] > .5]
    if len(f) >= 3 and np.ptp(f[:, 0]) > 8:
        w = np.ptp(f[:, 0])
        return f[:, 0].min(), f[:, 1].mean() - .3 * w, f[:, 0].max(), f[:, 1].mean() + .5 * w
    return None


def place(cam, depth, p):
    """(direction, forward distance or None) of a person in the depth camera's picture."""
    t = trunk(p)
    d = cam.ahead(depth, t, (0, 0, 1, 1), 50) if t is not None and hasattr(cam, "ahead") else None
    return (cam.bearing(t), d) if d is not None else (cam.bearing(p["box"]), cam.depth_at_box(depth, p["box"]))


def person_place(cam, depth, p):
    """The same for the picture in the app: to the middle of the body, and never the wall."""
    t = trunk(p)
    d = cam.ahead(depth, t, (0, 0, 1, 1), 40, .25) if t is not None else None
    if d is not None:
        return cam.bearing(t), d + .08
    d = cam.ahead(depth, p["box"], (.2, 1 / 6, .8, .8), 30, .25, 8, 40)
    return cam.bearing(p["box"]), None if d is None else d + .08


class SimCamera(View):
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

    def stop(self):
        pass


class CameraWorker:
    face_until = -1e9
    study_q = None                 # an uploaded picture waiting for the detector
    watch_t = -1e9
    STALE = 0.5   # s: camera results older than this are not used
    kinds = None  # robots.Kinds: who is a person and who a robot. None: everybody is a person
    was = staticmethod(lambda t: None)
    _front_judged = 0.0
    last_seen, last_front = None, None        # newest look of each camera for the app: {"t", "list"}. It asks less often than the pictures come

    def __init__(self, args, log, sim=False, scan=lambda: None, stand=lambda: (0.0, None), busy=lambda: False, was=lambda t: None):
        """scan(): LiDAR obstacles now, robot coordinates. stand(): (nose up in rad, height of the front camera or None). busy(): docking.
        was(time.time()): where he stood then, on the map."""
        self.was = was
        self.log, self.scan, self.stand = log, scan, stand
        self.cam_x = getattr(args, "cam_x", 0.30)
        self.front = None if sim or getattr(args, "no_front_camera", False) else FrontEye(log, busy=busy)
        self.front_t, self.front_people = 0.0, []       # [(direction, distance, hands up, colours, gestures.read, mark)] of the newest front picture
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
        self.faces = {}                # newest face of each camera for faces.py: "top" or "front" -> (time.time(), 112 x 112 picture, pixels between the eyes)
        self.study_lock = threading.Lock()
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
                self.cam = Camera(cam_height=args.cam_height, cam_x=args.cam_x, cam_up=getattr(args, "cam_up", 0.0))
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

    def want_face(self, seconds=1.0):
        self.face_until = time.monotonic() + seconds
        self.watch_t = max(self.watch_t, self.face_until)        # both cameras look for people, also while he does nothing

    def study(self, img, wait=6.0):
        """The face in an uploaded picture -> (face, "") or (None, why). Called from other threads: the detector may only run in the camera thread."""
        if self.cam is None or self.detector is None:
            raise RuntimeError("The camera or its model is not running")
        with self.study_lock:                                     # one at a time
            job = self.study_q = dict(img=img, done=threading.Event())
            if not job["done"].wait(wait):
                self.study_q = None
                raise RuntimeError("The camera does not answer")
        if "error" in job:
            raise RuntimeError("The picture could not be searched")
        return job["res"]

    def _study(self):
        """In the camera thread, one picture between two camera pictures."""
        job, self.study_q = self.study_q, None
        if job is None:
            return
        try:
            from faces import only_face
            job["res"] = only_face(job["img"], self.detector)
        except Exception as e:  # noqa: BLE001
            job["error"] = e
            self.log("Faces: {!r}".format(e))
        job["done"].set()

    def _keep_face(self, img, people, t, cam="top"):
        if people and time.monotonic() < self.face_until:
            from faces import find
            try:
                face, eyes = find(img, [p for p in people if is_body(p)], self.detector, size=True)
            except Exception as e:  # noqa: BLE001  names are a nicety: finding people must go on
                self.face_until = -1e9
                self.log("Faces: {!r}".format(e))
                return
            if face is not None:
                self.faces[cam] = (t, face, eyes)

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
        told, started = False, time.time()
        while self.running:
            try:
                self._study()
                color, depth, t = self.cam.latest()
                if color is None or t == last_t:
                    time.sleep(0.005)
                    continue
                last_t = t
                t0 = time.time()
                due = self.viewers > 0 and t0 - last_pub >= 1.0 / STREAM_FPS
                if due:
                    last_pub = t0
                if not told and t0 - started > 3:
                    told, up = True, -self.cam.pitch_deg()
                    self.log("Depth camera looks {:.0f} deg {}{}".format(abs(up), "up" if up >= 0 else "down",
                             "" if getattr(self.cam, "imu_ok", True) else " (from --cam-up, it has no IMU)"))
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
        bodies = [p for p in people if is_body(p)]
        near = self._nearest(bodies) if seek else None
        k = next((i for i, p in enumerate(bodies) if p is near), None)
        colours, top, arms = None, [], []
        if near is not None:
            from perception import torso_hist
            colours = torso_hist(color, near["box"])
        if looked:
            from perception import hands_up
            top = [place(cam, depth, p) + (hands_up(p["kp"], p["box"]),) for p in bodies]
            arms = [gestures.read(p, t) for p in bodies]
        # "seen" and "front" are for the app only (scene.py). Everything that moves the robot reads "persons", "near", "people"
        if self.front is not None and self.detector is not None and (seek or mono < self.watch_t):
            self._look_front()
        far = self._front_now(t) if self.front is not None and time.time() - self.front_t < .6 else []       # [(direction, distance, hands up, colours, arms, mark, number)]
        P = pairs(top, [q[:3] for q in far])                                  # everybody once: those of the upper camera first, in their order
        both = [one(top[i] if i is not None else None, far[j][:3] if j is not None else None) for i, j in P]
        arms = [gestures.join(arms[i] if i is not None else None, far[j][4] if j is not None else None) for i, j in P]
        persons = both if seek else []
        wears = None                             # [(direction, distance, colours, camera)]: to know who was greeted already (greet.Met). The numbers are those of "persons"
        if seek:
            from perception import torso_hist
            wears = ([both[n][:2] + (torso_hist(color, bodies[i]["box"]), "top") for n, (i, _) in enumerate(P) if i is not None]
                     + [both[n][:2] + (far[j][3], "front") for n, (_, j) in enumerate(P) if j is not None])
        if seek and k is None:                   # too far or too small for the camera that looks up
            k = min((n for n, q in enumerate(both) if q[1] is not None), key=lambda n: both[n][1], default=None)
            colours = far[P[k][1]][3] if k is not None else None
        near, hands = (both[k][:2], arms[k]) if k is not None else (None, None)
        who, meet = [None] * len(top), dict(guests=persons, guest=near, maybe=persons, only_robot=False)
        if self.kinds is not None and (looked or far):
            try:
                who, meet, colours, hands = self._who(color, bodies, far, P, both, arms, k, colours, t, seek)
            except Exception as e:  # noqa: BLE001  seeing people must go on
                self._no_kinds(e)
        if seek:                                 # nobody is taken for a robot that stood there
            real = {q[:2] for q in meet["maybe"]}
            wears = [w for w in wears if w[:2] in real]
        if looked:
            self._keep_face(color, [p for p, k in zip(bodies, who) if k != "robot"], t)
            self.last_seen = {"t": t, "list": [person_place(cam, depth, p) + (q[2] > 0, None if k is None else k == "robot") for p, q, k in zip(bodies, top, who)]}
        if watch and not (tracking or viewing or seek):
            people = []                # as before: without a reason to look, it knows of nobody
        ang = dist = search = None
        if target is not None:
            ang, dist = place(cam, depth, target)
        elif tracking and self.tracker.state == "SEARCH":
            search = 1.0 if self.tracker.last_side < 0 else -1.0
        # obstacle points (for the panel; the control loop gives the full (N,3) array to Obstacles)
        keep = (pts[:, 2] > OBS_MIN_H) & (pts[:, 2] < OBS_MAX_H) & \
               ~((np.abs(pts[:, 0]) < ROBOT_HALF_LEN) & (np.abs(pts[:, 1]) < ROBOT_HALF_W))
        snap = {"t": t, "pts": pts, "obs_xy": pts[keep, :2], "n_obs": int(keep.sum()),
                "ang": ang, "dist": dist, "search": search, "near": near, "hands": hands, "colours": colours, "wears": wears, "persons": persons,
                "seen": self.last_seen, "front": self.last_front, "people": max(len(people), len(persons)),
                "state": self.tracker.state if tracking else "", "msg": self.tracker.msg if tracking else ""}
        snap.update(meet)
        with self.lock:
            self.snap = snap
        if publish:
            self._publish(self._render(color, depth, people, target, dist, tracking))

    def _look_front(self):
        """People in the newest front picture, once per picture: as seen from where he stood when it was taken."""
        self.front.want()
        img, t = self.front.latest()
        if img is None or t == self.front_t:
            return
        from perception import hands_up, torso_hist
        h, w = img.shape[:2]
        up, height = self.stand()
        pts, res = points_there(self.scan(), step_between(self.was(t), self.was(time.time()))), []       # the LiDAR is newer than the picture
        people, real = self.detector(img), []
        for p in people:
            if not is_body(p):
                continue
            a, d, _ = front_place(p["box"], w, h, pts, up, height)
            if d is not None:
                a, d = shift(a, d + .08, self.cam_x)
            if self.kinds is None or not self.kinds.is_robot(self.was(t), a, d):
                real.append(p)
            res.append((a, d, hands_up(p["kp"], p["box"]), torso_hist(img, p["box"]), gestures.read(p, t), self._mark(img, p)))
        self._keep_face(img, real, t, "front")
        self.front_t, self.front_people = t, res
        self.last_front = {"t": t, "list": [(q[0], q[1], q[2] > 0, None) for q in res]}

    def _no_kinds(self, e):
        self.kinds = None
        self.log("Person or robot: {!r}. Everybody counts as a person now".format(e))

    def _mark(self, img, p):
        try:
            return self.kinds.mark(img, p) if self.kinds is not None else None
        except Exception as e:  # noqa: BLE001
            self._no_kinds(e)

    def _who(self, img, bodies, far, P, both, arms, k, colours, t, seek):
        """Who is a person, who a robot (robots.py)? P, both, arms: everybody once; k: which of them is the nearest.
        -> (kind of everybody in bodies, {guests: people to greet, guest: the nearest of them, maybe: also those he is not sure about,
        only_robot: the nearest is a robot and there is nobody to greet}, colours of the guest, arms of the guest, else of the nearest).
        "persons" and "near" stay as they are: he is as careful with a robot as with a person."""
        new = self.front_t != self._front_judged
        marks = [self._mark(img, p) for p in bodies]
        kinds = self.kinds.judge(t, self.was(t), [(q[0], q[1], ([marks[i]] if i is not None else []) + ([far[j][5]] if j is not None and new else []), q[2] > 0, h)
                                                  for q, h, (i, j) in zip(both, arms, P)])
        if new and far:
            self._front_judged = self.front_t
            of = {far[j][6]: kind == "robot" for kind, (_, j) in zip(kinds, P) if j is not None and kind is not None}
            self.last_front = {"t": self.front_t, "list": [(q[0], q[1], q[2] > 0, of.get(n)) for n, q in enumerate(self.front_people)]}
        who = [kind for kind, (i, _) in zip(kinds, P) if i is not None]
        if not seek:
            return who, dict(guests=[], guest=None, maybe=[], only_robot=False), colours, None
        guests = [n for n, kind in enumerate(kinds) if kind == "person"]
        g = k
        if k is not None and k not in guests:                                 # the nearest one is a robot, or it is not clear yet
            g = min((n for n in guests if both[n][1] is not None), key=lambda n: both[n][1], default=k)
        if g != k:
            i, j = P[g]
            if i is not None:
                from perception import torso_hist
                colours = torso_hist(img, bodies[i]["box"])
            else:
                colours = far[j][3]
        guest = both[g][:2] if g is not None and kinds[g] != "robot" else None        # not clear yet: a greeting that runs goes on, a new one waits ("guests")
        return who, dict(guests=[both[n] for n in guests], guest=guest, maybe=[q for q, kind in zip(both, kinds) if kind != "robot"],
                         only_robot=k is not None and not guests and kinds[k] == "robot"), colours if guest is not None else None, arms[g] if g is not None else None

    def _front_now(self, t):
        """The people of the last front picture as seen from where he stands at time t: he may have turned 15 degrees since."""
        step = step_between(self.was(self.front_t), self.was(t))
        out = []
        for n, q in enumerate(self.front_people):
            at = from_here(q[0], q[1], step, self.cam_x)
            if at is not None:
                out.append(at + tuple(q[2:]) + (n,))
        return out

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
