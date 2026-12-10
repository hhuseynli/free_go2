#!/usr/bin/env python3
"""
Go2 Brain - web paneldən idarə olunan rejimlər:
  MANUAL - robot yalnız pultla idarə olunur (bu proqram heç bir hərəkət əmri göndərmir)
  FREE   - sərbəst gəzinti: təsadüfi istiqamətlərdə gəzir, LiDAR + kamera ilə maneələrdən qaçır
  TRACK  - əlini qaldıran insanı izləyir (dönür, yaxınlaşır, uzaqlaşır), iki əl qaldıranda dayanır

Təhlükəsizlik:
  - pultun stikinə/düyməsinə toxunan kimi -> MANUAL (avtonom rejim dərhal dayanır)
  - brauzer paneli bağlanarsa / şəbəkə qırılarsa (1.5 s) -> MANUAL
  - kamera və ya LiDAR datası köhnəlibsə -> dayanır
  - bütün əmrlər maneə süzgəcindən keçir; geri/yana hərəkət yalnız LiDAR işləyəndə
  - --dry-run: sensorlar işləyir, amma robota heç bir hərəkət əmri GÖNDƏRİLMİR

İşə salma:  python3 app.py --iface eth0 [--dry-run]     ->  http://<jetson-ip>:8080
"""
import os

# librealsense-in OpenMP thread-ləri boşuna fırlanır (Orin Nano-da ~400% CPU). Bir thread kifayətdir.
# Bu, numpy/cv2/pyrealsense2 import olunmazdan ƏVVƏL təyin edilməlidir.
os.environ.setdefault("OMP_NUM_THREADS", "1")

import argparse
import datetime
import json
import math
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np

from announce import Announcer, CommandPlayer, LogPlayer, load_schedule
from nav import Follower, Obstacles, Wanderer, safety_filter
from perception import Camera, HandRaiseTracker, PoseDetector

HERE = os.path.dirname(os.path.abspath(__file__))
SKELETON = [(5, 7), (7, 9), (6, 8), (8, 10), (5, 6), (5, 11), (6, 12), (11, 12),
            (11, 13), (13, 15), (12, 14), (14, 16), (0, 5), (0, 6)]


class App:
    def __init__(self, args):
        self.args = args
        self.lock = threading.Lock()
        self.mode = "MANUAL"
        self.speed = 0.3
        self.heartbeat = 0.0
        self.events = []
        self.status = {}
        self.jpeg = None
        self.jcond = threading.Condition()

        if args.no_robot:
            from fake_robot import FakeRobot
            self.robot = FakeRobot()
        else:
            from robot_io import RobotIO
            self.robot = RobotIO(args.iface)
        self.motion_mode = "?"
        threading.Thread(target=self._poll_motion_mode, daemon=True).start()

        self.cam = Camera(cam_height=args.cam_height, cam_x=args.cam_x)
        self.detector = None
        if os.path.exists(args.model):
            try:
                self.detector = PoseDetector(args.model)
                self.log(f"Poza modeli yükləndi: {os.path.basename(args.model)}")
            except Exception as e:  # noqa: BLE001
                self.log(f"Poza modeli yüklənmədi: {e}")
        else:
            self.log(f"Model tapılmadı: {args.model} - izləmə rejimi işləməyəcək")

        self.tracker = HandRaiseTracker()
        self.wanderer = Wanderer()
        self.follower = Follower(args.follow_dist)
        self.was_moving = False
        self.loop_ms = 0.0

        # scheduled announcements (audio only, never moves the robot); off unless --announce is given
        self.announcer = None
        if args.announce:
            entries = load_schedule(args.announce)
            if args.announce_player == "log":
                player = LogPlayer(self.log)
            else:
                player = CommandPlayer(args.announce_player, args.announce_tts_cmd, log=self.log)
            self.announcer = Announcer(entries, player, grace_min=args.announce_grace_min, log=self.log)
            self.log(f"Announcements: {len(entries)} entries, player {player.name}")

    # ---------------------------------------------------------------- köməkçi
    def log(self, msg):
        line = time.strftime("%H:%M:%S ") + msg
        print(line, flush=True)
        with self.lock:
            self.events = (self.events + [line])[-12:]

    def _poll_motion_mode(self):
        while True:
            self.motion_mode = self.robot.motion_mode()
            time.sleep(5.0)

    def set_mode(self, mode, reason=""):
        with self.lock:
            old = self.mode
            if mode == old:
                return True, ""
            if mode == "TRACK" and self.detector is None:
                return False, "Poza modeli yoxdur"
            self.mode = mode
        if old != "MANUAL":
            self._stop_robot()
        self.tracker.reset()
        self.wanderer = Wanderer()
        self.log(f"Rejim: {old} -> {mode}" + (f" ({reason})" if reason else ""))
        return True, ""

    def _stop_robot(self):
        if not self.args.dry_run:
            self.robot.stop()
        self.was_moving = False

    def _send(self, vx, vy, wz):
        if self.args.dry_run:
            return
        self.robot.move(vx, vy, wz)

    # ---------------------------------------------------------------- əsas dövr
    def run(self):
        period = 1.0 / self.args.rate
        fps, t_prev = 0.0, time.time()
        while True:
            t0 = time.time()
            try:
                self.step(t0, fps)
                self.loop_ms = 0.8 * self.loop_ms + 0.2 * (time.time() - t0) * 1000
            except Exception as e:  # noqa: BLE001
                self.log(f"XƏTA: {e!r} - MANUAL rejiminə keçirəm")
                with self.lock:
                    self.mode = "MANUAL"
                self._stop_robot()
                time.sleep(0.5)
            now = time.time()
            fps = 0.9 * fps + 0.1 / max(now - t_prev, 1e-3)
            t_prev = now
            time.sleep(max(0.0, period - (now - t0)))

    def step(self, now, fps):
        color, depth, t_cam = self.cam.latest()
        if color is None:
            return
        cam_age = now - t_cam
        cam_pts = self.cam.points_ground(depth) if cam_age < 0.5 else None
        lidar = self.robot.lidar_points_base()
        obs = Obstacles(lidar, cam_pts)
        mode = self.mode

        # ---- təhlükəsizlik yoxlamaları ----
        if mode != "MANUAL":
            reason = None
            if self.robot.remote_active():
                reason = "pulta toxunuldu"
            elif now - self.heartbeat > 3.0:
                reason = f"veb panel bağlantısı itdi (son siqnal {now - self.heartbeat:.1f} s əvvəl)"
            elif cam_age > 0.5:
                reason = "kamera datası gəlmir"
            if reason:
                self.set_mode("MANUAL", reason)
                mode = "MANUAL"

        # ---- elanlar (yalnız səs) ----
        if self.announcer is not None:
            # idle = this program sends no motion and nobody is driving with the remote
            idle = mode == "MANUAL" and not self.robot.remote_active()
            self.announcer.tick(datetime.datetime.now(), idle)

        # ---- insan aşkarlama ----
        people, target = [], None
        if self.detector is not None and cam_age < 0.5:
            people = self.detector(color)
            if mode == "TRACK":
                target = self.tracker.update(people, color, now)

        # ---- əmr ----
        cmd, notes, info = (0.0, 0.0, 0.0), [], ""
        if mode == "FREE":
            raw = self.wanderer.step(obs, self.robot.yaw(), self.speed, now, self.robot.velocity())
            cmd, notes = safety_filter(raw, obs)
            info = self.wanderer.msg
        elif mode == "TRACK":
            ang = dist = None
            search = None
            if target is not None:
                cx = (target["box"][0] + target["box"][2]) / 2
                ang = -math.atan2(cx - self.cam.cx, self.cam.fx)
                dist = self.cam.depth_at_box(depth, target["box"])
            elif self.tracker.state == "SEARCH":
                search = 1.0 if self.tracker.last_side < 0 else -1.0
            raw = self.follower.step(ang, dist, self.speed, search)
            cmd, notes = safety_filter(raw, obs)
            info = self.tracker.msg + (f" | {dist:.2f} m" if dist else "")

        if mode != "MANUAL":
            # rejim bu arada dəyişibsə (STOP basılıb) köhnə əmri göndərmirik;
            # set_mode eyni kilidi tutduğu üçün StopMove həmişə son Move-dan sonra gedir
            with self.lock:
                if self.mode == mode:
                    self._send(*cmd)
                    self.was_moving = True

        # ---- status + görüntü ----
        with self.lock:
            self.status = {
                "mode": mode, "speed": self.speed, "fps": round(fps, 1), "loop_ms": round(self.loop_ms),
                "dry_run": self.args.dry_run, "motion_mode": self.motion_mode,
                "battery": getattr(self.robot, "battery", None),
                "remote": self.robot.remote_active(),
                "lidar_pts": obs.n_lidar, "cam_pts": obs.n_cam,
                "lidar_frame": getattr(self.robot, "cloud_frame", ""),
                "cam_pitch": round(self.cam.pitch_deg(), 1), "cam_height": round(self.cam.height, 2),
                "front": round(obs.clear(0.0), 2), "rear": round(obs.clear(math.pi), 2) if obs.seen(math.pi) else None,
                "cmd": [round(c, 2) for c in cmd], "notes": notes, "info": info,
                "people": len(people), "tracker": self.tracker.state if mode == "TRACK" else "",
                "detector": self.detector is not None, "events": list(self.events),
                "announce": self.announcer.status(datetime.datetime.now()) if self.announcer else None,
            }
        self._publish(self._render(color, people, obs, cmd, mode, info))

    # ---------------------------------------------------------------- çəkmə
    def _render(self, color, people, obs, cmd, mode, info):
        img = color.copy()
        for p in people:
            col = (0, 255, 0) if p.get("target") else ((0, 200, 255) if hands_up_flag(p) else (200, 200, 200))
            x1, y1, x2, y2 = [int(v) for v in p["box"]]
            cv2.rectangle(img, (x1, y1), (x2, y2), col, 3 if p.get("target") else 1)
            k = p["kp"]
            for a, b in SKELETON:
                if k[a, 2] > 0.4 and k[b, 2] > 0.4:
                    cv2.line(img, (int(k[a, 0]), int(k[a, 1])), (int(k[b, 0]), int(k[b, 1])), col, 2)
            if p.get("target"):
                txt(img, "HEDEF", (x1, max(20, y1 - 8)), col)
            elif hands_up_flag(p):
                txt(img, "el qalxib", (x1, max(20, y1 - 8)), col)
        txt(img, f"{mode}  {info}"[:70], (10, 25))

        # radar (yuxarıdan baxış), 60 piksel = 1 m
        S, ppm = 480, 60.0
        rad = np.full((S, S, 3), 28, np.uint8)
        c0 = (S // 2, S // 2)
        for m in range(1, 5):
            cv2.circle(rad, c0, int(m * ppm), (60, 60, 60), 1)
        fov = math.radians(43)
        for s in (-1, 1):
            cv2.line(rad, c0, (int(c0[0] - s * math.sin(fov) * 4 * ppm), int(c0[1] - math.cos(fov) * 4 * ppm)),
                     (70, 70, 110), 1)
        if len(obs.xy):
            u = (c0[0] - obs.xy[:, 1] * ppm).astype(int)
            v = (c0[1] - obs.xy[:, 0] * ppm).astype(int)
            ok = (u >= 0) & (u < S) & (v >= 0) & (v < S)
            rad[v[ok], u[ok]] = (60, 60, 255)
        angs = np.radians(np.arange(0, 360, 5)).astype(np.float32)
        clr = obs.clearance(angs) + 0.3
        poly = np.stack([c0[0] - np.sin(angs) * clr * ppm, c0[1] - np.cos(angs) * clr * ppm], 1).astype(np.int32)
        cv2.polylines(rad, [poly], True, (80, 180, 80), 1)
        cv2.rectangle(rad, (c0[0] - 12, c0[1] - 23), (c0[0] + 12, c0[1] + 23), (255, 200, 0), 2)
        vx, vy, wz = cmd
        if abs(vx) + abs(vy) > 0.01:
            tip = (int(c0[0] - vy * 2 * ppm), int(c0[1] - vx * 2 * ppm))
            cv2.arrowedLine(rad, c0, tip, (0, 255, 255), 3, tipLength=0.25)
        if abs(wz) > 0.05:
            cv2.ellipse(rad, c0, (40, 40), -90, 0, -math.degrees(wz) * 60, (255, 0, 255), 2)
        txt(rad, f"LiDAR {obs.n_lidar}  kamera {obs.n_cam} nqt", (10, 25), scale=0.5)
        txt(rad, f"vx {vx:+.2f} vy {vy:+.2f} wz {wz:+.2f}", (10, S - 12), scale=0.5)
        return np.hstack([img, rad])

    def _publish(self, frame):
        ok, buf = cv2.imencode(".jpg", frame, [cv2.IMWRITE_JPEG_QUALITY, 70])
        if ok:
            with self.jcond:
                self.jpeg = buf.tobytes()
                self.jcond.notify_all()

    # ---------------------------------------------------------------- veb API
    def api(self, path, body):
        if path == "/api/heartbeat":
            self.heartbeat = time.time()
        elif path == "/api/mode":
            self.heartbeat = time.time()
            ok, err = self.set_mode(body.get("mode", "MANUAL"), "veb panel")
            if not ok:
                return {"ok": False, "error": err}
        elif path == "/api/speed":
            self.speed = float(min(max(float(body.get("speed", 0.3)), 0.1), self.args.max_speed))
        elif path == "/api/stop":
            self.set_mode("MANUAL", "STOP düyməsi")
            self._stop_robot()
        elif path == "/api/action":
            if self.mode != "MANUAL":
                return {"ok": False, "error": "Əvvəl MANUAL rejiminə keçin"}
            name = body.get("name", "")
            if self.args.dry_run:
                self.log(f"[dry-run] əmr göndərilmədi: {name}")
                return {"ok": False, "error": "DRY-RUN rejimi: robota əmr göndərilmir"}
            code = self.robot.action(name)
            self.log(f"Əmr: {name} -> kod {code}")
            if code != 0:
                return {"ok": False, "error": f"Robot əmri qəbul etmədi (kod {code})"}
        elif path == "/api/announce":
            if self.announcer is None:
                return {"ok": False, "error": "Announcements are off (--announce not set)"}
            if self.mode != "MANUAL":
                return {"ok": False, "error": "Əvvəl MANUAL rejiminə keçin"}
            try:
                i = int(body.get("index", 0))
                self.announcer.entries[i]
            except (ValueError, TypeError, IndexError):
                return {"ok": False, "error": "bad index"}
            if not self.announcer.play_now(i):
                return {"ok": False, "error": "player busy"}
        with self.lock:
            st = dict(self.status)
        st["max_speed"] = self.args.max_speed
        return {"ok": True, "status": st}


def hands_up_flag(p):
    from perception import hands_up
    return hands_up(p["kp"], p["box"]) >= 1


def txt(img, s, pos, color=(255, 255, 255), scale=0.6):
    cv2.putText(img, s, pos, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(img, s, pos, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)


def serve(app, port):
    page = open(os.path.join(HERE, "web_ui.html"), "rb").read()

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _json(self, obj, code=200):
            b = json.dumps(obj).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(b)))
            self.end_headers()
            self.wfile.write(b)

        def do_GET(self):
            if self.path == "/":
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(page)))
                self.end_headers()
                self.wfile.write(page)
            elif self.path == "/stream":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                try:
                    while True:
                        with app.jcond:
                            app.jcond.wait(2.0)
                            j = app.jpeg
                        if j:
                            self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\nContent-Length: "
                                             + str(len(j)).encode() + b"\r\n\r\n" + j + b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    pass
            elif self.path == "/api/status":
                self._json(app.api("/api/status", {}))
            else:
                self.send_error(404)

        def do_POST(self):
            n = int(self.headers.get("Content-Length", 0) or 0)
            try:
                body = json.loads(self.rfile.read(n) or b"{}")
            except ValueError:
                body = {}
            self._json(app.api(self.path, body))

    srv = ThreadingHTTPServer(("0.0.0.0", port), H)
    srv.daemon_threads = True
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    print(f"[WEB] http://<jetson-ip>:{port}", flush=True)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--iface", default="eth0")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--dry-run", action="store_true", help="robota hərəkət əmri göndərmə")
    ap.add_argument("--no-robot", action="store_true", help="robotsuz test (saxta robot)")
    ap.add_argument("--model", default=os.path.join(HERE, "models", "yolov8n-pose.engine"))
    ap.add_argument("--max-speed", type=float, default=0.8, help="m/s, paneldə maksimum")
    ap.add_argument("--follow-dist", type=float, default=1.5, help="izləmədə saxlanılan məsafə, m")
    ap.add_argument("--cam-height", type=float, default=None, help="verilməsə avtomatik ölçülür")
    ap.add_argument("--cam-x", type=float, default=0.30)
    ap.add_argument("--rate", type=float, default=10.0)
    ap.add_argument("--announce", default="", help="announcement schedule JSON (default: off)")
    ap.add_argument("--announce-player", default="log",
                    help='"log" or an audio command, for example "mpg123 -q {file}"')
    ap.add_argument("--announce-tts-cmd", default=None,
                    help='command for text-only entries, for example "espeak-ng {text}"')
    ap.add_argument("--announce-grace-min", type=float, default=10.0,
                    help="how long a busy robot may delay an announcement before it is skipped")
    args = ap.parse_args()

    app = App(args)
    serve(app, args.port)
    app.log("Hazır. Rejim: MANUAL" + (" [DRY-RUN: robot hərəkət etməyəcək]" if args.dry_run else ""))
    try:
        app.run()
    except KeyboardInterrupt:
        pass
    finally:
        if app.mode != "MANUAL" and not args.dry_run:
            app.robot.stop()
        app.cam.stop()


if __name__ == "__main__":
    main()
