#!/usr/bin/env python3
"""
Unitree Go2 EDU + Intel RealSense (Jetson) - vizualizasiya paneli.

Göstərir:
  1. Rəngli görüntü (RGB) + mərkəz məsafəsi + klik etdiyin nöqtənin məsafəsi
  2. Dərinlik xəritəsi (rənglənmiş depth)
  3. Lokal maneə xəritəsi (yuxarıdan baxış / bird's-eye occupancy grid)
  4. Qlobal xəritə (Go2 odometriyası varsa robot hərəkət etdikcə yığılır)
  + FPS, qarşıdakı ən yaxın maneə, (D435i/D455 varsa) IMU məlumatı

İşə salma (Jetson-da):
  python3 realsense_viewer.py                      # ekran (monitor) varsa
  python3 realsense_viewer.py --web --no-gui       # ekransız: brauzerdə http://<jetson-ip>:8080
  python3 realsense_viewer.py --go2-iface eth0     # Go2 odometriyası ilə qlobal xəritə

Düymələr (GUI pəncərəsində):
  q / ESC - çıxış    s - snapshot saxla    r - qlobal xəritəni sıfırla
  sol klik - RGB və ya depth panelində nöqtənin məsafəsini göstər
"""

import argparse
import math
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import pyrealsense2 as rs

PANEL_W, PANEL_H = 640, 480


# ----------------------------------------------------------------------------
# Go2 odometriyası (istəyə bağlı, unitree_sdk2_python lazımdır)
# ----------------------------------------------------------------------------
class Go2Odometry:
    """rt/sportmodestate topic-indən robotun mövqeyini (x, y, yaw) oxuyur."""

    def __init__(self, iface):
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
        from unitree_sdk2py.idl.unitree_go.msg.dds_ import SportModeState_

        self.lock = threading.Lock()
        self.pose = (0.0, 0.0, 0.0)
        self.stamp = 0.0
        ChannelFactoryInitialize(0, iface)
        self.sub = ChannelSubscriber("rt/sportmodestate", SportModeState_)
        self.sub.Init(self._on_msg, 10)

    def _on_msg(self, msg):
        with self.lock:
            self.pose = (float(msg.position[0]), float(msg.position[1]), float(msg.imu_state.rpy[2]))
            self.stamp = time.time()

    def get(self):
        with self.lock:
            fresh = time.time() - self.stamp < 1.0
            return self.pose, fresh


# ----------------------------------------------------------------------------
# Kamera
# ----------------------------------------------------------------------------
class RealSenseCamera:
    def __init__(self, width, height, fps, use_imu):
        self.pipeline = rs.pipeline()
        cfg = rs.config()
        cfg.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)
        cfg.enable_stream(rs.stream.color, width, height, rs.format.bgr8, fps)
        self.profile = self.pipeline.start(cfg)

        dev = self.profile.get_device()
        self.name = dev.get_info(rs.camera_info.name)
        self.serial = dev.get_info(rs.camera_info.serial_number)
        self.depth_scale = dev.first_depth_sensor().get_depth_scale()

        self.align = rs.align(rs.stream.color)
        self.spatial = rs.spatial_filter()
        self.temporal = rs.temporal_filter()
        self.hole_fill = rs.hole_filling_filter()

        intr = self.profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
        self.fx, self.fy, self.cx, self.cy = intr.fx, intr.fy, intr.ppx, intr.ppy

        # IMU ayrıca pipeline-da (D435i, D455). Yoxdursa sakitcə söndürülür.
        self.imu_pipeline = None
        self.imu_lock = threading.Lock()
        self.accel = None
        self.gyro = None
        if use_imu:
            try:
                self.imu_pipeline = rs.pipeline()
                icfg = rs.config()
                icfg.enable_device(self.serial)
                icfg.enable_stream(rs.stream.accel)
                icfg.enable_stream(rs.stream.gyro)
                self.imu_pipeline.start(icfg, self._on_imu)
            except Exception as e:  # noqa: BLE001
                print(f"[IMU] aktiv edilə bilmədi ({e}); IMU-suz davam edirəm.")
                self.imu_pipeline = None

    def _on_imu(self, frame):
        m = frame.as_motion_frame()
        if not m:
            return
        d = m.get_motion_data()
        with self.imu_lock:
            if m.get_profile().stream_type() == rs.stream.accel:
                self.accel = (d.x, d.y, d.z)
            else:
                self.gyro = (d.x, d.y, d.z)

    def imu(self):
        with self.imu_lock:
            return self.accel, self.gyro

    def read(self):
        """(color_bgr, depth_m) qaytarır; depth color-a uyğunlaşdırılıb (aligned)."""
        frames = self.pipeline.wait_for_frames(5000)
        frames = self.align.process(frames)
        depth = frames.get_depth_frame()
        color = frames.get_color_frame()
        if not depth or not color:
            return None, None
        depth = self.spatial.process(depth)
        depth = self.temporal.process(depth)
        depth = self.hole_fill.process(depth)
        depth_m = np.asanyarray(depth.get_data()).astype(np.float32) * self.depth_scale
        color_img = np.asanyarray(color.get_data())
        return color_img, depth_m

    def stop(self):
        self.pipeline.stop()
        if self.imu_pipeline:
            self.imu_pipeline.stop()


# ----------------------------------------------------------------------------
# Nöqtə buludu -> robot koordinatları
# ----------------------------------------------------------------------------
def depth_to_robot_points(depth_m, cam, args, step=4):
    """
    Depth şəklini robot gövdə koordinatlarına çevirir:
      X - irəli, Y - sola, Z - yuxarı (yerdən hündürlük).
    Kamera hündürlüyü (--cam-height) və aşağı əyilmə bucağı (--cam-pitch) nəzərə alınır.
    """
    d = depth_m[::step, ::step]
    h, w = d.shape
    us = (np.arange(w) * step).astype(np.float32)
    vs = (np.arange(h) * step).astype(np.float32)
    u, v = np.meshgrid(us, vs)

    valid = (d > args.min_range) & (d < args.max_range)
    z = d[valid]
    x = (u[valid] - cam.cx) * z / cam.fx  # sağa
    y = (v[valid] - cam.cy) * z / cam.fy  # aşağı

    p = math.radians(args.cam_pitch)
    cp, sp = math.cos(p), math.sin(p)
    X = z * cp - y * sp + args.cam_x
    Y = -x
    Z = args.cam_height - z * sp - y * cp
    return X, Y, Z


def classify(Z, args):
    floor = Z < args.obs_min_h
    obstacle = (Z >= args.obs_min_h) & (Z <= args.obs_max_h)
    return floor, obstacle


# ----------------------------------------------------------------------------
# Lokal xəritə (robotun özünə görə, yuxarıdan baxış)
# ----------------------------------------------------------------------------
def render_local_map(X, Y, Z, args):
    res = args.map_res
    size_m = args.max_range
    cells = int(size_m / res)
    img = np.full((cells, cells * 2, 3), 40, np.uint8)  # irəli: yuxarı, robot: aşağı mərkəz

    floor, obst = classify(Z, args)

    def to_px(Xs, Ys):
        r = (cells - 1 - (Xs / res)).astype(np.int32)
        c = (cells - (Ys / res)).astype(np.int32)
        ok = (r >= 0) & (r < cells) & (c >= 0) & (c < cells * 2)
        return r[ok], c[ok]

    r, c = to_px(X[floor], Y[floor])
    img[r, c] = (70, 140, 70)  # boş döşəmə - yaşıl
    r, c = to_px(X[obst], Y[obst])
    img[r, c] = (60, 60, 255)  # maneə - qırmızı

    img = cv2.resize(img, (PANEL_W, int(PANEL_W / 2)), interpolation=cv2.INTER_NEAREST)
    out = np.full((PANEL_H, PANEL_W, 3), 25, np.uint8)
    oy = PANEL_H - img.shape[0] - 10
    out[oy:oy + img.shape[0]] = img

    # metr dairələri
    ppm = PANEL_W / (2 * size_m)
    origin = (PANEL_W // 2, oy + img.shape[0])
    for m in range(1, int(size_m) + 1):
        cv2.ellipse(out, origin, (int(m * ppm), int(m * ppm)), 0, 180, 360, (90, 90, 90), 1)
        cv2.putText(out, f"{m}m", (origin[0] + 3, origin[1] - int(m * ppm) + 12),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.4, (150, 150, 150), 1)
    # robot
    cv2.rectangle(out, (origin[0] - 8, origin[1] - 14), (origin[0] + 8, origin[1]), (255, 200, 0), -1)
    return out


# ----------------------------------------------------------------------------
# Qlobal xəritə (odometriya ilə yığılır)
# ----------------------------------------------------------------------------
class GlobalMap:
    def __init__(self, size_m=20.0, res=0.05):
        self.res = res
        self.n = int(size_m / res)
        self.reset()

    def reset(self):
        self.score = np.zeros((self.n, self.n), np.float32)  # + maneə, - boş
        self.trail = []

    def _idx(self, gx, gy):
        c = (gx / self.res + self.n / 2).astype(np.int32)
        r = (self.n / 2 - gy / self.res).astype(np.int32)
        ok = (r >= 0) & (r < self.n) & (c >= 0) & (c < self.n)
        return r[ok], c[ok]

    def update(self, X, Y, Z, pose, args):
        px, py, yaw = pose
        cy, sy = math.cos(yaw), math.sin(yaw)
        gx = px + X * cy - Y * sy
        gy = py + X * sy + Y * cy
        floor, obst = classify(Z, args)

        r, c = self._idx(gx[floor], gy[floor])
        np.subtract.at(self.score, (r, c), 0.3)
        r, c = self._idx(gx[obst], gy[obst])
        np.add.at(self.score, (r, c), 1.0)
        np.clip(self.score, -10, 10, out=self.score)

        if not self.trail or math.hypot(px - self.trail[-1][0], py - self.trail[-1][1]) > 0.05:
            self.trail.append((px, py))

    def render(self, pose):
        img = np.full((self.n, self.n, 3), 40, np.uint8)
        img[self.score < -1] = (200, 200, 200)  # boş
        img[self.score > 3] = (30, 30, 220)      # maneə

        # robot ətrafında 8x6 m pəncərə kəsirik ki, detallar görünsün
        x0, y0, yaw = pose if pose is not None else (0.0, 0.0, 0.0)
        cx = int(x0 / self.res + self.n / 2)
        cy = int(self.n / 2 - y0 / self.res)
        half_w, half_h = int(4.0 / self.res), int(3.0 / self.res)
        pad = np.full((self.n + 2 * half_h, self.n + 2 * half_w, 3), 40, np.uint8)
        pad[half_h:half_h + self.n, half_w:half_w + self.n] = img
        crop = pad[cy:cy + 2 * half_h, cx:cx + 2 * half_w]
        out = cv2.resize(crop, (PANEL_W, PANEL_H), interpolation=cv2.INTER_NEAREST)

        # izi və robotu böyüdülmüş panel üzərində çəkirik (kəskin görünsün)
        ppm = PANEL_W / (2 * half_w * self.res)  # piksel / metr

        def px_of(x, y):
            return (int(PANEL_W / 2 + (x - x0) * ppm), int(PANEL_H / 2 - (y - y0) * ppm))

        for i in range(1, len(self.trail)):
            cv2.line(out, px_of(*self.trail[i - 1]), px_of(*self.trail[i]), (255, 200, 0), 2)
        p0 = px_of(x0, y0)
        p1 = px_of(x0 + 0.5 * math.cos(yaw), y0 + 0.5 * math.sin(yaw))
        cv2.circle(out, p0, 7, (0, 255, 255), -1)
        cv2.arrowedLine(out, p0, p1, (0, 255, 255), 2, tipLength=0.3)
        return out


# ----------------------------------------------------------------------------
# Brauzer üçün MJPEG server (ekransız Jetson üçün)
# ----------------------------------------------------------------------------
class MjpegServer:
    def __init__(self, port):
        self.jpeg = None
        self.cond = threading.Condition()
        server = self

        class Handler(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_GET(self):
                if self.path == "/":
                    body = (b"<html><head><title>Go2 RealSense</title></head>"
                            b"<body style='margin:0;background:#111'>"
                            b"<img src='/stream' style='width:100%;max-width:1280px;display:block;margin:auto'>"
                            b"</body></html>")
                    self.send_response(200)
                    self.send_header("Content-Type", "text/html")
                    self.send_header("Content-Length", str(len(body)))
                    self.end_headers()
                    self.wfile.write(body)
                    return
                if self.path != "/stream":
                    self.send_error(404)
                    return
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=frame")
                self.end_headers()
                try:
                    while True:
                        with server.cond:
                            server.cond.wait(timeout=2.0)
                            jpg = server.jpeg
                        if jpg is None:
                            continue
                        self.wfile.write(b"--frame\r\nContent-Type: image/jpeg\r\n")
                        self.wfile.write(f"Content-Length: {len(jpg)}\r\n\r\n".encode())
                        self.wfile.write(jpg + b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    pass

        self.httpd = ThreadingHTTPServer(("0.0.0.0", port), Handler)
        self.httpd.daemon_threads = True
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        print(f"[WEB] Brauzerdə aç: http://<jetson-ip>:{port}")

    def publish(self, frame_bgr):
        ok, buf = cv2.imencode(".jpg", frame_bgr, [cv2.IMWRITE_JPEG_QUALITY, 75])
        if ok:
            with self.cond:
                self.jpeg = buf.tobytes()
                self.cond.notify_all()


# ----------------------------------------------------------------------------
# Köməkçilər
# ----------------------------------------------------------------------------
def label(img, text, pos=(10, 25), scale=0.6, color=(255, 255, 255)):
    cv2.putText(img, text, pos, cv2.FONT_HERSHEY_SIMPLEX, scale, (0, 0, 0), 3, cv2.LINE_AA)
    cv2.putText(img, text, pos, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)


def colorize_depth(depth_m, max_range):
    d8 = np.clip(depth_m / max_range * 255.0, 0, 255).astype(np.uint8)
    col = cv2.applyColorMap(255 - d8, cv2.COLORMAP_JET)  # yaxın = qırmızı
    col[depth_m <= 0] = 0
    return col


def median_depth(depth_m, u, v, r=3):
    patch = depth_m[max(0, v - r):v + r + 1, max(0, u - r):u + r + 1]
    vals = patch[patch > 0]
    return float(np.median(vals)) if vals.size else 0.0


def nearest_front_obstacle(X, Y, Z, args, half_width=0.25):
    _, obst = classify(Z, args)
    sel = obst & (np.abs(Y) < half_width) & (X > 0)
    return float(X[sel].min()) if np.any(sel) else None


# ----------------------------------------------------------------------------
# Əsas dövr
# ----------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description="Go2 + RealSense vizualizasiya")
    ap.add_argument("--width", type=int, default=640)
    ap.add_argument("--height", type=int, default=480)
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--no-gui", action="store_true", help="OpenCV pəncərəsi açma")
    ap.add_argument("--web", action="store_true", help="MJPEG web server işə sal")
    ap.add_argument("--port", type=int, default=8080)
    ap.add_argument("--imu", action="store_true", help="IMU (D435i/D455) göstər")
    ap.add_argument("--go2-iface", default=None, help="Go2 DDS şəbəkə interfeysi (məs. eth0)")
    ap.add_argument("--cam-height", type=float, default=0.30, help="kameranın yerdən hündürlüyü, m")
    ap.add_argument("--cam-pitch", type=float, default=0.0, help="kameranın aşağı əyilməsi, dərəcə")
    ap.add_argument("--cam-x", type=float, default=0.30, help="kameranın gövdə mərkəzindən irəli məsafəsi, m")
    ap.add_argument("--min-range", type=float, default=0.15)
    ap.add_argument("--max-range", type=float, default=4.0)
    ap.add_argument("--obs-min-h", type=float, default=0.08, help="bundan alçaq = döşəmə, m")
    ap.add_argument("--obs-max-h", type=float, default=0.80, help="bundan hündür = nəzərə alınmır, m")
    ap.add_argument("--map-res", type=float, default=0.05, help="xəritə hüceyrəsi, m")
    ap.add_argument("--save-dir", default="snapshots")
    args = ap.parse_args()

    if args.no_gui and not args.web:
        print("Xəbərdarlıq: --no-gui verildi, amma --web yoxdur; heç nə görünməyəcək. --web əlavə edirəm.")
        args.web = True

    cam = RealSenseCamera(args.width, args.height, args.fps, args.imu)
    print(f"[CAM] {cam.name} (S/N {cam.serial}), depth_scale={cam.depth_scale:.5f}")

    odom = None
    if args.go2_iface:
        try:
            odom = Go2Odometry(args.go2_iface)
            print(f"[GO2] odometriya {args.go2_iface} üzərindən dinlənilir")
        except Exception as e:  # noqa: BLE001
            print(f"[GO2] qoşula bilmədi ({e}); qlobal xəritə odometriyasız (yerində) qurulacaq.")

    gmap = GlobalMap(size_m=20.0, res=args.map_res)
    web = MjpegServer(args.port) if args.web else None

    click = {"pt": None}  # (panel, u, v)
    win = "Go2 RealSense"
    if not args.no_gui:
        cv2.namedWindow(win, cv2.WINDOW_NORMAL)

        def on_mouse(event, x, y, flags, _):
            if event == cv2.EVENT_LBUTTONDOWN and y < PANEL_H and x < 2 * PANEL_W:
                # RGB (sol) və depth (sağ) panelləri eyni piksellərə uyğundur (aligned)
                u = int((x % PANEL_W) * args.width / PANEL_W)
                v = int(y * args.height / PANEL_H)
                click["pt"] = (u, v)

        cv2.setMouseCallback(win, on_mouse)

    os.makedirs(args.save_dir, exist_ok=True)
    t_prev, fps = time.time(), 0.0

    try:
        while True:
            color, depth_m = cam.read()
            if color is None:
                continue

            now = time.time()
            fps = 0.9 * fps + 0.1 / max(now - t_prev, 1e-6)
            t_prev = now

            X, Y, Z = depth_to_robot_points(depth_m, cam, args)

            pose, fresh = (odom.get() if odom else ((0.0, 0.0, 0.0), False))
            if odom is None or fresh:
                gmap.update(X, Y, Z, pose, args)

            # --- Panel 1: RGB ---
            rgb = color.copy()
            h, w = depth_m.shape
            cu, cv_ = w // 2, h // 2
            dc = median_depth(depth_m, cu, cv_)
            cv2.drawMarker(rgb, (cu, cv_), (0, 255, 0), cv2.MARKER_CROSS, 20, 2)
            label(rgb, f"merkez: {dc:.2f} m", (cu + 12, cv_ - 10), 0.55, (0, 255, 0))
            if click["pt"]:
                u, v = click["pt"]
                dp = median_depth(depth_m, u, v)
                cv2.circle(rgb, (u, v), 6, (0, 255, 255), 2)
                label(rgb, f"{dp:.2f} m", (u + 10, v + 5), 0.55, (0, 255, 255))
            rgb = cv2.resize(rgb, (PANEL_W, PANEL_H))
            label(rgb, f"RGB  |  {cam.name}  |  {fps:.1f} FPS")

            # --- Panel 2: Depth ---
            dimg = cv2.resize(colorize_depth(depth_m, args.max_range), (PANEL_W, PANEL_H))
            label(dimg, f"Derinlik (0 - {args.max_range:.0f} m, qirmizi = yaxin)")
            valid = depth_m[depth_m > 0]
            if valid.size:
                label(dimg, f"min {valid.min():.2f} m   orta {np.median(valid):.2f} m",
                      (10, PANEL_H - 15), 0.5)

            # --- Panel 3: Lokal xəritə ---
            lmap = render_local_map(X, Y, Z, args)
            near = nearest_front_obstacle(X, Y, Z, args)
            label(lmap, "Lokal xerite (yuxaridan)  yasil=bos  qirmizi=manee")
            if near is not None:
                col = (0, 0, 255) if near < 0.6 else (0, 200, 255) if near < 1.2 else (0, 255, 0)
                label(lmap, f"Qarsida en yaxin manee: {near:.2f} m", (10, 50), 0.6, col)
            else:
                label(lmap, "Qarsida manee yoxdur", (10, 50), 0.6, (0, 255, 0))
            if args.imu:
                acc, gyr = cam.imu()
                if acc:
                    label(lmap, f"accel {acc[0]:+.2f} {acc[1]:+.2f} {acc[2]:+.2f}", (10, 75), 0.45)
                if gyr:
                    label(lmap, f"gyro  {gyr[0]:+.2f} {gyr[1]:+.2f} {gyr[2]:+.2f}", (10, 95), 0.45)

            # --- Panel 4: Qlobal xəritə ---
            gimg = gmap.render(pose)
            if odom is None:
                status = "odometriya YOX (yalniz yerinde)"
            else:
                status = f"x={pose[0]:.2f} y={pose[1]:.2f} yaw={math.degrees(pose[2]):.0f}"
                if not fresh:
                    status += " [GO2 data gelmir]"
            label(gimg, "Qlobal xerite (8x6 m pencere)")
            label(gimg, status, (10, 50), 0.5)

            dash = np.vstack([np.hstack([rgb, dimg]), np.hstack([lmap, gimg])])

            if web:
                web.publish(dash)

            if not args.no_gui:
                cv2.imshow(win, dash)
                key = cv2.waitKey(1) & 0xFF
                if key in (ord("q"), 27):
                    break
                if key == ord("r"):
                    gmap.reset()
                    print("[MAP] qlobal xəritə sıfırlandı")
                if key == ord("s"):
                    ts = time.strftime("%Y%m%d_%H%M%S")
                    cv2.imwrite(os.path.join(args.save_dir, f"{ts}_color.png"), color)
                    cv2.imwrite(os.path.join(args.save_dir, f"{ts}_depth_mm.png"),
                                (depth_m * 1000).astype(np.uint16))
                    cv2.imwrite(os.path.join(args.save_dir, f"{ts}_dashboard.png"), dash)
                    print(f"[SAVE] {args.save_dir}/{ts}_*")
    except KeyboardInterrupt:
        pass
    finally:
        cam.stop()
        if not args.no_gui:
            cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
