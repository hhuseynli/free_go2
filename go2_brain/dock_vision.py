#!/usr/bin/env python3
"""
Docking vision: Go2 front camera (VideoClient, JPEG 1920x1080) + AprilTag tag36h11. Never moves the robot.

Tag: tag36h11 ID 0, black square 100 mm, in the upper window of the frame on the wall behind the pad.
Detector: the official AprilTag C library, built for the unitree user (~/src/apriltag, python module
in ~/.local/lib/python3.8/site-packages):
    git clone https://github.com/AprilRobotics/apriltag.git ~/src/apriltag && cd ~/src/apriltag
    cmake -B build -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX=$HOME/.local -DBUILD_SHARED_LIBS=OFF \
      -DBUILD_EXAMPLES=OFF -DCMAKE_POSITION_INDEPENDENT_CODE=ON -DPython3_EXECUTABLE=/usr/bin/python3 \
      -DPython3_NumPy_INCLUDE_DIR=/usr/lib/python3/dist-packages/numpy/core/include \
      -DPython3_SOABI=cpython-38-aarch64-linux-gnu
    cmake --build build -j4 && cmake --install build

Per detection (image pixels, x right, y down):
    cx, cy     tag centre;  off_x = (cx - W/2) / (W/2)  (-1 left edge .. +1 right edge)
    side       mean side length, px (grows as the robot gets closer)
    skew       left edge / right edge length; > 1: the tag's left side is nearer (robot is off to the left of
               the tag's normal), 1.0 = square on
    roll       tilt of the top edge, degrees
    dist_m, bearing_deg: ROUGH, from an uncalibrated focal length guess (FOCAL_PX); teach-and-repeat
               compares against the taught view instead, so these are only for people reading logs.

CLI:
    python3 dock_vision.py --once [--out PATH]     # one frame, annotated JPEG saved
    python3 dock_vision.py --watch 10               # print detections for 10 s, rate and timings
    python3 dock_vision.py --serve 8081             # live annotated stream: http://<jetson>:8081/
Needs LD_LIBRARY_PATH=$HOME/cyclonedds_ws/install/cyclonedds/lib (as run_wander.sh sets).
"""
import argparse
import math
import os
import time

import cv2
import numpy as np

TAG_FAMILY = "tag36h11"
TAG_ID = 0
TAG_SIZE_M = 0.100          # black square
FOCAL_PX = 1100.0           # scale of every "distance to the tag" (the 40 cm stop was tuned with it): not for angles
# The real lens, measured 2026-12-22 from the straight edges in dock_teach_cam.jpg and the LiDAR distance to the wall.
# Without the distortion the tag read ~4 deg and ~6 cm wrong on the pad (LiDAR +2.7 deg, tag -1.1; corrected +3.7).
LENS_F, LENS_K1 = 1178.7, -0.281


def lens(w, h):
    f = LENS_F * w / 1920.0
    return (np.array([[f, 0, w / 2.0], [0, f, h / 2.0], [0, 0, 1]], np.float64),
            np.array([LENS_K1, 0, 0, 0, 0], np.float64))


def to_pixel(x, y, w, h):
    """Where the lens puts a direction (x right, y down, at 1 m ahead). For simulations."""
    f, k = LENS_F * w / 1920.0, 1.0 + LENS_K1 * (x * x + y * y)
    return w / 2.0 + f * k * x, h / 2.0 + f * k * y


def bearing(tag):
    """Direction of the tag from the camera axis, rad, + = left."""
    w, h = tag["img"]
    f = LENS_F * w / 1920.0
    y = (sum(c[1] for c in tag["corners"]) / 4.0 - h / 2.0) / f if tag.get("corners") is not None else 0.0
    xd = (tag["cx"] - w / 2.0) / f
    x, y0 = xd, y
    for _ in range(5):                          # undo the barrel distortion
        k = 1.0 + LENS_K1 * (x * x + y * y)
        x, y = xd / k, y0 / k
    return -math.atan(x)


class FrontCamera:
    """Go2 head camera via the video service. grab() -> BGR image or None."""

    # A frame takes ~10 ms, but about 1 request in 150 is never answered: ask again soon, do not wait 3 s for it.
    def __init__(self, timeout=0.25):
        from unitree_sdk2py.go2.video.video_client import VideoClient
        self.c = VideoClient()
        self.c.SetTimeout(timeout)
        self.c.Init()

    def grab(self):
        code, data = self.c.GetImageSample()
        if code != 0 or not data:
            return None
        return cv2.imdecode(np.frombuffer(bytes(data), np.uint8), cv2.IMREAD_COLOR)


class TagFinder:
    def __init__(self, tag_id=TAG_ID, decimate=2.0, threads=2):
        import apriltag
        self.det = apriltag.apriltag(TAG_FAMILY, threads=threads, decimate=decimate)
        self.tag_id = tag_id

    def find(self, bgr):
        """The dock tag in a BGR image -> dict or None."""
        gray = cv2.cvtColor(bgr, cv2.COLOR_BGR2GRAY)
        h, w = gray.shape
        best = None
        for d in self.det.detect(gray):
            # 1 corrected bit is safe (tag36h11 codes differ in >= 11 bits) and needed: a light
            # reflection on one black cell was seen to flip it at the docked spot
            if d["id"] != self.tag_id or d["hamming"] > 1:
                continue
            if best is None or d["margin"] > best["margin"]:
                best = d
        if best is None:
            return None
        lb, rb, rt, lt = [np.asarray(p, np.float64) for p in best["lb-rb-rt-lt"]]
        left, right = np.linalg.norm(lt - lb), np.linalg.norm(rt - rb)
        top, bottom = np.linalg.norm(rt - lt), np.linalg.norm(rb - lb)
        side = (left + right + top + bottom) / 4.0
        cx, cy = (float(v) for v in best["center"])
        return {
            "cx": round(cx, 1), "cy": round(cy, 1),
            "off_x": round((cx - w / 2) / (w / 2), 3),
            "side": round(side, 1),
            "skew": round(left / right, 3) if right > 0 else None,
            "roll": round(math.degrees(math.atan2(rt[1] - lt[1], rt[0] - lt[0])), 1),
            "dist_m": round(FOCAL_PX * TAG_SIZE_M / side, 2) if side > 0 else None,
            "bearing_deg": round(-math.degrees(math.atan2(cx - w / 2, FOCAL_PX)), 1),   # + = tag to the left
            "margin": round(float(best["margin"]), 1),
            "corners": [[round(float(x), 1) for x in p] for p in (lb, rb, rt, lt)],
            "img": [w, h],
        }


def annotate(bgr, t, extra=""):
    img = bgr.copy()
    h, w = img.shape[:2]
    cv2.line(img, (w // 2, 0), (w // 2, h), (255, 255, 0), 2)
    if t is None:
        cv2.putText(img, "NO TAG  " + extra, (30, 60), cv2.FONT_HERSHEY_SIMPLEX, 1.6, (0, 0, 255), 4)
        return img
    pts = np.array(t["corners"], np.int32)
    cv2.polylines(img, [pts], True, (0, 255, 0), 4)
    cv2.circle(img, (int(t["cx"]), int(t["cy"])), 8, (0, 0, 255), -1)
    txt = "side %.0fpx  off_x %+.2f  skew %.2f  roll %+.1f  ~%.2fm  %s" % (
        t["side"], t["off_x"], t["skew"], t["roll"], t["dist_m"], extra)
    cv2.putText(img, txt, (30, 60), cv2.FONT_HERSHEY_SIMPLEX, 1.4, (0, 0, 0), 8)
    cv2.putText(img, txt, (30, 60), cv2.FONT_HERSHEY_SIMPLEX, 1.4, (0, 255, 0), 3)
    return img


PAGE = b"""<!doctype html><html><head><meta charset="utf-8"><title>Dock tag</title>
<style>body{background:#111;color:#ddd;font:16px monospace;margin:12px}img{max-width:100%;border:1px solid #444}
#t{margin:8px 0;white-space:pre}</style></head><body>
<div id="t">...</div><img src="/stream">
<script>
async function poll(){try{const r=await fetch('/tag');const j=await r.json();const t=j.tag;
document.getElementById('t').textContent=(t?('side '+t.side+' px   off_x '+t.off_x+'   skew '+t.skew+'   roll '+t.roll+
'   ~'+t.dist_m+' m   bearing '+t.bearing_deg+'   margin '+t.margin):'NO TAG')+'\\n'+j.hz+' Hz   seen '+j.seen_pct+'% of last 30 frames';}catch(e){}}
setInterval(poll,300);poll();
</script></body></html>"""


def serve(cam, finder, port, width=960):
    """Live annotated stream: http://<jetson>:port/ (MJPEG at /stream, last detection as JSON at /tag)."""
    import json
    import threading
    from collections import deque
    from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

    lock, cond = threading.Lock(), threading.Condition()
    st = {"jpg": None, "tag": None, "hz": 0.0, "seen_pct": 0, "n": 0}

    def loop():
        hist, times = deque(maxlen=30), deque(maxlen=30)
        while True:
            img = cam.grab()
            if img is None:
                time.sleep(0.2)
                continue
            t = finder.find(img)
            hist.append(t is not None)
            times.append(time.time())
            out = annotate(img, t)
            out = cv2.resize(out, (width, int(out.shape[0] * width / out.shape[1])), interpolation=cv2.INTER_AREA)
            ok, buf = cv2.imencode(".jpg", out, [cv2.IMWRITE_JPEG_QUALITY, 75])
            hz = (len(times) - 1) / (times[-1] - times[0]) if len(times) > 1 and times[-1] > times[0] else 0.0
            with cond:
                st.update(jpg=buf.tobytes() if ok else st["jpg"], tag=t, hz=round(hz, 1),
                          seen_pct=round(100 * sum(hist) / len(hist)), n=st["n"] + 1)
                cond.notify_all()

    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def do_GET(self):
            if self.path == "/":
                self._send(PAGE, "text/html; charset=utf-8")
            elif self.path == "/tag":
                with lock:
                    d = {k: st[k] for k in ("tag", "hz", "seen_pct")}
                self._send(json.dumps(d).encode(), "application/json")
            elif self.path == "/stream":
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f")
                self.end_headers()
                last = -1
                try:
                    while True:
                        with cond:
                            cond.wait_for(lambda: st["n"] != last, timeout=2.0)
                            last, jpg = st["n"], st["jpg"]
                        if jpg is None:
                            continue
                        self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(jpg))
                        self.wfile.write(jpg + b"\r\n")
                except (BrokenPipeError, ConnectionResetError):
                    pass
            else:
                self.send_error(404)

        def _send(self, body, ctype):
            self.send_response(200)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.end_headers()
            self.wfile.write(body)

    threading.Thread(target=loop, daemon=True).start()
    srv = ThreadingHTTPServer(("0.0.0.0", port), H)
    srv.daemon_threads = True
    print("serving on port %d" % port, flush=True)
    srv.serve_forever()


def main(argv=None):
    ap = argparse.ArgumentParser(description="Dock tag detection on the Go2 front camera (no robot motion)")
    ap.add_argument("--iface", default="eth0")
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--once", action="store_true")
    g.add_argument("--watch", type=float, metavar="SEC")
    g.add_argument("--serve", type=int, metavar="PORT", help="live annotated stream on a web page")
    ap.add_argument("--out", default=os.path.expanduser("~/free_go2/go2_brain/logs/dock_vision.jpg"))
    ap.add_argument("--decimate", type=float, default=2.0)
    a = ap.parse_args(argv)

    from unitree_sdk2py.core.channel import ChannelFactoryInitialize
    ChannelFactoryInitialize(0, a.iface)
    cam, finder = FrontCamera(), TagFinder(decimate=a.decimate)
    if a.serve:
        serve(cam, finder, a.serve)
        return 0

    if a.once:
        t0 = time.time()
        img = cam.grab()
        t1 = time.time()
        if img is None:
            print("no camera frame")
            return 1
        t = finder.find(img)
        t2 = time.time()
        print("grab %.0f ms, detect %.0f ms, image %s" % ((t1 - t0) * 1e3, (t2 - t1) * 1e3, img.shape[1::-1]))
        print("tag:", t)
        os.makedirs(os.path.dirname(a.out), exist_ok=True)
        cv2.imwrite(a.out, annotate(img, t), [cv2.IMWRITE_JPEG_QUALITY, 85])
        print("saved", a.out)
        return 0

    t_end, n, hits, tg, td = time.time() + a.watch, 0, 0, 0.0, 0.0
    while time.time() < t_end:
        t0 = time.time()
        img = cam.grab()
        t1 = time.time()
        if img is None:
            print("no frame")
            continue
        t = finder.find(img)
        t2 = time.time()
        n, tg, td = n + 1, tg + t1 - t0, td + t2 - t1
        if t is not None:
            hits += 1
            print("%s side %6.1f  off_x %+.3f  skew %.3f  roll %+5.1f  ~%.2f m  bearing %+5.1f  margin %.0f"
                  % (time.strftime("%T"), t["side"], t["off_x"], t["skew"], t["roll"], t["dist_m"],
                     t["bearing_deg"], t["margin"]), flush=True)
        else:
            print(time.strftime("%T"), "no tag", flush=True)
    if n:
        print("frames %d, tag in %d (%.0f%%), %.1f Hz, grab %.0f ms, detect %.0f ms"
              % (n, hits, 100.0 * hits / n, n / a.watch, tg / n * 1e3, td / n * 1e3))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
