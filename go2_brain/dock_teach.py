#!/usr/bin/env python3
"""
Docking teach step (read only, never moves the robot): with the robot standing on the exact spot where
lying down gives a charge, record what docking must repeat:
  - the dock tag on the front camera (dock_vision.TagFinder): centre, off_x, side, corners  (median of N frames)
  - the wall in front from the L1 LiDAR: perpendicular distance and yaw against it (RANSAC line fit)
  - body height, IMU roll/pitch, battery, charging state
Saves dock_teach.json (site specific, not in git) plus dock_teach_cam.jpg and dock_teach_lidar.png to check.

    python3 dock_teach.py [--secs 5] [--out DIR]
Needs LD_LIBRARY_PATH=$HOME/cyclonedds_ws/install/cyclonedds/lib (as run_wander.sh sets).
"""
import argparse
import json
import math
import os
import time

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))

# wall search box in the body frame (x forward, y left, z up from the body centre; floor is at about -0.3)
WALL_X = (0.15, 4.0)
WALL_Y = 0.6
WALL_Z = (-0.15, 0.8)


def fit_wall(pts, thresh=0.02, iters=300, seed=0, max_yaw=None):
    """Line a*x + b*y = d through the points of the wall in front (body frame, metres).
    Returns dict(dist, yaw_deg, n, inliers, rms) or None. dist: from the body centre to the wall along its
    normal. yaw_deg: angle of the wall normal (robot -> wall) against the robot's forward axis; + = the nearest
    wall point is to the left of straight ahead, i.e. the robot is turned RIGHT of square.
    max_yaw (deg): only lines roughly in front count, so a long side wall cannot win."""
    if pts is None or len(pts) == 0:
        return None
    p = pts[(pts[:, 0] > WALL_X[0]) & (pts[:, 0] < WALL_X[1]) & (np.abs(pts[:, 1]) < WALL_Y)
            & (pts[:, 2] > WALL_Z[0]) & (pts[:, 2] < WALL_Z[1])][:, :2].astype(np.float64)
    if len(p) < 30:
        return None
    rng = np.random.default_rng(seed)
    if len(p) > 5000:                   # several stacked clouds of a still robot: thin out
        p = p[rng.choice(len(p), 5000, replace=False)]
    best = None
    for _ in range(iters):
        i, j = rng.choice(len(p), 2, replace=False)
        v = p[j] - p[i]
        n = np.hypot(*v)
        if n < 0.1:
            continue
        nrm = np.array([-v[1], v[0]]) / n
        if max_yaw is not None and abs(nrm[0]) < math.cos(math.radians(max_yaw)):
            continue
        inl = np.abs((p - p[i]) @ nrm) < thresh
        if best is None or inl.sum() > best.sum():
            best = inl
    if best is None or best.sum() < 30:
        return None
    q = p[best]
    c = q.mean(0)
    _, _, vt = np.linalg.svd(q - c, full_matrices=False)
    nrm = vt[1]                         # normal = direction of least spread
    if nrm @ c < 0:
        nrm = -nrm                      # point from the robot towards the wall
    rms = float(np.sqrt(np.mean(((q - c) @ nrm) ** 2)))
    return {"dist": round(float(nrm @ c), 4), "yaw_deg": round(math.degrees(math.atan2(nrm[1], nrm[0])), 2),
            "n": int(len(p)), "inliers": int(best.sum()), "rms": round(rms, 4),
            "normal": [round(float(x), 4) for x in nrm], "_pts": p, "_inl": best}


def lidar_png(path, wall, size=600, scale=200.0):
    """Top-down view, robot at the bottom centre looking up; 1 px = 1/scale m."""
    img = np.full((size, size, 3), 255, np.uint8)
    ox, oy = size // 2, size - 40

    def px(x, y):
        return int(ox - y * scale), int(oy - x * scale)
    for k in range(1, 3):
        cv2.circle(img, (ox, oy), int(k * scale), (220, 220, 220), 1)
    if wall is not None:
        for (x, y), inl in zip(wall["_pts"], wall["_inl"]):
            cv2.circle(img, px(x, y), 1, (0, 160, 0) if inl else (160, 160, 160), -1)
        n = np.array(wall["normal"])
        c = n * wall["dist"]
        t = np.array([-n[1], n[0]])
        cv2.line(img, px(*(c - t)), px(*(c + t)), (0, 0, 255), 1)
        cv2.putText(img, "wall %.3f m  yaw %+.1f deg  rms %.1f mm" % (wall["dist"], wall["yaw_deg"], wall["rms"] * 1e3),
                    (10, 25), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2)
    cv2.rectangle(img, px(0.35, 0.15), px(-0.35, -0.15), (255, 0, 0), 2)     # body, ~0.7 x 0.3 m
    cv2.arrowedLine(img, (ox, oy), px(0.5, 0), (255, 0, 0), 2)
    cv2.imwrite(path, img)


def main(argv=None):
    ap = argparse.ArgumentParser(description="Record the docked view (no robot motion)")
    ap.add_argument("--iface", default="eth0")
    ap.add_argument("--secs", type=float, default=5.0)
    ap.add_argument("--out", default=HERE)
    a = ap.parse_args(argv)

    from robot_io import RobotIO
    from dock_vision import FrontCamera, TagFinder, annotate
    robot = RobotIO(a.iface)
    cam, finder = FrontCamera(), TagFinder()
    time.sleep(1.5)

    tags, clouds, frame, last_tag, n_img = [], [], None, None, 0
    t_end = time.time() + a.secs
    while time.time() < t_end:
        img = cam.grab()
        if img is not None:
            n_img += 1
            t = finder.find(img)
            frame, last_tag = img, t
            if t is not None:
                tags.append(t)
        pts = robot.lidar_points_base(latest_only=True)
        if pts is not None:
            clouds.append(pts)
    pts = np.concatenate(clouds) if clouds else None
    wall = fit_wall(pts)

    st = robot.state
    rec = {
        "time": time.strftime("%Y-%m-%d %H:%M:%S"),
        "frames": n_img, "tag_seen": len(tags),
        "tag": None, "wall": None,
        "body_height": round(float(st.body_height), 3) if st is not None else None,
        "rpy_deg": [round(math.degrees(v), 2) for v in st.imu_state.rpy] if st is not None else None,
        "sport_mode": int(st.mode) if st is not None else None,
        "battery": robot.battery, "battery_ma": robot.battery_ma, "charging": robot.charging(),
    }
    if tags:
        keys = ("cx", "cy", "off_x", "side", "skew", "roll", "dist_m", "bearing_deg")
        rec["tag"] = {k: round(float(np.median([t[k] for t in tags])), 4) for k in keys}
        rec["tag"]["spread_px"] = round(float(np.ptp([t["cx"] for t in tags])), 2)
        rec["tag"]["corners"] = np.median(np.array([t["corners"] for t in tags]), 0).round(1).tolist()
        rec["tag"]["img"] = tags[0]["img"]
    if wall is not None:
        rec["wall"] = {k: v for k, v in wall.items() if not k.startswith("_")}

    os.makedirs(a.out, exist_ok=True)
    with open(os.path.join(a.out, "dock_teach.json"), "w") as f:
        json.dump(rec, f, indent=1)
    if frame is not None:
        cv2.imwrite(os.path.join(a.out, "dock_teach_cam.jpg"), annotate(frame, last_tag, "TEACH"),
                    [cv2.IMWRITE_JPEG_QUALITY, 85])
    lidar_png(os.path.join(a.out, "dock_teach_lidar.png"), wall)
    print(json.dumps(rec, indent=1))
    print("lidar clouds %d, points %d" % (len(clouds), 0 if pts is None else len(pts)))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
