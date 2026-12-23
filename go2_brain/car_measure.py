#!/usr/bin/env python3
"""What does the LiDAR see of a car? Only listens, sends nothing to the robot except the request for one front picture.

  python3 car_measure.py dark_side       Neo stands still, nose to the car, about 1.5 m away. 12 s, wander.py may run
  python3 car_measure.py --show DIR      the numbers of a recording again
Result: ~/car_test/<name>/ with points.npz, front.jpg and picture.png. The pictures may show people and number plates: not in git."""
import argparse
import math
import os
import time

import cv2
import numpy as np

import gridnav

BANDS = ((-.05, .10), (.10, .20), (.20, .30), (.30, .45), (.45, .60), (.60, .75), (.75, 1.5))
WIDE = 0.5                # m either side of the nose line


def ahead(pts, pose, ground):
    """World points -> (forward, left) of the LiDAR and height above the floor."""
    dx, dy, c, s = pts[:, 0] - pose[0], pts[:, 1] - pose[1], math.cos(pose[2]), math.sin(pose[2])
    return c * dx + s * dy - gridnav.LIDAR_X, -s * dx + c * dy, pts[:, 2] - ground


def analyse(clouds):
    """clouds: [(world points, pose)] -> numbers. The map is built by the same code that plans the way."""
    grid = gridnav.GridMap(20.0)
    for pts, pose in clouds:
        grid.update(pts, pose)
    if grid.ground_z is None:
        raise SystemExit("No floor seen: too few points")
    f, l, h = (np.concatenate(q) for q in zip(*[ahead(p, o, grid.ground_z) for p, o in clouds]))
    way = (np.abs(l) < WIDE) & (f > .1) & (f < 5)
    bands = []
    for lo, hi in BANDS:
        d = np.sort(f[way & (h >= lo) & (h < hi)])
        bands.append(dict(lo=lo, hi=hi, per_frame=len(d) / len(clouds), near=float(np.percentile(d, 5)) if len(d) >= 10 else None))
    x, y, a = clouds[-1][1][:3]
    rows = []
    for k in range(2, 45):                                      # strips of 10 cm across the way
        q = [grid.cell(x + math.cos(a) * u - math.sin(a) * v, y + math.sin(a) * u + math.cos(a) * v)
             for u in (gridnav.LIDAR_X + k / 10., gridnav.LIDAR_X + k / 10. + .05) for v in np.arange(-WIDE, WIDE, .05)]
        i, j = np.array(q).T
        occ, known = grid.occupied()[i, j], grid.known[i, j]
        n = way & (f >= k / 10.) & (f < k / 10. + .1)
        rows.append(dict(at=k / 10., blocked=float(occ.mean()), free=float((known & ~occ).mean()),
                         floor=int((n & (h < .1)).sum()), body=int((n & (h >= .1) & (h < .75)).sum())))
    return dict(frames=len(clouds), bands=bands, rows=rows, points=(f, l, h))


def text(r):
    out = ["%d LiDAR frames. Straight ahead, %.1f m wide, distances from the LiDAR" % (r["frames"], 2 * WIDE), "height            points/frame   nearest"]
    for b in r["bands"]:
        out.append("%5.2f to %4.2f m   %8.1f       %s" % (b["lo"], b["hi"], b["per_frame"], "-" if b["near"] is None else "%.2f m" % b["near"]))
    out.append("distance   on the map: blocked   free    points: floor   0.10-0.75 m")
    for q in r["rows"]:
        out.append("%5.1f m   %14.0f %%  %4.0f %%   %12d  %10d" % (q["at"], 100 * q["blocked"], 100 * q["free"], q["floor"], q["body"]))
    body = [q["at"] for q in r["rows"] if q["blocked"] >= .3]
    if not body:
        out.append("RESULT: nothing on the map blocks the way. The LiDAR does NOT protect this car.")
    else:
        under = [q["at"] for q in r["rows"] if q["at"] > body[0] and q["free"] >= .3]
        out.append("RESULT: blocked from %.1f m. Free floor behind that: %s" % (body[0], ", ".join("%.1f" % v for v in under) + " m" if under else "none"))
    return "\n".join(out)


def picture(r, path):
    """Above: from the side (height), below: from above. 1 m = 160 px."""
    S, W, H = 160, 800, 720
    img = np.full((H, W, 3), 255, np.uint8)
    f, l, h = r["points"]
    col = np.where(((h >= .1) & (h < .75))[:, None], (0, 0, 220), np.where((h < .1)[:, None], (0, 170, 0), (190, 190, 190)))
    side = np.abs(l) < WIDE
    for u, v, ok in ((f * S, 280 - h * S, side), (f * S, 510 - l * S, np.abs(l) < 1.25)):
        u, v = u.astype(int), v.astype(int)
        ok = ok & (u >= 0) & (u < W) & (v >= 0) & (v < H)
        img[v[ok], u[ok]] = col[ok]
    for m in range(1, 5):
        cv2.line(img, (m * S, 0), (m * S, H), (225, 225, 225), 1)
        cv2.putText(img, "%d m" % m, (m * S + 3, H - 6), 0, .45, (0, 0, 0), 1)
    cv2.line(img, (0, 280), (W, 280), (0, 0, 0), 1)
    cv2.line(img, (0, 310), (W, 310), (0, 0, 0), 1)
    cv2.putText(img, "from the side: green floor, red 0.10-0.75 m, grey above", (8, 18), 0, .5, (0, 0, 0), 1)
    cv2.putText(img, "from above", (8, 328), 0, .5, (0, 0, 0), 1)
    cv2.imwrite(path, img)


def record(secs, iface):
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
    from unitree_sdk2py.idl.geometry_msgs.msg.dds_ import PoseStamped_
    from unitree_sdk2py.idl.sensor_msgs.msg.dds_ import PointCloud2_
    import robot_io
    robot_io._fast_pointcloud_decoder()
    ChannelFactoryInitialize(0, iface)
    now, out, subs = {}, [], []

    def on_pose(m):
        now["pose"] = (m.pose.position.x, m.pose.position.y, robot_io.quat_to_yaw(m.pose.orientation), "lidar")

    def on_cloud(m):
        pts = robot_io.RobotIO._parse_xyz(m)
        frame = (m.header.frame_id or "").lower()
        if pts is not None and "pose" in now:
            if not any(k in frame for k in ("odom", "map", "world")):
                raise SystemExit("Points are not in the world frame: " + frame)
            out.append((pts, now["pose"]))
    for topic, typ, cb in (("rt/utlidar/robot_pose", PoseStamped_, on_pose), ("rt/utlidar/cloud_deskewed", PointCloud2_, on_cloud)):
        s = ChannelSubscriber(topic, typ)
        s.Init(cb, 1)
        subs.append(s)
    time.sleep(secs)
    img = None
    try:
        from dock_vision import FrontCamera
        cam = FrontCamera(1.0)
        for _ in range(5):
            img = cam.grab() if img is None else img
    except Exception as e:  # noqa: BLE001  the LiDAR is what counts here
        print("no front picture:", e)
    return list(out), img


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("name", nargs="?", default="")
    ap.add_argument("--show")
    ap.add_argument("--secs", type=float, default=12.0)
    ap.add_argument("--iface", default="eth0")
    a = ap.parse_args()
    if a.show:
        z = np.load(os.path.join(a.show, "points.npz"))
        cut = np.split(z["pts"], np.cumsum(z["n"])[:-1])
        r = analyse([(p, tuple(o) + ("lidar",)) for p, o in zip(cut, z["poses"].tolist())])
        print(text(r))
        return picture(r, os.path.join(a.show, "picture.png"))
    if not a.name.replace("_", "").isalnum():
        ap.error("a name such as dark_side")
    clouds, img = record(a.secs, a.iface)
    if len(clouds) < 20:
        raise SystemExit("Only %d LiDAR frames: is the LiDAR off (it is while he charges)?" % len(clouds))
    p = np.array([o[:3] for _, o in clouds])
    if np.ptp(p[:, 0]) + np.ptp(p[:, 1]) > .10:
        print("CAREFUL: he moved %.2f m meanwhile" % (np.ptp(p[:, 0]) + np.ptp(p[:, 1])))
    d = os.path.join(os.path.expanduser("~/car_test"), a.name + time.strftime("_%H%M%S"))
    os.makedirs(d)
    np.savez_compressed(os.path.join(d, "points.npz"), pts=np.concatenate([c for c, _ in clouds]), n=[len(c) for c, _ in clouds], poses=p)
    if img is not None:
        cv2.imwrite(os.path.join(d, "front.jpg"), img)
    r = analyse(clouds)
    picture(r, os.path.join(d, "picture.png"))
    print(text(r) + "\nSaved: " + d)


if __name__ == "__main__":
    main()
