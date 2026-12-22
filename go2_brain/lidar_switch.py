#!/usr/bin/env python3
"""
Go2 L1 LiDAR on/off over DDS: std_msgs String "ON" / "OFF" on rt/utlidar/switch. Never moves the robot.

Plan (user decision 2026-12-22): LiDAR OFF once charging is confirmed on the pad, ON again at 85 %
so it is ready before undocking at 90 %; ON at once if charging stops or someone takes the remote.
Pose comes from LiDAR odometry (rt/utlidar/robot_pose), so OFF/ON means the map must be dropped.

LidarSwitch(publisher only) is for wander.py. The CLI is for checking it on the robot:
    python3 lidar_switch.py --watch 10          # cloud / pose rate, battery current (read only)
    python3 lidar_switch.py --off | --on
    python3 lidar_switch.py --test 20           # watch 5 s, OFF, watch 20 s, ON, wait until it is back
Needs LD_LIBRARY_PATH=$HOME/cyclonedds_ws/install/cyclonedds/lib (as run_wander.sh sets).
"""
import argparse
import threading
import time

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_

SWITCH_TOPIC = "rt/utlidar/switch"


class LidarSwitch:
    """Publishes ON/OFF. ChannelFactoryInitialize must already have run (RobotIO does it)."""

    def __init__(self):
        self.pub = ChannelPublisher(SWITCH_TOPIC, String_)
        self.pub.Init()
        self.wanted = None            # last value sent: True = on, False = off

    def set(self, on, repeat=3):
        # sent a few times: a lone DDS sample right after Init can be missed by a late-matching reader
        msg = String_(data="ON" if on else "OFF")
        for _ in range(repeat):
            self.pub.Write(msg)
            time.sleep(0.05)
        self.wanted = bool(on)


class Watch:
    """Counts clouds and poses, keeps the last pose and the battery current (read only)."""

    def __init__(self):
        from unitree_sdk2py.idl.geometry_msgs.msg.dds_ import PoseStamped_
        from unitree_sdk2py.idl.sensor_msgs.msg.dds_ import PointCloud2_
        from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_
        self.lock = threading.Lock()
        self.n_cloud = self.n_pose = 0
        self.cloud_t = self.pose_t = 0.0
        self.pose = None
        self.ma, self.soc = [], None
        self.subs = []
        for topic, typ, cb in (("rt/utlidar/cloud_deskewed", PointCloud2_, self._cloud),
                               ("rt/utlidar/robot_pose", PoseStamped_, self._pose),
                               ("rt/lf/lowstate", LowState_, self._low)):
            s = ChannelSubscriber(topic, typ)
            s.Init(cb, 1)
            self.subs.append(s)

    def _cloud(self, m):
        with self.lock:
            self.n_cloud += 1
            self.cloud_t = time.monotonic()

    def _pose(self, m):
        p = m.pose.position
        with self.lock:
            self.n_pose += 1
            self.pose_t = time.monotonic()
            self.pose = (round(p.x, 3), round(p.y, 3), round(p.z, 3))

    def _low(self, m):
        with self.lock:
            self.ma.append(int(m.bms_state.current))
            self.soc = int(m.bms_state.soc)

    def sample(self, secs, label):
        with self.lock:
            c0, p0, self.ma = self.n_cloud, self.n_pose, []
        time.sleep(secs)
        with self.lock:
            nc, npo, ma, pose, soc = self.n_cloud - c0, self.n_pose - p0, list(self.ma), self.pose, self.soc
        avg = sum(ma) / len(ma) if ma else float("nan")
        print("%s  %-8s cloud %5.1f Hz  pose %5.1f Hz  last pose %s  current %+6.0f mA  soc %s"
              % (time.strftime("%T"), label, nc / secs, npo / secs, pose, avg, soc), flush=True)
        return nc, npo, avg

    def wait_back(self, t_on, limit):
        """Seconds from t_on to the first cloud and the first pose after it (None if not within limit)."""
        first_c = first_p = None
        while time.monotonic() - t_on < limit and (first_c is None or first_p is None):
            time.sleep(0.05)
            with self.lock:
                if first_c is None and self.cloud_t > t_on:
                    first_c = self.cloud_t - t_on
                if first_p is None and self.pose_t > t_on:
                    first_p = self.pose_t - t_on
        return first_c, first_p


def main(argv=None):
    ap = argparse.ArgumentParser(description="Go2 L1 LiDAR on/off (no robot motion)")
    ap.add_argument("--iface", default="eth0")
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--on", action="store_true")
    g.add_argument("--off", action="store_true")
    g.add_argument("--watch", type=float, metavar="SEC")
    g.add_argument("--test", type=float, metavar="OFF_SEC", help="OFF for OFF_SEC seconds, then ON")
    a = ap.parse_args(argv)

    ChannelFactoryInitialize(0, a.iface)
    w = Watch()
    time.sleep(1.0)
    if a.on or a.off:
        LidarSwitch().set(a.on)
        print("sent", "ON" if a.on else "OFF")
        w.sample(3.0, "after")
    elif a.watch:
        while a.watch > 0:
            w.sample(min(2.0, a.watch), "watch")
            a.watch -= 2.0
    else:
        sw = LidarSwitch()
        time.sleep(0.5)
        w.sample(5.0, "before")
        pose_before = w.pose
        sw.set(False)
        print("sent OFF", flush=True)
        left = a.test
        while left > 0:
            w.sample(min(5.0, left), "off")
            left -= 5.0
        t_on = time.monotonic()
        sw.set(True)
        print("sent ON", flush=True)
        fc, fp = w.wait_back(t_on, 60.0)
        print("back after: first cloud %s s, first pose %s s"
              % (None if fc is None else round(fc, 1), None if fp is None else round(fp, 1)), flush=True)
        w.sample(5.0, "after")
        print("pose before OFF %s, after ON %s" % (pose_before, w.pose))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
