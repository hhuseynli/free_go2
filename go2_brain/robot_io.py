"""
DDS link to the Go2 (unitree_sdk2py):
  - motion commands (SportClient)
  - LiDAR point cloud (rt/utlidar/cloud_deskewed) + LiDAR pose (rt/utlidar/robot_pose)
  - remote (rt/wirelesscontroller), robot state, battery
"""
import json
import math
import threading
import time

import numpy as np

import nowait

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
from unitree_sdk2py.go2.sport.sport_client import SportClient
from unitree_sdk2py.idl.geometry_msgs.msg.dds_ import PoseStamped_
from unitree_sdk2py.idl.sensor_msgs.msg.dds_ import PointCloud2_
from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_, SportModeState_, WirelessController_

# Charging, measured on our Go2 on the Unitree pad (2026-12-21): bms_state.current is about +8 A on the
# pad and -1..-5 A off it. bms_state.status stays 8 either way, so it is not used.
# Battery current, + = into the battery. Measured: lying off the charger -1300 to -5300 mA, standing about -4000 to -6000; on the contacts +8000, nearly full
# +500 to +800, and full 0 to -245, because the charger carries him. So "charging" means: he is on contacts that give current, full or not.
CHARGE_MIN_MA = -600
CHARGE_END_MA = -1000      # once charging, it is over below this
CHARGE_HOLD = 3.0      # s above CHARGE_MIN_MA before we call it charging
LOW_STALE = 1.0        # s without lowstate -> charging unknown


def _fast_pointcloud_decoder():
    """
    cyclonedds unpacks sequence<uint8> into a Python list (LiDAR: ~367 000 ints, 15 Hz) - that holds the GIL
    and slows the whole program down. The wire format is the same as for bytes (align 4, uint32 length, raw bytes),
    so only the decoder of the 'data' field is replaced by a BytesMachine. The type information does not change.
    """
    try:
        from cyclonedds.idl._machinery import BytesMachine, PlainCdrV2SequenceOfPrimitiveMachine
        idl = PointCloud2_.__idl__
        idl.populate()
        patched = 0
        for m in (idl.v0_machine, idl.v2_machine):
            mm = getattr(m, "members_machines", None)
            if mm and isinstance(mm.get("data"), PlainCdrV2SequenceOfPrimitiveMachine):
                mm["data"] = BytesMachine()
                patched += 1
        return patched
    except Exception as e:  # noqa: BLE001
        print(f"[LiDAR] fast decoder not available ({e}); going on in slow mode")
        return 0


def quat_to_yaw(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def quat_to_rot(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ], np.float32)


TRICKS = ("hello", "stretch", "heart", "dance", "dance2", "content", "scrape", "pounce", "crossstep", "crossstep_off")       # the Go2 answers these only when they are over (the cross step: not known)


class RobotIO:
    def __init__(self, iface="eth0"):
        self.fast_cloud = _fast_pointcloud_decoder()
        ChannelFactoryInitialize(0, iface)
        self.lock = threading.Lock()

        self.sport = SportClient()
        self.sport.SetTimeout(3.0)
        self.sport.Init()
        self.msc = MotionSwitcherClient()
        self.msc.SetTimeout(3.0)
        self.msc.Init()

        self.state = None          # SportModeState_
        self.state_t = 0.0
        self.remote = (0.0, 0.0, 0.0, 0.0, 0)  # lx, ly, rx, ry, keys
        self.remote_t = 0.0
        self.battery = None
        self.battery_ma = None     # bms current, mA, + = charging
        self.low_t = 0.0
        self.hot = None
        self.motor_err = None      # error bits of the 12 leg motors, see faults.py
        self.lidar_err = self.bat_alarm = None
        self._refused = []         # [(command, code)] - take_refused() empties it
        self.q = None              # joint angles, rad: FR, FL, RR, RL x hip, thigh, calf
        self._chg_since = None
        self.lidar_pose = None     # (R 3x3, t 3, yaw)
        self.lidar_pose_t = 0.0
        self._clouds = []          # [(time, (N,3) points)]
        self._cloud_world = False
        self._cloud_t = 0.0
        self.cloud_frame = ""
        self._new_clouds = []      # for the map: [(world points, pose)] - take_clouds() empties it

        self._subs = []
        self._sub("rt/lf/sportmodestate", SportModeState_, self._on_state)
        self._sub("rt/wirelesscontroller", WirelessController_, self._on_remote)
        self._sub("rt/lf/lowstate", LowState_, self._on_low)
        self._sub("rt/utlidar/robot_pose", PoseStamped_, self._on_pose)
        try:                                                   # only for alerts: without them everything else works
            from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_
            from unitree_sdk2py.idl.unitree_go.msg.dds_ import LidarState_
            self._sub("rt/lf/battery_alarm", String_, self._on_battery_alarm)
            self._sub("rt/utlidar/lidar_state", LidarState_, self._on_lidar_state)
        except Exception as e:  # noqa: BLE001
            print("no error codes from battery and LiDAR:", e, flush=True)
        self._sub("rt/utlidar/cloud_deskewed", PointCloud2_, self._on_cloud)

    def _sub(self, topic, typ, cb):
        s = ChannelSubscriber(topic, typ)
        s.Init(cb, 1)
        self._subs.append(s)

    # ---------------- callbacks (DDS thread) ----------------
    def _on_state(self, m):
        with self.lock:
            self.state, self.state_t = m, time.monotonic()

    def _on_remote(self, m):
        with self.lock:
            self.remote, self.remote_t = (m.lx, m.ly, m.rx, m.ry, int(m.keys)), time.monotonic()

    def _on_low(self, m):
        cur, now = int(m.bms_state.current), time.monotonic()
        with self.lock:
            self.battery = int(m.bms_state.soc)
            self.battery_ma = cur
            if now - self.low_t > LOW_STALE:
                self._chg_since = None  # Missing samples cannot count towards CHARGE_HOLD.
            self.low_t = now
            held = self._chg_since is not None and now - self._chg_since >= CHARGE_HOLD
            if cur < (CHARGE_END_MA if held else CHARGE_MIN_MA):
                self._chg_since = None
            elif self._chg_since is None:
                self._chg_since = now
            try:
                self.hot = [int(m.motor_state[i].temperature) for i in range(12)]
            except (AttributeError, IndexError):
                self.hot = None
            try:
                self.motor_err = [int(m.motor_state[i].reserve[0]) for i in range(12)]
            except (AttributeError, IndexError):
                self.motor_err = None
            try:
                self.q = [round(float(m.motor_state[i].q), 2) for i in range(12)]
            except (AttributeError, IndexError):      # only a picture: must never cost the battery data
                self.q = None

    def _on_battery_alarm(self, m):
        try:
            d = json.loads(m.data)
            self.bat_alarm = (int(d.get("alarm_status", 0)), str(d.get("description", ""))[:80])
        except (ValueError, TypeError, AttributeError):
            self.bat_alarm = None

    def _on_lidar_state(self, m):
        self.lidar_err = int(m.error_state)

    def faults(self):
        """(12 motor codes or None, LiDAR code or None, (battery alarm, text) or None)"""
        with self.lock:
            motors = self.motor_err if time.monotonic() - self.low_t < LOW_STALE else None
        return motors, self.lidar_err, self.bat_alarm

    def _code(self, name, code):
        if code not in (0, None):
            with self.lock:
                self._refused = (self._refused + [(name, code)])[-20:]
        return code

    def take_refused(self):
        with self.lock:
            out, self._refused = self._refused, []
        return out

    def temps(self):
        """Temperature of the 12 leg motors, deg C, None when there is no fresh data."""
        with self.lock:
            return self.hot if time.monotonic() - self.low_t < LOW_STALE else None

    def joints(self):
        """12 joint angles for the picture in the app, None when there is no fresh data."""
        with self.lock:
            return self.q if time.monotonic() - self.low_t < LOW_STALE else None

    def charging(self):
        """True: charging current held CHARGE_HOLD s. False: not charging. None: no fresh battery data."""
        now = time.monotonic()
        with self.lock:
            if now - self.low_t > LOW_STALE:
                return None
            return self._chg_since is not None and now - self._chg_since >= CHARGE_HOLD

    def _on_pose(self, m):
        p, q = m.pose.position, m.pose.orientation
        with self.lock:
            self.lidar_pose = (quat_to_rot(q), np.array([p.x, p.y, p.z], np.float32), quat_to_yaw(q))
            self.lidar_pose_t = time.monotonic()

    CLOUD_WINDOW = 0.8  # s: the L1 LiDAR scans in a pattern that does not repeat - one frame is only part of the surroundings

    def _on_cloud(self, m):
        pts = self._parse_xyz(m)
        if pts is None:
            return
        now = time.monotonic()
        frame = (m.header.frame_id or "").lower()
        with self.lock:
            self.cloud_frame = m.header.frame_id
            self._cloud_t = now
            pose = self.lidar_pose if self.lidar_pose is not None and self.age(self.lidar_pose_t) < 1.0 else None
            if pose is not None:
                _, tv, yaw = pose
                wp = pts
                if not any(k in frame for k in ("odom", "map", "world")):
                    c, s = math.cos(yaw), math.sin(yaw)      # body frame -> world (yaw only)
                    wp = np.stack([tv[0] + c * pts[:, 0] - s * pts[:, 1], tv[1] + s * pts[:, 0] + c * pts[:, 1],
                                   tv[2] + pts[:, 2]], 1)
                self._new_clouds = (self._new_clouds + [(wp, (float(tv[0]), float(tv[1]), float(yaw), "lidar"))])[-30:]
            if any(k in frame for k in ("odom", "map", "world")):
                # in the world frame, so frames can be put together
                self._clouds = [(t, p) for t, p in self._clouds if now - t < self.CLOUD_WINDOW] + [(now, pts)]
                self._cloud_world = True
            else:
                self._clouds = [(now, pts)]
                self._cloud_world = False

    @staticmethod
    def _parse_xyz(m):
        offs = {f.name: f.offset for f in m.fields}
        if not all(k in offs for k in ("x", "y", "z")):
            return None
        n = m.width * m.height
        if n == 0:
            return np.zeros((0, 3), np.float32)
        raw = np.frombuffer(bytes(m.data), np.uint8)
        if raw.size < n * m.point_step:
            return None
        raw = raw[: n * m.point_step].reshape(n, m.point_step)
        pts = np.stack([raw[:, offs[k]:offs[k] + 4].copy().view(np.float32)[:, 0] for k in ("x", "y", "z")], 1)
        return pts[np.isfinite(pts).all(1)]

    # ---------------- reading ----------------
    def take_clouds(self):
        """LiDAR frames since the last call, in the world (odometry) frame: [(N,3) points, (x, y, yaw, source)]."""
        with self.lock:
            out, self._new_clouds = self._new_clouds, []
        return out

    def age(self, t):
        return time.monotonic() - t if t else 1e9

    def remote_active(self, dead=0.15):
        lx, ly, rx, ry, keys = self.remote
        if self.age(self.remote_t) > 0.5:
            return False
        return max(abs(lx), abs(ly), abs(rx), abs(ry)) > dead or keys != 0

    def yaw(self):
        with self.lock:
            if self.lidar_pose is not None and self.age(self.lidar_pose_t) < 1.0:
                return self.lidar_pose[2]
            if self.state is not None:
                return float(self.state.imu_state.rpy[2])
        return 0.0

    def pose(self):
        """(x, y, yaw, source) in the world (odometry) frame or None.
        When the source changes (LiDAR pose <-> sport odometry) the coordinates do not match - the caller must reset its memory."""
        with self.lock:
            if self.lidar_pose is not None and self.age(self.lidar_pose_t) < 1.0:
                _, t, yaw = self.lidar_pose
                return float(t[0]), float(t[1]), float(yaw), "lidar"
            if self.state is not None and self.age(self.state_t) < 1.0:
                p = self.state.position
                return float(p[0]), float(p[1]), float(self.state.imu_state.rpy[2]), "sport"
        return None

    def velocity(self):
        with self.lock:
            if self.state is None or self.age(self.state_t) > 1.0:
                return None
            return float(self.state.velocity[0]), float(self.state.velocity[1]), float(self.state.yaw_speed)

    def lidar_points_base(self, max_age=0.6, latest_only=False):
        """
        Turns LiDAR points into robot body coordinates (X forward, Y left, Z up, centre = body).
        Returns an (N,3) array or None.
        """
        with self.lock:
            clouds, t, world = list(self._clouds), self._cloud_t, self._cloud_world
            pose, pose_t = self.lidar_pose, self.lidar_pose_t
        if not clouds or self.age(t) > max_age:
            return None
        pts = clouds[-1][1] if latest_only else np.concatenate([p for _, p in clouds])
        if world:
            if pose is None or self.age(pose_t) > 1.0:
                return None
            # Rotated by yaw only: heights stay relative to gravity.
            # (A full 3D rotation tilts the floor too when the body leans, and the floor looks like an "obstacle".)
            _, tvec, yaw = pose
            d = pts - tvec
            c, s = math.cos(yaw), math.sin(yaw)
            pts = np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1], d[:, 2]], 1)
        return pts

    # ---------------- commands ----------------
    def move(self, vx, vy, vyaw):
        return self._code("move", self.sport.Move(float(vx), float(vy), float(vyaw)))

    def set_builtin_avoid(self, on):
        """Switches the Go2's built-in obstacle avoidance on/off. Returns the state before (None if unknown).
        When on, the Go2 itself blocks forward and BACKWARD motion ~0.3 m from an obstacle (so it cannot get out of a dead end)."""
        try:
            from unitree_sdk2py.go2.obstacles_avoid.obstacles_avoid_client import ObstaclesAvoidClient
            if getattr(self, "_avoid", None) is None:
                self._avoid = ObstaclesAvoidClient()
                self._avoid.SetTimeout(3.0)
                self._avoid.Init()
            code, prev = self._avoid.SwitchGet()
            prev = bool(prev) if code == 0 else None
            if prev is not bool(on):
                self._avoid.SwitchSet(bool(on))
            return prev
        except Exception as e:                      # old SDK / no such service
            print("builtin avoid:", e)
            return None

    crossing = False         # the cross step goes on until it is switched off

    # modes that go on until they are switched off: standing on two legs, and other gaits
    MODES = {"upright": "WalkUpright", "handstand": "HandStand", "classic": "ClassicWalk", "bound": "FreeBound", "jump": "FreeJump"}
    LEGS, LEGS_MAX_S = ("upright", "handstand"), 6.0         # tricks.py ends these after 4 s; this one also when the control loop hangs
    mode_on = None           # the one that is on, until he took the "off"

    def stop(self):
        if self.crossing:
            self.action("crossstep_off")
        self._mode_end()
        return self._code("stop", nowait.call(self.sport.StopMove, refused=lambda c: self._code("stop", c)))

    def body(self, roll, pitch, yaw):
        """Lean the standing body (rad). Only while no Move is sent."""
        return self._code("lean", nowait.call(self.sport.Euler, float(roll), float(pitch), float(yaw), refused=lambda c: self._code("lean", c)))

    def _cross(self, on):
        fn = getattr(self.sport, "CrossStep", None)          # depends on the SDK version
        return None if fn is None else lambda: fn(on)

    def _mode_end(self, only=None):
        if self.mode_on and only in (None, self.mode_on):
            self.action(self.mode_on + "_off")

    def _mode(self, name):
        """One of MODES on or off."""
        kind, on = name.replace("_off", ""), not name.endswith("_off")
        call = getattr(self.sport, self.MODES[kind], None)   # depends on the SDK version
        if call is None:
            return self._code(name, -1)
        if on and self.mode_on != kind:
            self._mode_end()                                 # never two at once
        if on and kind in self.LEGS:
            t = threading.Timer(self.LEGS_MAX_S, self._mode_end, (kind,))
            t.daemon = True
            t.start()
        self.mode_on = kind

        def refused(code):
            if not on:
                self.mode_on = kind                          # still on: every stop() asks again
            self._code(name, code)

        def fn():
            return call(on)
        fn.__name__ = name
        code = self._code(name, nowait.call(fn, refused=refused))
        if not on and code in (0, None):
            self.mode_on = None
        return code

    def action(self, name):
        if name.replace("_off", "") in self.MODES:
            return self._mode(name)
        fn = {
            "standup": self.sport.StandUp,
            "standdown": self.sport.StandDown,
            "balancestand": self.sport.BalanceStand,
            "recovery": self.sport.RecoveryStand,
            "hello": self.sport.Hello,
            "stretch": self.sport.Stretch,
            "sitdown": self.sport.Sit,                          # sits like a dog; "standdown" lies down
            "situp": self.sport.RiseSit,
            "heart": getattr(self.sport, "Heart", None),        # depends on the SDK version
            "dance": getattr(self.sport, "Dance1", None),
            "dance2": getattr(self.sport, "Dance2", None),
            "pounce": getattr(self.sport, "FrontPounce", None),
            "content": getattr(self.sport, "Content", None),
            "scrape": getattr(self.sport, "Scrape", None),
            "crossstep": self._cross(True),
            "crossstep_off": self._cross(False),
        }.get(name)
        if fn is None:
            return self._code(name, -1)
        if name in ("crossstep", "crossstep_off"):
            self.crossing = True                             # "off" counts only when he took it: until then every stop() asks again
        code = self._code(name, nowait.call(fn, refused=lambda c: self._code(name, c)) if name in TRICKS + ("balancestand",) else fn())
        if name == "crossstep_off" and code in (0, None):
            self.crossing = False
        return code

    def motion_mode(self):
        try:
            code, data = self.msc.CheckMode()
            if code == 0 and data:
                return data.get("name", "")
            return f"error:{code}"
        except Exception as e:  # noqa: BLE001
            return f"error:{e}"
