"""
Go2 ilə DDS əlaqəsi (unitree_sdk2py):
  - hərəkət əmrləri (SportClient)
  - LiDAR nöqtə buludu (rt/utlidar/cloud_deskewed) + LiDAR pozası (rt/utlidar/robot_pose)
  - pult (rt/wirelesscontroller), robot vəziyyəti, batareya
"""
import math
import threading
import time

import numpy as np

from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
from unitree_sdk2py.comm.motion_switcher.motion_switcher_client import MotionSwitcherClient
from unitree_sdk2py.go2.sport.sport_client import SportClient
from unitree_sdk2py.idl.geometry_msgs.msg.dds_ import PoseStamped_
from unitree_sdk2py.idl.sensor_msgs.msg.dds_ import PointCloud2_
from unitree_sdk2py.idl.unitree_go.msg.dds_ import LowState_, SportModeState_, WirelessController_


def _fast_pointcloud_decoder():
    """
    cyclonedds sequence<uint8>-i Python list-ə açır (LiDAR: ~367 000 int, 15 Hz) - bu GIL-i tutur
    və bütün proqramı yavaşladır. Tel formatı bytes ilə eynidir (align 4, uint32 uzunluq, xam baytlar),
    ona görə yalnız 'data' sahəsinin dekoderini BytesMachine ilə əvəz edirik. Tip məlumatı dəyişmir.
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
        print(f"[LiDAR] sürətli dekoder qoşulmadı ({e}); yavaş rejimdə davam edirəm")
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
        self.bms = None            # last BMS sample (dict), read-only, see bms_sample()
        self.bms_t = 0.0
        self.lidar_pose = None     # (R 3x3, t 3, yaw)
        self.lidar_pose_t = 0.0
        self._clouds = []          # [(vaxt, (N,3) nöqtələr)]
        self._cloud_world = False
        self._cloud_t = 0.0
        self.cloud_frame = ""

        self._subs = []
        self._sub("rt/lf/sportmodestate", SportModeState_, self._on_state)
        self._sub("rt/wirelesscontroller", WirelessController_, self._on_remote)
        self._sub("rt/lf/lowstate", LowState_, self._on_low)
        self._sub("rt/utlidar/robot_pose", PoseStamped_, self._on_pose)
        self._sub("rt/utlidar/cloud_deskewed", PointCloud2_, self._on_cloud)

    def _sub(self, topic, typ, cb):
        s = ChannelSubscriber(topic, typ)
        s.Init(cb, 1)
        self._subs.append(s)

    # ---------------- callbacks (DDS thread) ----------------
    def _on_state(self, m):
        with self.lock:
            self.state, self.state_t = m, time.time()

    def _on_remote(self, m):
        with self.lock:
            self.remote, self.remote_t = (m.lx, m.ly, m.rx, m.ry, int(m.keys)), time.time()

    def _on_low(self, m):
        b = m.bms_state
        sample = {
            "soc": int(b.soc),
            "current_ma": int(b.current),   # sign when charging is still to be measured on Go2 B
            "status": int(b.status),
            "power_v": round(float(m.power_v), 2),
            "power_a": round(float(m.power_a), 2),
        }
        with self.lock:
            self.battery = sample["soc"]
            self.bms, self.bms_t = sample, time.time()

    def _on_pose(self, m):
        p, q = m.pose.position, m.pose.orientation
        with self.lock:
            self.lidar_pose = (quat_to_rot(q), np.array([p.x, p.y, p.z], np.float32), quat_to_yaw(q))
            self.lidar_pose_t = time.time()

    CLOUD_WINDOW = 0.8  # s: L1 LiDAR təkrarlanmayan naxışla skan edir - bir kadr məkanın yalnız bir hissəsidir

    def _on_cloud(self, m):
        pts = self._parse_xyz(m)
        if pts is None:
            return
        now = time.time()
        frame = (m.header.frame_id or "").lower()
        with self.lock:
            self.cloud_frame = m.header.frame_id
            self._cloud_t = now
            if any(k in frame for k in ("odom", "map", "world")):
                # dünya çərçivəsində olduğu üçün kadrları birləşdirmək olar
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

    # ---------------- oxuma ----------------
    def age(self, t):
        return time.time() - t if t else 1e9

    def remote_active(self, dead=0.15):
        lx, ly, rx, ry, keys = self.remote
        if self.age(self.remote_t) > 0.5:
            return False
        return max(abs(lx), abs(ly), abs(rx), abs(ry)) > dead or keys != 0

    def bms_sample(self):
        """Last battery sample and its timestamp: (dict, t) or (None, 0.0). Read-only."""
        with self.lock:
            return (dict(self.bms), self.bms_t) if self.bms else (None, 0.0)

    def yaw(self):
        with self.lock:
            if self.lidar_pose is not None and self.age(self.lidar_pose_t) < 1.0:
                return self.lidar_pose[2]
            if self.state is not None:
                return float(self.state.imu_state.rpy[2])
        return 0.0

    def velocity(self):
        with self.lock:
            if self.state is None or self.age(self.state_t) > 1.0:
                return None
            return float(self.state.velocity[0]), float(self.state.velocity[1]), float(self.state.yaw_speed)

    def lidar_points_base(self, max_age=0.6):
        """
        LiDAR nöqtələrini robot gövdə koordinatlarına (X irəli, Y sol, Z yuxarı, mərkəz=gövdə) çevirir.
        Qaytarır: (N,3) massiv və ya None.
        """
        with self.lock:
            clouds, t, world = list(self._clouds), self._cloud_t, self._cloud_world
            pose, pose_t = self.lidar_pose, self.lidar_pose_t
        if not clouds or self.age(t) > max_age:
            return None
        pts = np.concatenate([p for _, p in clouds])
        if world:
            if pose is None or self.age(pose_t) > 1.0:
                return None
            # Yalnız yaw ilə fırladırıq: hündürlüklər qravitasiyaya görə qalır.
            # (Tam 3D fırlanma gövdə əyiləndə döşəməni də əyir və döşəmə "maneə" görünür.)
            _, tvec, yaw = pose
            d = pts - tvec
            c, s = math.cos(yaw), math.sin(yaw)
            pts = np.stack([c * d[:, 0] + s * d[:, 1], -s * d[:, 0] + c * d[:, 1], d[:, 2]], 1)
        return pts

    # ---------------- əmrlər ----------------
    def move(self, vx, vy, vyaw):
        return self.sport.Move(float(vx), float(vy), float(vyaw))

    def stop(self):
        try:
            return self.sport.StopMove()
        except Exception:  # noqa: BLE001
            return -1

    def action(self, name):
        fn = {
            "standup": self.sport.StandUp,
            "standdown": self.sport.StandDown,
            "balancestand": self.sport.BalanceStand,
            "recovery": self.sport.RecoveryStand,
            "hello": self.sport.Hello,
        }.get(name)
        return fn() if fn else -1

    def motion_mode(self):
        try:
            code, data = self.msc.CheckMode()
            if code == 0 and data:
                return data.get("name", "")
            return f"xeta:{code}"
        except Exception as e:  # noqa: BLE001
            return f"xeta:{e}"
