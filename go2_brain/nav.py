"""
Naviqasiya: maneə xəritəsi (LiDAR + kamera), sərbəst gəzinti, insan izləmə, təhlükəsizlik süzgəci.
Koordinatlar: X irəli, Y sola (gövdə mərkəzindən), Z yerdən hündürlük. Bucaq: müsbət = sola.
"""
import math
import random

import numpy as np

ROBOT_HALF_LEN = 0.38   # gövdə mərkəzindən burun/quyruğa
ROBOT_HALF_W = 0.20
CORRIDOR = ROBOT_HALF_W + 0.12
OBS_MIN_H, OBS_MAX_H = 0.10, 0.75
MAX_R = 5.0


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Obstacles:
    def __init__(self, lidar_pts=None, cam_pts=None):
        """lidar_pts: gövdə koordinatlarında (Z gövdəyə görə), cam_pts: Z yerə görə."""
        sets = []
        self.ground_z = None
        self.has_lidar = lidar_pts is not None and len(lidar_pts) > 0
        self.has_cam = cam_pts is not None and len(cam_pts) > 0
        if self.has_lidar:
            p = lidar_pts
            r = np.hypot(p[:, 0], p[:, 1])
            near = p[(r > 0.5) & (r < 2.5), 2]
            if near.size > 50:
                # döşəmə = ən aşağı zolağın medianı (5-ci persentil küyün aşağı tərəfini götürür)
                lo = np.percentile(near, 5)
                self.ground_z = float(np.median(near[near < lo + 0.08]))
            else:
                self.ground_z = -0.32
            q = p.copy()
            q[:, 2] -= self.ground_z
            sets.append(q)
        if self.has_cam:
            sets.append(cam_pts)
        pts = np.concatenate(sets) if sets else np.zeros((0, 3), np.float32)
        body = (np.abs(pts[:, 0]) < ROBOT_HALF_LEN + 0.05) & (np.abs(pts[:, 1]) < ROBOT_HALF_W + 0.05)
        keep = (pts[:, 2] > OBS_MIN_H) & (pts[:, 2] < OBS_MAX_H) & ~body
        self.xy = pts[keep, :2]
        # LiDAR örtüyü: hansı istiqamətlər ümumiyyətlə görünür (istənilən hündürlük, döşəmə də daxil).
        # Go2-nin L1 LiDAR-ı gövdənin arxasını demək olar görmür - görünməyən istiqamət "boş" sayılmamalıdır.
        self._cov_ang = np.zeros(0, np.float32)
        if self.has_lidar:
            r = np.hypot(lidar_pts[:, 0], lidar_pts[:, 1])
            sel = (r > 0.4) & (r < 2.5)
            self._cov_ang = np.arctan2(lidar_pts[sel, 1], lidar_pts[sel, 0])
        self.n_lidar = int(len(lidar_pts)) if self.has_lidar else 0
        self.n_cam = int(len(cam_pts)) if self.has_cam else 0
        self._cache = {}

    def clearance(self, angles):
        """Hər istiqamətdə robot genişliyində dəhliz boyunca boş məsafə (gövdə kənarından)."""
        angles = np.atleast_1d(np.asarray(angles, np.float32))
        if len(self.xy) == 0:
            return np.full(angles.shape, MAX_R, np.float32)
        c, s = np.cos(angles)[:, None], np.sin(angles)[:, None]
        x, y = self.xy[:, 0][None], self.xy[:, 1][None]
        fwd = x * c + y * s
        lat = -x * s + y * c
        d = np.where((np.abs(lat) < CORRIDOR) & (fwd > 0), fwd, MAX_R).min(1)
        # irəli/geri istiqamətdə gövdə uzunluğu, yanlara eni çıxılır
        edge = np.abs(np.cos(angles)) * ROBOT_HALF_LEN + np.abs(np.sin(angles)) * ROBOT_HALF_W
        return np.maximum(d - edge, 0.0)

    def clear(self, angle):
        key = round(float(angle), 3)
        if key not in self._cache:
            self._cache[key] = float(self.clearance([angle])[0])
        return self._cache[key]

    MIN_SEEN = 300  # sektorda bu qədər LiDAR nöqtəsi yoxdursa, istiqamət "görünmür"

    def seen(self, angle, half=math.radians(30)):
        """Bu istiqamət LiDAR-la kifayət qədər görünürmü?"""
        if self._cov_ang.size == 0:
            return False
        diff = np.abs((self._cov_ang - angle + math.pi) % (2 * math.pi) - math.pi)
        return int((diff < half).sum()) >= self.MIN_SEEN


# =============================================================================
# Təhlükəsizlik süzgəci - BÜTÜN avtonom əmrlər buradan keçir
# =============================================================================
STOP_DIST = 0.25   # bu məsafədən yaxın - həmin istiqamətdə hərəkət qadağan
SLOW_DIST = 1.0    # bu məsafədən yaxında sürət azalır


def safety_filter(cmd, obs):
    vx, vy, wz = cmd
    notes = []
    if not obs.has_lidar and not obs.has_cam:
        return (0.0, 0.0, 0.0), ["sensor yoxdur - dayandım"]

    def limit(v, angle, need_lidar=False):
        if v == 0:
            return 0.0
        if need_lidar and not obs.has_lidar:
            notes.append("LiDAR yoxdur - geri/yana hərəkət bağlı")
            return 0.0
        if need_lidar and not obs.seen(angle):
            notes.append("o tərəf görünmür (LiDAR kor zonası) - hərəkət bağlı")
            return 0.0
        c = obs.clear(angle)
        k = min(max((c - STOP_DIST) / (SLOW_DIST - STOP_DIST), 0.0), 1.0)
        if k < 1.0:
            notes.append(f"maneə {c:.2f} m")
        return v * k

    vx = limit(vx, 0.0) if vx > 0 else limit(vx, math.pi, need_lidar=True)
    vy = limit(vy, math.pi / 2, True) if vy > 0 else limit(vy, -math.pi / 2, True)
    # fırlanma: dibində maneə varsa yavaş fırlan (gövdə arxası/qabağı sürtünməsin)
    if min(obs.clear(math.radians(45)), obs.clear(math.radians(-45))) < 0.1:
        wz *= 0.5
    return (vx, vy, wz), notes


# =============================================================================
# Sərbəst gəzinti (Free ride)
# =============================================================================
class Wanderer:
    def __init__(self):
        self.goal_yaw = None
        self.next_change = 0.0
        self.mode = "go"       # go | turn | back
        self.mode_until = 0.0
        self.turn_dir = 1.0
        self.stuck_since = None
        self.msg = ""

    def step(self, obs, yaw, speed, now, vel=None):
        if self.goal_yaw is None or now > self.next_change:
            self.goal_yaw = wrap(yaw + random.uniform(-2.2, 2.2))
            self.next_change = now + random.uniform(6.0, 15.0)

        want = wrap(self.goal_yaw - yaw)
        cand = np.radians(np.arange(-90, 91, 10)).astype(np.float32)
        clr = obs.clearance(cand)
        front = obs.clear(0.0)
        wz_max = 0.5 + 0.7 * speed

        # ilişib qalma: irəli əmr verilir amma sürət yoxdur
        if vel is not None and self.mode == "go":
            if self._last_vx > 0.15 and abs(vel[0]) < 0.03:
                self.stuck_since = self.stuck_since or now
                if now - self.stuck_since > 2.5:
                    self._start_turn(obs, now, back=True)
            else:
                self.stuck_since = None

        if self.mode == "back":
            if now < self.mode_until and obs.clear(math.pi) > 0.4 and obs.seen(math.pi):
                self.msg = "geri çəkilirəm"
                return self._out(-0.25, 0.0, 0.0)
            self.mode, self.mode_until = "turn", now + random.uniform(1.5, 3.0)

        if self.mode == "turn":
            if now < self.mode_until or front < 0.9:
                self.msg = "yol axtarıram (fırlanıram)"
                if now > self.mode_until + 6.0:  # uzun müddət yol yoxdur
                    self.mode_until = now + 1.0
                return self._out(0.0, 0.0, self.turn_dir * wz_max)
            self.mode = "go"
            self.goal_yaw = yaw

        # "go": istənilən istiqamətə ən yaxın, kifayət qədər açıq istiqaməti seç
        need = 0.9
        ok = clr > need
        if not ok.any():
            self._start_turn(obs, now, back=front < 0.15)
            return self._out(0.0, 0.0, 0.0)
        cost = np.abs(cand - want) - 0.15 * np.minimum(clr, 3.0)
        cost[~ok] = 1e9
        th = float(cand[int(np.argmin(cost))])

        vx = speed * min(1.0, max(0.0, (front - 0.3) / 1.2))
        if abs(th) > math.radians(45):
            vx *= 0.3
        wz = max(-wz_max, min(wz_max, 1.6 * th))
        self.msg = f"gəzirəm, istiqamət {math.degrees(th):+.0f}°"
        return self._out(vx, 0.0, wz)

    def _start_turn(self, obs, now, back=False):
        left = obs.clearance(np.radians(np.arange(30, 181, 15))).mean()
        right = obs.clearance(np.radians(np.arange(-180, -29, 15))).mean()
        self.turn_dir = 1.0 if left >= right else -1.0
        self.stuck_since = None
        if back and obs.clear(math.pi) > 0.4 and obs.seen(math.pi):
            self.mode, self.mode_until = "back", now + 1.0
        else:
            self.mode, self.mode_until = "turn", now + random.uniform(1.5, 3.0)

    _last_vx = 0.0

    def _out(self, vx, vy, wz):
        self._last_vx = vx
        return vx, vy, wz


# =============================================================================
# İnsan izləmə
# =============================================================================
class Follower:
    def __init__(self, keep_dist=1.5):
        self.keep_dist = keep_dist

    def step(self, target_angle, target_dist, speed, search_dir=None):
        """
        target_angle: hədəfə bucaq (rad, müsbət = sol), target_dist: m (None ola bilər)
        Qaytarır (vx, vy, wz).
        """
        wz_max = 0.6 + 0.8 * speed
        if target_angle is None:
            if search_dir is not None:
                return 0.0, 0.0, search_dir * 0.6
            return 0.0, 0.0, 0.0
        wz = max(-wz_max, min(wz_max, 2.0 * target_angle))
        vx = 0.0
        if target_dist is not None:
            err = target_dist - self.keep_dist
            if abs(err) > 0.15:
                vx = max(-0.5 * speed - 0.1, min(speed, 0.9 * err))
            # böyük bucaq xətasında əvvəlcə dön
            if abs(target_angle) > math.radians(30):
                vx *= 0.3
        return vx, 0.0, wz
