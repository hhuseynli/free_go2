"""
Naviqasiya: maneə xəritəsi (LiDAR + kamera), sərbəst gəzinti, insan izləmə, təhlükəsizlik süzgəci.
Koordinatlar: X irəli, Y sola (gövdə mərkəzindən), Z yerdən hündürlük. Bucaq: müsbət = sola.
"""
import math
import random

import numpy as np

ROBOT_HALF_LEN = 0.36   # gövdə mərkəzindən burun/quyruğa (Go2 0.70 m + 1 sm)
ROBOT_HALF_W = 0.19     # Go2 eni 0.31 m + ayaq yellənməsi
CORRIDOR = ROBOT_HALF_W + 0.05   # hərəkət dəhlizinin yarı eni: 0.5 m-lik keçid "açıq" sayılır (Go2 eni 0.31 m)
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
        # robotun öz gövdəsi/ayaqları (ROBOT_HALF_* artıq Go2 ölçüsündən böyükdür) - bundan kənarı maneədir,
        # yoxsa planlayıcı gövdəyə yaxın maneələri görməz
        body = (np.abs(pts[:, 0]) < ROBOT_HALF_LEN) & (np.abs(pts[:, 1]) < ROBOT_HALF_W)
        keep = (pts[:, 2] > OBS_MIN_H) & (pts[:, 2] < OBS_MAX_H) & ~body
        self.xy = pts[keep, :2]
        # Sets are concatenated LiDAR first, then camera. Points added later
        # must never be treated as station camera returns.
        n_raw = len(lidar_pts) if self.has_lidar else 0
        self.camera_rows = slice(int(np.count_nonzero(keep[:n_raw])), len(self.xy))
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
        self._solid = None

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

    def solid(self):
        """The same without lone points: a thing gives several points close together, noise does not."""
        if self._solid is None:
            o = Obstacles()
            o.has_lidar, o.has_cam, o._cov_ang, o.ground_z = self.has_lidar, self.has_cam, self._cov_ang, self.ground_z
            p = self.xy[(self.xy[:, 0] > 0) & (np.abs(self.xy).max(1) < 2.0)]
            if len(p):
                d = np.hypot(p[:, None, 0] - p[None, :, 0], p[:, None, 1] - p[None, :, 1]) if len(p) < 700 else None
                o.xy = p if d is None else p[((d < 0.12).sum(1) >= 3) | (p[:, 0] < ROBOT_HALF_LEN + 0.25)]   # right at its nose every point counts
            self._solid = o
        return self._solid

    def clear(self, angle):
        key = round(float(angle), 3)
        if key not in self._cache:
            self._cache[key] = float(self.clearance([angle])[0])
        return self._cache[key]

    MIN_SEEN = 300  # sektorda bu qədər LiDAR nöqtəsi yoxdursa, istiqamət "görünmür"

    def add_points(self, xy):
        """Əlavə maneə nöqtələri (məs. yaddaşdan - LiDAR-ın indi görmədiyi tərəflər üçün)."""
        if len(xy):
            self.xy = np.concatenate([self.xy, np.asarray(xy, np.float32)])
            self._cache = {}

    def seen_mask(self, angles):
        """Hər bucaq üçün: o istiqamət (±30°) LiDAR-la görünürmü? (seen()-in sürətli, çoxlu versiyası)"""
        angles = np.asarray(angles, np.float32)
        if self._cov_ang.size == 0:
            return np.zeros(angles.shape, bool)
        hist, _ = np.histogram(self._cov_ang, bins=36, range=(-math.pi, math.pi))   # 10° qutular
        win = sum(np.roll(hist, k) for k in range(-3, 4))                            # ±30° pəncərə
        idx = ((angles + math.pi) / (2 * math.pi) * 36).astype(int) % 36
        return win[idx] >= self.MIN_SEEN

    def seen(self, angle, half=math.radians(30)):
        """Bu istiqamət LiDAR-la kifayət qədər görünürmü?"""
        if self._cov_ang.size == 0:
            return False
        diff = np.abs((self._cov_ang - angle + math.pi) % (2 * math.pi) - math.pi)
        return int((diff < half).sum()) >= self.MIN_SEEN


# =============================================================================
# Təhlükəsizlik süzgəci - BÜTÜN avtonom əmrlər buradan keçir
# =============================================================================
STOP_DIST = 0.15   # gövdə kənarından bu məsafədən yaxın - həmin istiqamətdə hərəkət qadağan


def slow_dist(v):
    """Yavaşlama zonası sürətdən asılıdır: 0.3 m/s -> 0.69 m, 0.8 m/s -> 1.09 m."""
    return STOP_DIST + 0.3 + 0.8 * abs(v)


def speed_factor(clear, v):
    """0..1: maneəyə qədər boş məsafə (clear) və sürətə (v) görə sürət əmsalı."""
    return min(max((clear - STOP_DIST) / (slow_dist(v) - STOP_DIST), 0.0), 1.0)


def rotation_free(obs, direction, angle=0.3):
    """Yerində 'direction' (+1 sola, -1 sağa) tərəfə 'angle' radian dönəndə gövdənin künclərı heç nəyə dəymir?
    Robot +a dönəndə nöqtələr gövdə çərçivəsində -a dönür; ara addımlar da yoxlanılır."""
    if len(obs.xy) == 0:
        return True
    r = np.hypot(obs.xy[:, 0], obs.xy[:, 1])
    p = obs.xy[r < math.hypot(ROBOT_HALF_LEN, ROBOT_HALF_W) + 0.05]
    if len(p) == 0:
        return True
    for a in np.linspace(angle / 3, angle, 3):
        c, s = math.cos(-direction * a), math.sin(-direction * a)
        x, y = c * p[:, 0] - s * p[:, 1], s * p[:, 0] + c * p[:, 1]
        if ((np.abs(x) < ROBOT_HALF_LEN) & (np.abs(y) < ROBOT_HALF_W)).any():
            return False
    return True


def translate_free(obs, angle, dist):
    """Gövdə 'angle' istiqamətində 'dist' m düz sürüşəndə (dönmədən) heç nəyə dəymir? (bütün gövdə süpürülür)"""
    if len(obs.xy) == 0:
        return True
    r = np.hypot(obs.xy[:, 0], obs.xy[:, 1])
    p = obs.xy[r < math.hypot(ROBOT_HALF_LEN, ROBOT_HALF_W) + dist + 0.05]
    if len(p) == 0:
        return True
    for d in np.linspace(dist / 4, dist, 4):
        x, y = p[:, 0] - d * math.cos(angle), p[:, 1] - d * math.sin(angle)
        if ((np.abs(x) < ROBOT_HALF_LEN) & (np.abs(y) < ROBOT_HALF_W)).any():
            return False
    return True


def safety_filter(cmd, obs, keep_arc=False, rear_known=False):
    """keep_arc=True: irəli sürət azaldılanda dönmə də eyni nisbətdə azalır - qövsün forması (planlayıcının
    yoxladığı yol) dəyişmir. False (insan izləmə): dönmə saxlanılır ki, robot hədəfə baxmağa davam etsin.
    rear_known=True: robot öz gəldiyi izlə geri çəkilir - arxa LiDAR-la görünməsə də yol məlumdur
    (arxadakı maneələr yaddaşdan obs-a əlavə olunub və yenə də yoxlanılır)."""
    vx, vy, wz = cmd
    vx0 = vx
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
        k = speed_factor(c, v)
        if k < 1.0:
            notes.append(f"maneə {c:.2f} m")
        return v * k

    # irəli: dönərək gedirsə ~0.6 s sonrakı hərəkət istiqamətində (qövs boyunca) boşluğa baxırıq
    fwd = max(-math.pi / 2, min(math.pi / 2, wz * 0.6))
    if vx > 0:
        vx = limit(vx, fwd)
    elif not rear_known:
        vx = limit(vx, math.pi, need_lidar=True)
    # rear_known: geri qövsu planlayıcı dəqiq gövdə ilə yoxlayıb; burada geniş dəhliz yox, yalnız aşağıdakı
    # gövdə süpürmə yoxlaması (dar keçiddə azca çəp duranda dəhliz divara dəyir və geri çəkilmə kəsilirdi)
    vy = limit(vy, math.pi / 2, True) if vy > 0 else limit(vy, -math.pi / 2, True)
    if keep_arc and vx0 > 0.05:
        wz *= vx / vx0
    # yana/geri: dəhliz yox, bütün gövdənin (künclər də) süpürdüyü sahə yoxlanır
    if vy != 0.0 and not translate_free(obs, math.copysign(math.pi / 2, vy), abs(vy) * 0.6 + 0.05):
        notes.append("yan tərəf dar")
        vy = 0.0
    if vx < 0.0 and not translate_free(obs, math.pi, abs(vx) * 0.6 + 0.05):
        vx = 0.0
    # yerində fırlanma: gövdənin künclərinin süpürdüyü sahədə maneə varsa o tərəfə dönmə qadağandır.
    # (Hərəkət edərkən dönməni burada kəsmirik: qövs boyunca sərbəstliyi planlayıcı yoxlayır; dönməni kəsib
    #  sürəti saxlamaq robotu düz xəttlə məhz döndüyü maneəyə aparardı.)
    if abs(wz) > 0.01 and abs(vx) < 0.05 and not rotation_free(obs, math.copysign(1.0, wz), 0.45):
        notes.append("dönməyə yer yoxdur (künc dəyər)")
        wz = 0.0
    return (vx, vy, wz), notes


def dock_filter(cmd, obs, tag_dist=None, station_clearance=None, side_mapped=False):
    """safety_filter for docking. The only exception: the wall carrying the tag may be approached without the
    usual slowing down (that would stall the robot before the pad). Forward is allowed while the space ahead
    matches the tag's distance; anything clearly nearer than the tag (a leg, a chair) or closer than STOP_DIST
    stops it. Reverse only retraces the way it came (rear_known), the body sweep is still checked."""
    vx, vy, wz = cmd
    if side_mapped and vx == 0 and vy != 0 and obs.has_lidar:
        # Sidestep: one LiDAR scan sees too little to the side. The caller checks the body's path on the map with
        # unknown cells blocking (check_cmd); here anything the sensors see now within the next second stops it.
        a = math.copysign(math.pi / 2, vy)
        if obs.clear(a) < STOP_DIST + 0.10 or not translate_free(obs, a, abs(vy) + 0.05):
            return (0.0, 0.0, 0.0), ["Obstacle %.2f m to the %s" % (obs.clear(a), "left" if vy > 0 else "right")]
        return (0.0, vy, wz), []
    if vx <= 0 or tag_dist is None:
        return safety_filter(cmd, obs, rear_known=True)
    if 0 < abs(vy) <= .125:             # drifting back onto the pad's line while walking in: free beside the body?
        keep = vy if translate_free(obs, math.copysign(math.pi / 2, vy), 0.10) else 0.0
        (_, _, wz), notes = safety_filter((0.0, 0.0, wz), obs)
        vy = keep
    else:
        (_, vy, wz), notes = safety_filter((0.0, vy, wz), obs)
    if not obs.has_lidar and not obs.has_cam:
        return (0.0, 0.0, 0.0), notes
    limit = max(STOP_DIST, 0.6 * tag_dist)
    c = min(obs.clear(0.0), obs.clear(wz * 0.6))
    if c < limit:
        o = obs.solid()                 # single stray points stopped it again and again (2026-12-22 22:28)
        c = min(o.clear(0.0), o.clear(wz * 0.6))
    if c < limit:
        # Never relax the close stop. Only the final aligned approach may
        # distinguish a station edge from an object in the actual travel lane.
        if c >= STOP_DIST and station_clearance is not None and abs(wz) <= .31 and abs(vy) <= .125:
            lane = station_clearance()
            if lane is not None and lane >= limit:
                return (vx, vy, wz), notes + ["Dock edge outside lane (%.2f m)" % c]
        return (0.0, 0.0, 0.0), notes + ["Obstacle %.2f m ahead (limit %.2f m)" % (c, limit)]
    return (vx, vy, wz), notes


# =============================================================================
# Sərbəst gəzinti (Free ride)
# =============================================================================
class Wanderer:
    """
    Təsadüfi gəzinti - dinamik pəncərə (DWA-yə bənzər) planlayıcı.
    Hər addımda ~65 (sürət, dönmə) cütü üçün 2 s-lik qövs simulyasiya olunur; robotun DÜZBUCAQLI gövdəsi
    (künclər də daxil) maneə nöqtələrinə dəyəcəksə qövs atılır. Qalanlar qiymətləndirilir:
    təsadüfi hədəf istiqaməti + maneədən məsafə + sürət - dönmə istiqamətini dəyişmə cəriməsi (titrəməyə qarşı).
    Bu yolla dar keçidlərdən (qapı, dəhliz) keçir, döngələri qövslə alır, yerində dönmə yalnız lazım olanda olur.

    Dalan: robot irəli əmr alıb yerindən tərpənmirsə (Go2-nin öz maneə qaçması da saxlaya bilər), heç bir qövs
    mümkün deyilsə və ya dönmək üçün yer yoxdursa - GƏLDİYİ İZLƏ GERİ çəkilir. L1 LiDAR arxanı görmür, ona görə:
      - son 15 s-də görülmüş maneələr dünya koordinatlarında yadda saxlanılır və arxa kor zonaya əlavə olunur;
      - robotun keçdiyi yol (iz, son 4 m) boş olduğu məlum yerdir - geri yalnız onun üzərilə gedilir.
    """
    HORIZON = 2.0      # s, qövsün uzunluğu
    DT = 0.2           # s, qövs üzərində yoxlama addımı
    ACCEL = 1.0        # m/s², əyləc məsafəsi üçün
    TURN_FREE = 0.9    # s: yerində dönmə ən azı bu qədər sərbəst olmalıdır (robot ~0.3 s ətalətlə dayanır)
    MARGIN = 0.02      # m, gövdəyə əlavə ehtiyat (yerində dönmək üçün ~0.86 m en lazımdır)
    MEM_SEC = 15.0     # s, maneə yaddaşı
    REV_SPEED = 0.15   # m/s, geri çəkilmə sürəti
    STUCK_SEC = 2.0    # s: irəli əmr var, robot tərpənmir -> dalan

    def __init__(self):
        self.goal_yaw = None
        self.next_change = 0.0
        self.mode = "go"          # go | turn
        self.turn_dir = 1.0
        self.last_w = 0.0
        self.stuck_since = None
        self.msg = ""
        self._last_vx = 0.0
        self._flips, self._last_sign = [], 0
        self._spin_dir = 0        # yadda saxlanılan yerində dönmə tərəfi (0 = yoxdur)
        self._spin_until = 0.0
        self._moved = 0.0         # son yerində dönmədən bəri gedilən yol, m
        self._switches = 0        # yerində dönmə tərəfi neçə dəfə dəyişib
        self._shift_until = 0.0
        self._shift_cmd = (0.0, 0.0, 0.0)
        self._last_t = 0.0
        self._goal_t = 0.0
        self._last_cmd_v = 0.0    # son seçilmiş (süzgəcdən keçmiş) irəli sürət
        self._stuck_acc = 0.0     # irəli əmr verilib robot tərpənməyən yığılmış vaxt, s
        self._spin_time = 0.0     # son 0.3 m yerdəyişmədən bəri yerində dönmə vaxtı
        self._no_fwd_until = 0.0  # irəli getmək mümkün olmadığı aşkarlanıb - bu ana qədər irəli yoxdur
        # yaddaş, iz, geri çəkilmə
        self.rear_ok = False      # Controller bunu safety_filter(rear_known=...)-ə ötürür
        self._mem = np.zeros((0, 2), np.float32)
        self._mem_t = np.zeros(0, np.float32)
        self._mem_upd = 0.0
        self._pose_src = None
        self._trail = []          # [(x, y)] dünya koordinatlarında, sonuncu = ən yeni
        self._prev_pos = None
        self._rev = False
        self._rev_t0 = 0.0
        self._rev_backed = 0.0
        self._rev_yaw = 0.0       # dalanın istiqaməti (dünya yaw-u)
        self._rev_blind = False   # iz yox idi - düz geri
        self._rev_prog_t = self._rev_prog_d = 0.0   # geri çəkilmədə son irəliləyiş anı / məsafəsi
        self._ban_until = 0.0     # geri çəkildikdən sonra: dalan istiqamətinə yenidən irəli getmək qadağandır
        self._ban_yaw = 0.0
        self._ban_pos = None

    @staticmethod
    def _points(obs, r_max=3.0, cell=0.05):
        if len(obs.xy) == 0:
            return np.zeros((0, 2), np.float32)
        p = obs.xy[np.hypot(obs.xy[:, 0], obs.xy[:, 1]) < r_max]
        if len(p) == 0:
            return p
        _, idx = np.unique(np.floor(p / cell).astype(np.int32), axis=0, return_index=True)
        return p[idx]

    def _rollout(self, pts, V, W, horizon):
        """Hər namizəd üçün: ilk toqquşma vaxtı (yoxdursa inf) və qövs boyu gövdədən minimum məsafə."""
        n = int(round(horizon / self.DT))
        t = np.arange(1, n + 1, dtype=np.float32) * self.DT                       # (T,)
        th = W[:, None] * t[None]                                                   # (C,T)
        small = np.abs(W) < 1e-3
        Ws = np.where(small, 1.0, W)[:, None]
        X = np.where(small[:, None], V[:, None] * t[None], V[:, None] / Ws * np.sin(th))
        Y = np.where(small[:, None], 0.0, V[:, None] / Ws * (1.0 - np.cos(th)))
        if len(pts) == 0:
            return np.full(len(V), np.inf), np.full(len(V), MAX_R)
        dx = pts[None, None, :, 0] - X[:, :, None]                                   # (C,T,N)
        dy = pts[None, None, :, 1] - Y[:, :, None]
        c, s = np.cos(th)[:, :, None], np.sin(th)[:, :, None]
        bx = np.abs(c * dx + s * dy)
        by = np.abs(-s * dx + c * dy)
        hl, hw = ROBOT_HALF_LEN + self.MARGIN, ROBOT_HALF_W + self.MARGIN
        dist = np.hypot(np.maximum(bx - hl, 0.0), np.maximum(by - hw, 0.0)).min(-1)  # (C,T)
        coll = dist <= 0.0
        first = np.where(coll.any(1), coll.argmax(1), n)                            # ilk toqquşma addımı
        ttc = np.where(first < n, first * self.DT, np.inf)                         # dəyməzdən əvvəlki təhlükəsiz vaxt
        mask = np.arange(n)[None] < np.minimum(first, n)[:, None]
        dmin = np.where(mask, dist, MAX_R).min(1)
        dmin = np.where(first == 0, 0.0, dmin)
        return ttc, dmin

    def _new_goal(self, obs, yaw, now):
        """Təsadüfi hədəf istiqaməti, açıq tərəflərə üstünlük verməklə (dalana doğru hədəf seçməsin)."""
        rel = np.random.uniform(-2.4, 2.4, 8).astype(np.float32)
        clr = np.array([min(obs.clear(round(float(a), 2)), 3.0) if (abs(a) < 2.0 or obs.seen(float(a))) else 1.0
                        for a in rel], np.float32)
        wgt = (clr + 0.1) ** 2
        self.goal_yaw = wrap(yaw + float(np.random.choice(rel, p=wgt / wgt.sum())))
        self.next_change = now + random.uniform(6.0, 15.0)
        self._goal_t = now

    # ------------------------------------------------------------ yaddaş və iz
    def _remember(self, obs, x, y, yaw, now):
        """Hər 0.5 s-də indiki maneə nöqtələrini dünya koordinatlarında yaddaşa yaz (5 sm şəbəkə)."""
        if now - self._mem_upd < 0.5:
            return
        self._mem_upd = now
        c, s = math.cos(yaw), math.sin(yaw)
        p = obs.xy[np.hypot(obs.xy[:, 0], obs.xy[:, 1]) < 3.0] if len(obs.xy) else obs.xy
        w = np.stack([x + c * p[:, 0] - s * p[:, 1], y + s * p[:, 0] + c * p[:, 1]], 1).astype(np.float32)
        mem = np.concatenate([w, self._mem])                       # yenilər əvvəldə
        mt = np.concatenate([np.full(len(w), now, np.float32), self._mem_t])
        keep = (now - mt < self.MEM_SEC) & (np.hypot(mem[:, 0] - x, mem[:, 1] - y) < 4.0)
        mem, mt = mem[keep], mt[keep]
        if len(mem):
            _, idx = np.unique(np.floor(mem / 0.05).astype(np.int32), axis=0, return_index=True)  # ən yenisi qalır
            mem, mt = mem[idx], mt[idx]
        self._mem, self._mem_t = mem, mt

    def _augment(self, obs, x, y, yaw):
        """Yaddaşdakı maneələri LiDAR-ın İNDİ GÖRMƏDİYİ istiqamətlərdə (arxa) obs-a əlavə et.
        Görünən tərəflərdə təzə data əsasdır (yoxsa gedən insanların "kölgəsi" qalardı)."""
        if len(self._mem) == 0:
            return
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = self._mem[:, 0] - x, self._mem[:, 1] - y
        b = np.stack([c * dx + s * dy, -s * dx + c * dy], 1)
        r = np.hypot(b[:, 0], b[:, 1])
        inside = (np.abs(b[:, 0]) < ROBOT_HALF_LEN) & (np.abs(b[:, 1]) < ROBOT_HALF_W)
        b = b[(r < 3.0) & ~inside]
        if len(b):
            unseen = ~obs.seen_mask(np.arctan2(b[:, 1], b[:, 0]))
            obs.add_points(b[unseen])

    def _track(self, x, y):
        """Keçilən yolun izi (hər 10 sm bir nöqtə, son 4 m). Odometriya sıçrayışında iz silinir."""
        if self._prev_pos is not None and math.hypot(x - self._prev_pos[0], y - self._prev_pos[1]) > 0.5:
            self._trail = []
        self._prev_pos = (x, y)
        if self._rev:
            return
        if not self._trail or math.hypot(x - self._trail[-1][0], y - self._trail[-1][1]) >= 0.1:
            self._trail.append((x, y))
            self._trail = self._trail[-40:]

    def _trail_len(self, x, y):
        pts = [(x, y)] + self._trail[::-1]
        return sum(math.hypot(a[0] - b[0], a[1] - b[1]) for a, b in zip(pts, pts[1:]))

    def observe(self, obs, pose, now):
        """Gəzinti bağlı olanda da (joystik/pult) iz və maneə yaddaşı yenilənsin - robotu dalana
        əllə salıb sonra gəzintini açanda da geri çıxa bilsin."""
        if pose is None:
            return
        x, y, pyaw, src = pose
        if src != self._pose_src:
            self._mem, self._mem_t, self._trail, self._pose_src = self._mem[:0], self._mem_t[:0], [], src
        self._remember(obs, x, y, pyaw, now)
        self._track(x, y)

    def reset(self):
        """Planlayıcının vəziyyətini sıfırla, amma iz və maneə yaddaşı qalsın."""
        keep = {k: getattr(self, k) for k in ("_mem", "_mem_t", "_mem_upd", "_pose_src", "_trail", "_prev_pos")}
        self.__init__()
        self.__dict__.update(keep)

    def debug(self):
        """Loq üçün qısa daxili vəziyyət."""
        return {"trail": len(self._trail), "mem": int(len(self._mem)), "rev": self._rev, "blind": self._rev_blind,
                "backed": round(self._rev_backed, 2), "stuck": round(self._stuck_acc, 1),
                "spin": round(self._spin_time, 1), "ban": self._ban_until > self._last_t}

    def busy(self):
        """Geri çəkilir və ya ilişib - bu vaxt təsadüfi fasilə verilməsin."""
        return self._rev or self._stuck_acc > 0.0 or self._spin_time > 1.0

    # ------------------------------------------------------------ geri çəkilmə
    def _start_reverse(self, x, y, yaw, now):
        """Gəldiyi izlə geri çəkilməyə başla (iz ən azı 0.3 m olmalıdır)."""
        while self._trail and math.hypot(self._trail[-1][0] - x, self._trail[-1][1] - y) < 0.15:
            self._trail.pop()
        self._rev_blind = self._trail_len(x, y) < 0.3
        if self._rev_blind:
            # gəldiyi yol məlum deyil (robot əllə gətirilib, odometriya sıfırlanıb): düz geri 0.8 m.
            # Arxa LiDAR-a görünmür - yalnız yaddaşdakı maneələr yoxlanılır, ona görə yavaş.
            c, s_ = math.cos(yaw), math.sin(yaw)
            self._trail = [(x - d * c, y - d * s_) for d in (0.8, 0.7, 0.6, 0.5, 0.4, 0.3, 0.2)]
        self._rev, self._rev_t0, self._rev_backed, self._rev_yaw = True, now, 0.0, yaw
        self._rev_prog_t, self._rev_prog_d = now, 0.0
        self._spin_dir, self._switches, self._spin_time = 0, 0, 0.0
        self.stuck_since = None
        return True

    def _end_reverse(self, obs, yaw, now, x=None, y=None):
        """Geri çəkilmə bitdi: dalandan uzağa yeni hədəf, açıq tərəfə dön.
        Robot 1 m uzaqlaşana (ən çox 20 s) qədər dalan istiqamətinə (±70°) irəli getmək qadağandır -
        əks halda planlayıcı yenə ən açıq görünən yola - dalanın içinə - qayıdır."""
        self._rev = False
        self._ban_yaw, self._ban_until = self._rev_yaw, now + 20.0
        self._ban_pos = (x, y) if x is not None else None
        self.goal_yaw = wrap(self._rev_yaw + math.pi + random.uniform(-0.8, 0.8))
        self.next_change, self._goal_t = now + random.uniform(8.0, 14.0), now
        want = wrap(self.goal_yaw - yaw)
        side = 1 if want >= 0 else -1
        if not rotation_free(obs, side, 0.45) and rotation_free(obs, -side, 0.45):
            side = -side
        self._commit_turn(obs, now, side, 4.0)
        self._no_fwd_until = 0.0

    def _reverse_step(self, obs, pts, x, y, yaw, now):
        if self._prev_rev_pos is not None:
            self._rev_backed += math.hypot(x - self._prev_rev_pos[0], y - self._prev_rev_pos[1])
        self._prev_rev_pos = (x, y)
        if self._rev_backed - self._rev_prog_d >= 0.04:
            self._rev_prog_t, self._rev_prog_d = now, self._rev_backed
        while self._trail and math.hypot(self._trail[-1][0] - x, self._trail[-1][1] - y) < 0.15:
            self._trail.pop()
        # dönməyə yer varmı - planlayıcının ÖZ testi ilə (ehtiyatlı gövdə, ~100° yerində dönmə)
        ttc, _ = self._rollout(pts, np.zeros(2, np.float32), np.array([0.7, -0.7], np.float32), 2.4)
        can_turn = bool((ttc == np.inf).any())
        # dönməyə yer olana qədər geri (ən çox 3 m / 25 s); iz bitərsə və ya geri də getmək olmursa dayan
        if (not self._trail or self._rev_backed >= 3.0 or now - self._rev_t0 > 25.0
                or now - self._rev_prog_t > 3.0       # 3 s-dir geri də tərpənmir (Go2-nin öz maneə qaçması saxlaya bilər)
                or (self._rev_backed >= 0.4 and can_turn)):
            self._end_reverse(obs, yaw, now, x, y)
            return None
        tx, ty = self._trail[-1][0] - x, self._trail[-1][1] - y
        c, s = math.cos(yaw), math.sin(yaw)
        bx, by = c * tx + s * ty, -s * tx + c * ty
        e = wrap(math.atan2(by, bx) - math.pi)            # iz nöqtəsinin arxa istiqamətdən sapması
        w = max(-0.5, min(0.5, 1.2 * e))
        vmax = 0.1 if self._rev_blind else self.REV_SPEED
        v = -vmax if abs(e) < 0.6 else -0.05                # əvvəlcə arxanı izə tərəf çevir
        # geri qövs gövdə ilə yoxlanılır (arxa maneələr yaddaşdan obs-dadır)
        for vv, ww in ((v, w), (v, 0.0), (-0.05, 0.0)):
            ttc, _ = self._rollout(pts, np.array([vv], np.float32), np.array([ww], np.float32), 1.2)
            if ttc[0] == np.inf:
                self.rear_ok = True
                self.msg = ("dalan - yavaşca düz geri çəkilirəm" if self._rev_blind else
                            "dalan - gəldiyim yolla geri çəkilirəm") + f" ({self._rev_backed:.1f} m)"
                return self._out(vv, 0.0, ww)
        self._end_reverse(obs, yaw, now, x, y)              # geri də yol yoxdur
        return None

    _prev_rev_pos = None

    # ------------------------------------------------------------ əsas addım
    def step(self, obs, yaw, speed, now, vel=None, pose=None):
        self.rear_ok = False
        dt = min(max(now - self._last_t, 0.0), 0.5)     # son addımdan bəri vaxt (bütün yollar üçün)
        self._last_t = now
        x = y = None
        if pose is not None:
            x, y, pyaw, src = pose
            if src != self._pose_src:                        # odometriya mənbəyi dəyişdi - köhnə yaddaş yararsızdır
                self._mem, self._mem_t, self._trail, self._pose_src = self._mem[:0], self._mem_t[:0], [], src
            self._remember(obs, x, y, pyaw, now)
            self._augment(obs, x, y, pyaw)
            self._track(x, y)
            yaw = pyaw
        elif self._rev:
            self._rev = False
        if self.goal_yaw is None or now > self.next_change:
            self._new_goal(obs, yaw, now)
        want = wrap(self.goal_yaw - yaw)
        # hədəf yaxındakı maneəyə dirənirsə (dalan) - yenisini seç (ən çox 2 s-də bir)
        if now - self._goal_t > 2.0 and abs(want) < 2.0 and obs.clear(round(want, 2)) < 0.8:
            self._new_goal(obs, yaw, now)
            want = wrap(self.goal_yaw - yaw)
        horizon = max(self.HORIZON, 1.2 / max(speed, 0.1))   # ən azı 1.2 m irəli bax
        # yalnız bu müddətdə çatıla bilən radiusdakı nöqtələr lazımdır (hesablama Jetson-da 2x azalır)
        pts = self._points(obs, r_max=speed * horizon + 0.6)

        if self._rev:
            out = self._reverse_step(obs, pts, x, y, yaw, now)
            if out is not None:
                return out
        else:
            self._prev_rev_pos = None

        # "cib"dən çıxmaq: yerində hər iki tərəfə dönmək məhduddur -> açıq tərəfə 15-20 sm sürüş
        if now < self._shift_until:
            self.msg = "dönməyə yer azdır - yana/irəli sürüşürəm"
            return self._out(*self._shift_cmd)
        wz_max = 0.5 + 0.7 * speed

        # ilişib qalma: irəli əmr verilir, robot tərpənmir (maneə, Go2-nin öz maneə qaçması, sürüşkən yer) ->
        # dalan sayılır: gəldiyi yolla geri çəkil; iz yoxdursa bir müddət irəli getməyi qadağan et
        # (vaxt yığılır: irəli əmr verilib robot tərpənmədikcə artır, yalnız robot həqiqətən yeriyəndə sıfırlanır -
        #  küy səbəbindən əmr həddin ətrafında titrəsə də sayğac sıfırlanmır)
        if vel is not None and abs(vel[0]) >= 0.04:
            self._stuck_acc = 0.0
        elif vel is not None and self._last_cmd_v > 0.02:
            self._stuck_acc += dt
        self.stuck_since = (now - self._stuck_acc) if self._stuck_acc > 0 else None
        if self._stuck_acc > self.STUCK_SEC:
            self._stuck_acc = 0.0
            self.stuck_since = None
            if x is not None and self._start_reverse(x, y, yaw, now):
                out = self._reverse_step(obs, pts, x, y, yaw, now)
                if out is not None:
                    return out
            self._no_fwd_until = now + 4.0
            self._commit_turn(obs, now, None, 4.0)

        vs = speed * np.array([0.0, 0.25, 0.5, 0.75, 1.0], np.float32)
        ws = np.linspace(-wz_max, wz_max, 13).astype(np.float32)
        V, W = [a.ravel() for a in np.meshgrid(vs, ws)]
        # Hər namizədi təhlükəsizlik süzgəcindən keçmiş halı ilə qiymətləndiririk (planlayıcı ilə süzgəc
        # razılaşmasa robot donub qalır). Qaytarılan isə ORİJİNAL əmrdir: Controller onu süzgəcdən keçirəndə
        # məhz burada qiymətləndirilən əmr alınır (iki dəfə azaldılmır).
        V0, W0 = V, W
        filt = np.array([safety_filter((float(v), 0.0, float(w)), obs, keep_arc=True)[0] for v, w in zip(V0, W0)],
                        np.float32)
        V, W = filt[:, 0], filt[:, 2]
        ttc, dmin = self._rollout(pts, V, W, horizon)
        idle = (V < 0.02) & (np.abs(W) < 0.05)            # süzgəcdən sonra yerində durmaq - gəzinti deyil

        # icazəli: əyləc məsafəsi + ehtiyat toqquşmaya qədərki yoldan qısadır; yerində dönmə ən azı TURN_FREE s sərbəst
        travel = V * np.minimum(ttc, horizon)
        brake = V * V / (2 * self.ACCEL) + 0.15
        ok = np.where(V > 0.02, (ttc == np.inf) | (travel >= brake), ttc >= self.TURN_FREE) & ~idle
        # Yerində dönmə tərəfi "yapışqandır": robot 0.4 m uzaqlaşana (və ya 5 s dönməyənə) qədər
        # bütün yerində dönmələr eyni tərəfə olur. Yalnız o tərəf fiziki bağlıdırsa dəyişir.
        if self._moved > 0.4 or now > self._spin_until:
            self._spin_dir = 0
            self._switches = 0
        if self._spin_dir:
            same = ok & ((V > 0.02) | (np.sign(W) == self._spin_dir))
            if same.any():
                ok = same
        if now < self._no_fwd_until:
            ok &= V <= 0.02                                   # irəli getmək olmur (yoxlanılıb) - yalnız dönmə
        if now < self._ban_until:
            if self._ban_pos is not None and x is not None and \
                    math.hypot(x - self._ban_pos[0], y - self._ban_pos[1]) > 1.0:
                self._ban_until = 0.0                         # dalandan kifayət qədər uzaqlaşdı
            else:
                hd = np.abs(np.vectorize(wrap)(yaw + np.clip(W, -math.pi, math.pi) - self._ban_yaw))
                ok &= (V <= 0.02) | (hd > 1.2)                # dalana tərəf irəli yox - əvvəlcə dön

        # dalan: heç bir hərəkət yoxdur və ya çoxdan yerində fırlanır, yer dəyişmir -> geri çəkil
        dead = (not ok.any()) or (self._spin_time > 6.0)
        if dead and x is not None and self._start_reverse(x, y, yaw, now):
            out = self._reverse_step(obs, pts, x, y, yaw, now)
            if out is not None:
                return out
        if not ok.any():
            return self._unwedge(obs)

        # Qiymət:
        #   prog  - 2 s-də həqiqətən nə qədər yol gedə bilər (maneəyə doğru sürünmək "irəliləmə" sayılmır)
        #   head  - 1 s sonra baxacağı istiqamətin təsadüfi hədəfə yaxınlığı (irəliləmə ilə çəkilir)
        #   open  - 1 s sonra baxacağı istiqamətdə boş məsafə (yerində dönəndə açıq tərəfə dönsün)
        #   dmin  - qövs boyu maneədən məsafə;  flip - dönmə tərəfini dəyişmək cərimə (titrəməyə qarşı)
        prog = np.minimum(travel, speed * horizon) / max(speed * horizon, 1e-3)
        th1 = np.clip(W * 1.0, -math.pi, math.pi)
        head = np.abs(np.vectorize(wrap)(want - th1)) / math.pi
        opn = np.array([min(obs.clear(round(float(a), 2)), 2.0) / 2.0 for a in th1], np.float32)
        score = (0.8 * prog + 0.7 * (1.0 - head) * (0.3 + 0.7 * prog)
                 + 0.4 * np.minimum(dmin, 0.8) / 0.8 + 0.5 * opn)
        flip = (np.abs(W) > 0.3) & (abs(self.last_w) > 0.3) & (np.sign(W) != np.sign(self.last_w))
        score -= 0.5 * flip
        score[~ok] = -1e9
        i = int(np.argmax(score))
        v, w = float(V[i]), float(W[i])
        out_v, out_w = float(V0[i]), float(W0[i])

        # yalnız yerində dönmək olur: dönmə tərəfini yadda saxla (titrəməsin), tam sürətlə dön
        if v < 0.02:
            if not self._spin_dir or np.sign(w) not in (0, self._spin_dir):
                if self._spin_dir:
                    self._switches += 1          # o tərəf bağlandı - dönmə tərəfi dəyişir
                    if self._switches >= 2:      # iki dəfə dəyişdi, yer dəyişmədi -> dalan: geri, olmasa sürüş
                        if x is not None and self._start_reverse(x, y, yaw, now):
                            out = self._reverse_step(obs, pts, x, y, yaw, now)
                            if out is not None:
                                return out
                        self._start_shift(obs, now)
                        return self._out(*self._shift_cmd)
                self._spin_dir = int(np.sign(w)) if abs(w) > 0.05 else self._open_side(obs)
            self.turn_dir = self._spin_dir
            self._spin_until, self._moved = now + 5.0, 0.0
            alt = ok & (V0 == 0) & (np.sign(W) == self.turn_dir)
            if alt.any():
                j = int(np.argmax(np.where(alt, np.abs(W), -1)))
                out_v, out_w, w = 0.0, float(W0[j]), float(W[j])
            v = 0.0
            self.msg = "yol axtarıram (fırlanıram)"
        else:
            self.mode = "go"
            self.msg = f"gəzirəm, istiqamət {math.degrees(w * 1.0):+.0f}°"

        # təhlükəsizlik toru: yerində (az sürətlə) 4 s-də 4+ dəfə sol<->sağ -> 3 s yalnız bir tərəfə dönmək.
        # Yeriyərkən kiçik düzəlişlər (±0.2 rad/s) titrəmə sayılmır.
        sg = (1 if w > 0.3 else (-1 if w < -0.3 else 0)) if v < 0.25 * speed + 1e-6 else 0
        if sg and self._last_sign and sg != self._last_sign:
            self._flips = [t for t in self._flips if now - t < 4.0] + [now]
            if len(self._flips) >= 4:
                self._commit_turn(obs, now, None, 3.0)
        if sg:
            self._last_sign = sg
        self.last_w = w
        self._moved += max(v, 0.0) * dt
        self._spin_time = self._spin_time + dt if v < 0.02 else (0.0 if self._moved > 0.3 else self._spin_time)
        r = self._out(out_v, 0.0, out_w)
        self._last_cmd_v = v          # süzgəcdən sonrakı (həqiqətən göndəriləcək) irəli sürət
        return r

    def _start_shift(self, obs, now):
        """Ən açıq tərəfə (irəli / sol / sağ / görünürsə geri) qısa sürüşmə."""
        best, best_c = None, STOP_DIST + 0.08
        for ang in (0.0, math.pi / 2, -math.pi / 2, math.pi):
            if ang != 0.0 and not obs.seen(ang):
                continue
            if not translate_free(obs, ang, 0.22):
                continue
            c = obs.clear(ang)
            if c > best_c:
                best, best_c = ang, c
        self._switches = 0
        self._spin_dir = 0
        if best is None:
            self._shift_cmd, self._shift_until = (0.0, 0.0, 0.0), now + 0.5
            return
        self._shift_cmd = (0.15 * math.cos(best), 0.15 * math.sin(best), 0.0)
        self._shift_until = now + 1.2

    @staticmethod
    def _open_side(obs):
        left = obs.clearance(np.radians(np.arange(30, 181, 15))).mean()
        right = obs.clearance(np.radians(np.arange(-180, -29, 15))).mean()
        return 1 if left >= right else -1

    def _commit_turn(self, obs, now, direction, hold):
        """Qəti yerində dönmə: 'hold' saniyə ərzində yalnız bir tərəfə (titrəmə/ilişmə halında)."""
        self._spin_dir = int(direction) if direction else self._open_side(obs)
        self.turn_dir = self._spin_dir
        self._spin_until, self._moved = now + hold, 0.0
        self._flips, self._last_sign = [], 0
        self.stuck_since = None

    def _unwedge(self, obs):
        """Heç bir qövs təhlükəsiz deyil (künclər dəyir): azca irəli və ya geri çəkil ki, yer açılsın."""
        if obs.clear(0.0) > STOP_DIST + 0.05:
            self.msg = "sıxdır - azca irəli"
            return self._out(0.1, 0.0, 0.0)
        if obs.seen(math.pi) and obs.clear(math.pi) > STOP_DIST + 0.05:
            self.msg = "sıxdır - azca geri"
            return self._out(-0.1, 0.0, 0.0)
        self.msg = "sıxışmışam - pultla çıxarın"
        return self._out(0.0, 0.0, 0.0)

    def _out(self, vx, vy, wz):
        self._last_vx = vx
        self._last_cmd_v = vx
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
