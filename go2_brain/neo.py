"""The robot's name is Neo. Text -> command, and walking to the person who called. Computes only; no motion from here.

The text comes from any speech-to-text program:  POST /api/voice {"text": "Neo, stretch"}
"""
import math
import re
import unicodedata

import homing
from nav import Follower

NAMES = ("neo", "nio", "neyo", "нео", "нэо", "нио")
NOT_NAME = ("motors", "motor", "моторс", "моторз", "robots", "robotics", "роботс")      # "Neo Motors" is not a call
NEGATIONS = ("not", "don't", "dont", "never", "не")

PHRASES = {
    "stop": ("stop", "freeze", "halt", "стоп", "стой", "остановись", "dayan", "dur"),
    "come": ("come here", "come to me", "come", "иди сюда", "ко мне", "подойди", "bura gəl", "yanıma gəl", "gəl"),
    "stretch": ("stretch", "потянись", "gərin", "gərnəş"),
    "hello": ("hello", "hi", "say hello", "say hi", "wave", "give me your paw", "give paw", "привет", "поздоровайся", "дай лапу",
              "salam", "salam ver", "pəncə ver"),
    "sit": ("sit", "sit down", "lie down", "down", "сидеть", "сядь", "ложись", "лежать", "otur", "uzan"),
    "stand": ("stand", "stand up", "get up", "встань", "вставай", "встать", "qalx", "ayağa qalx", "ayağa dur"),
    "dance": ("dance", "танцуй", "потанцуй", "станцуй", "rəqs et", "rəqs elə", "oyna"),
    "party": ("party", "party time", "let's party", "вечеринка", "давай праздновать", "şənlik", "şənlənək"),
    "heart": ("heart", "show heart", "i love you", "покажи сердце", "сердечко", "люблю тебя", "ürək göstər", "səni sevirəm"),
    "walk": ("walk", "go for a walk", "go walk", "walk around", "patrol", "explore", "гуляй", "иди гуляй", "погуляй", "gəz", "get gəz"),
    "charge": ("go charge", "charge", "go home", "go to your place", "заряжайся", "иди заряжаться", "домой", "место",
               "evə get", "şarj ol", "yerinə get"),
    "card": ("card", "give a card", "give me a card", "give card", "карту", "дай карту", "карточку", "дай карточку", "визитку",
             "дай визитку", "kart ver", "vizitka ver"),
    "speak": ("speak", "bark", "голос", "hür", "səs ver"),
    "follow": ("follow me", "follow", "за мной", "следуй за мной", "ardımca gəl", "arxamca gəl"),
}


def words(text):
    """Lower case, no accents, no punctuation - the same for what is heard and for the phrases above."""
    t = unicodedata.normalize("NFKD", text.replace("İ", "i").lower().replace("’", "'"))
    t = "".join(c for c in t if not unicodedata.combining(c)).replace("ı", "i").replace("ə", "e")
    return re.findall(r"[^\W_]+(?:'[^\W_]+)?", t)


_PHRASES = sorted(((words(p), cmd) for cmd, ps in PHRASES.items() for p in ps), key=lambda q: -len(q[0]))
_NAMES, _NOT_NAME, _NO = ({words(w)[0] for w in q} for q in (NAMES, NOT_NAME, NEGATIONS))


def find(ws):
    """The longest phrase in these words; of equally long ones the first said."""
    best = None
    for p, cmd in _PHRASES:
        if best is not None and len(p) < best[0]:
            break
        for i in range(len(ws) - len(p) + 1):
            if ws[i:i + len(p)] == p and (best is None or i < best[1]):
                best = (len(p), i, cmd)
    return best[2] if best else None


def parse(text, called=False):
    """-> (command or None, was it spoken to). called: somebody said just "Neo" a moment ago.
    "Stop" alone works without the name: stopping once too often does no harm."""
    ws = words(text)
    at = [i for i, w in enumerate(ws) if w in _NAMES and not (i + 1 < len(ws) and ws[i + 1] in _NOT_NAME)]
    if not at and not called:
        return ("stop", True) if len(ws) <= 2 and find(ws) == "stop" else (None, False)
    rest = [w for i, w in enumerate(ws) if i not in at]
    cmd = find(ws[at[0] + 1:] if at else ws) or find(rest)       # "Neo, sit" before "sit, Neo"
    if cmd != "stop" and _NO & set(rest):
        cmd = None
    return cmd, True


class Come:
    """Walk to whoever called. look (standing, the picture is blurred while turning) -> turn a step -> ... -> go -> done | failed."""
    LOOK_S, STEP, TURN = 1.0, math.radians(40), 0.5
    KEEP_M, NEAR_M = 1.2, 1.45
    LIMIT_S, LOST_S = 60.0, 1.5
    BLOCKED_S = 1.5              # something is in the way: go round it on the map

    def __init__(self, now, yaw, bearing=None):
        self.began = self.since = self.seen_t = now
        self.phase, self.result, self.info = "look", "", "Looking for you"
        self.turned, self.hits, self.near_t = 0.0, 0, None
        self.last_yaw = yaw
        self.left = 0.0
        if bearing is not None and abs(bearing) > math.radians(20):     # the microphone array knows the side: turn there first
            self.phase, self.left = "turn", bearing
        self.dir = -1.0 if self.left < 0 else 1.0
        self.follower = Follower(self.KEEP_M)
        self.person = None           # (x, y) on the map, from the last sighting
        self.blocked_t, self.path, self.plan_t = None, [], -1e9

    def active(self):
        return self.phase not in ("done", "failed")

    def end(self, phase, why):
        self.phase, self.result, self.info = phase, why, why
        return "stop"

    def sent(self, now, wanted, cmd):
        """What the obstacle check left of the command."""
        if self.phase != "go" or wanted == "stop" or wanted[0] < 0.1 or cmd[0] > 0.12:
            self.blocked_t = None
        else:
            self.blocked_t = self.blocked_t or now
            if now - self.blocked_t > self.BLOCKED_S and self.person is not None:
                self.phase, self.since, self.path, self.plan_t = "around", now, [], -1e9

    def around(self, now, grid, gw, view, pose, speed, vel):
        """Phase around: over the map to a free spot near the person, then look for them from there."""
        px, py = self.person
        self.info = "Going round something"
        if now - self.began > self.LIMIT_S:
            return self.end("failed", "Could not get to you")
        if now - self.plan_t > 2.0:
            self.plan_t = now
            ring = [(px + q * math.cos(a), py + q * math.sin(a)) for q in (1.2, 1.5) for a in (k * math.pi / 8 for k in range(16))]
            ring.sort(key=lambda c: math.hypot(c[0] - pose[0], c[1] - pose[1]))
            ring = [c for c in ring if math.hypot(c[0] - pose[0], c[1] - pose[1]) > 0.5]
            self.path = homing.route(grid, pose, ring, now)
        if not self.path:
            return self.end("failed", "No way to you")
        end = self.path[-1]
        if math.hypot(end[0] - pose[0], end[1] - pose[1]) < 0.3:
            gw.reset()
            self.last_yaw = pose[2]
            self.left = homing.wrap(math.atan2(py - pose[1], px - pose[0]) - pose[2])
            self.dir = -1.0 if self.left < 0 else 1.0
            self.phase, self.since, self.turned, self.blocked_t = "turn", now, 0.0, None
            return "stop"
        near = min(range(len(self.path)), key=lambda i: math.hypot(self.path[i][0] - pose[0], self.path[i][1] - pose[1]))
        gw.fixed, way = end, 0.0
        for a, b in zip(self.path[near:], self.path[near + 1:]):
            way += math.hypot(b[0] - a[0], b[1] - a[1])
            if way >= homing.Homing.CARROT:
                gw.fixed = b
                break
        return gw.step(view, pose, speed, now, vel)

    def step(self, now, yaw, person, speed, pose=None):
        """person: (angle rad, + = left; distance m or None) or None -> (vx, vy, wz) or "stop"."""
        d = math.atan2(math.sin(yaw - self.last_yaw), math.cos(yaw - self.last_yaw))
        self.last_yaw = yaw
        if now - self.began > self.LIMIT_S:
            return self.end("failed", "Could not get to you")
        if self.phase == "turn":
            self.left -= d
            self.turned += abs(d)
            if self.dir * self.left <= math.radians(8) or now - self.since > 8.0:
                self.phase, self.since, self.hits = "look", now, 0
                return "stop"
            return 0.0, 0.0, self.dir * self.TURN
        if self.phase == "look":
            self.info = "Looking for you"
            self.hits = self.hits + 1 if person is not None else 0
            if self.hits >= 3:
                self.phase, self.seen_t, self.near_t = "go", now, None
            elif now - self.since >= self.LOOK_S and not self.hits:
                if self.turned >= 2 * math.pi:
                    return self.end("failed", "I cannot see anybody")
                self.phase, self.since, self.left = "turn", now, self.dir * self.STEP
            return "stop"
        if person is None:
            if now - self.seen_t > self.LOST_S:
                self.phase, self.since, self.hits, self.turned = "look", now, 0, 0.0
            return "stop"
        self.seen_t = now
        ang, dist = person
        if pose is not None and dist is not None:
            self.person = (pose[0] + dist * math.cos(pose[2] + ang), pose[1] + dist * math.sin(pose[2] + ang))
        self.info = "Coming" + ("" if dist is None else " · %.1f m" % dist)
        if dist is not None and dist < self.NEAR_M and abs(ang) < math.radians(20):
            self.near_t = self.near_t or now
            if now - self.near_t > 0.5:
                return self.end("done", "Here I am")
            return "stop"
        self.near_t = None
        vx, _, wz = self.follower.step(ang, dist, speed)
        vx = max(vx, 0.0)
        if vx < 0.05:
            if abs(ang) < math.radians(12):
                return "stop"
            return 0.0, 0.0, math.copysign(max(abs(wz), self.TURN), ang)       # less barely turns the Go2
        return max(vx, 0.18), 0.0, wz
