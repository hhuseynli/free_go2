"""The robot's name is Neo. Text -> command, and walking to the person who called. Computes only; no motion from here.

The text comes from any speech-to-text program:  POST /api/voice {"text": "Neo, stretch"}. On the robot: ears.py.
"""
import math
import re
import unicodedata

NAMES = ("neo", "nio", "neyo", "нео", "нэо", "нио")
NOT_NAME = ("motor", "мотор", "robot", "робот")      # words that start like this: "Neo Motors" is not a call
LISTEN_S = 8.0         # s: after "Neo" alone the next words count as a command
NEGATIONS = ("not", "don't", "dont", "never", "не")

PHRASES = {
    "stop": ("stop", "freeze", "halt", "стоп", "стой", "остановись", "dayan", "dur"),
    "come": ("come here", "come to me", "come", "иди сюда", "сюда", "ко мне", "подойди", "подойди ко мне", "bura gəl", "gəl bura",
             "buraya gəl", "yanıma gəl", "gəl"),
    "stretch": ("stretch", "потянись", "gərin", "gərnəş", "dartın", "dartıl"),
    "hello": ("hello", "hi", "say hello", "say hi", "wave", "give me your paw", "give me a paw", "give paw", "привет", "поздоровайся", "дай лапу",
              "salam", "salam ver", "pəncə ver"),
    "sit": ("sit", "sit down", "lie down", "down", "сидеть", "сядь", "ложись", "лежать", "otur", "uzan"),
    "stand": ("stand", "stand up", "get up", "встань", "вставай", "встать", "qalx", "ayağa qalx", "ayağa dur"),
    "dance": ("dance", "танцуй", "потанцуй", "станцуй", "rəqs et", "rəqs elə", "rəqs", "oyna"),
    "party": ("party", "party time", "let's party", "вечеринка", "давай праздновать", "şənlik", "şənlənək"),
    "heart": ("heart", "show heart", "show me a heart", "i love you", "покажи сердце", "сердечко", "люблю тебя", "ürək göstər", "səni sevirəm"),
    "walk": ("walk", "go for a walk", "go walk", "walk around", "patrol", "explore", "гуляй", "гулять", "иди гуляй", "погуляй", "gəz", "get gəz"),
    "charge": ("go charge", "charge", "go home", "go to your place", "заряжайся", "иди заряжаться", "на зарядку", "зарядка", "домой", "иди домой", "место",
               "evə get", "şarj ol", "yerinə get"),
    "undock": ("get off the charger", "leave the charger", "слезай с зарядки", "уйди с зарядки", "şarjdan düş", "şarjdan çıx"),
    "card": ("card", "give a card", "give me a card", "give card", "карту", "дай карту", "карточку", "карточка", "дай карточку", "визитку",
             "дай визитку", "kart ver", "kart", "vizitka ver", "vizitka"),
    "speak": ("speak", "bark", "голос", "hür", "səs ver"),
    "play": ("play", "let's play", "play with me", "play a game", "поиграем", "давай играть", "давай поиграем", "oynayaq", "gəl oynayaq", "mənimlə oyna", "oyun"),
    "follow": ("follow me", "follow", "за мной", "следуй за мной", "ardımca gəl", "arxamca gəl"),
}


def words(text):
    """Lower case, no accents, no punctuation - the same for what is heard and for the phrases above."""
    t = unicodedata.normalize("NFKD", text.replace("İ", "i").lower().replace("’", "'"))
    t = "".join(c for c in t if not unicodedata.combining(c)).replace("ı", "i").replace("ə", "e")
    return re.findall(r"[^\W_]+(?:'[^\W_]+)?", t)


_PHRASES = sorted(((words(p), cmd) for cmd, ps in PHRASES.items() for p in ps), key=lambda q: -len(q[0]))
_NAMES, _NO = ({words(w)[0] for w in q} for q in (NAMES, NEGATIONS))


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


# ---- by sound: the speech-to-text mixes alphabets ("Idi suda", "Neo kom hir", "Neokart ver", "Мео, стой")
_CYR = dict(zip("абвгдеёжзийклмнопрстуфхцчшщъыьэюя",
                "a b v g d e o s z i i k l m n o p r s t u f h s s s s _ i _ e iu ia".replace("_", "-").split()))
_SAME = {"b": "p", "d": "t", "g": "k", "q": "k", "z": "s", "c": "s", "j": "s", "w": "v", "y": "i", "e": "i", "x": "h", "-": ""}
_GREET = {words(w)[0] for w in ("hey", "ey", "ay", "ei", "эй", "ай", "хэй", "хей", "ok", "okay")}
_FILL = {w for t in ("please", "пожалуйста", "zəhmət olmasa", "bir az", "elə", "ele", "ilə", "сделай", "давай", "для нас", "mənə", "мне",
                     "can", "could", "yourself", "now", "ka", "ка") for w in words(t)}
_NAME = ("nio", "mio", "niu", "nia", "niil", "nil", "nion", "mion", "lio")    # what "Neo" turns into, folded. Not "но", "ну", "now":
#                                                                       "ну, сядь" is what people say to each other


def fold(ws):
    """Words -> how they sound, roughly: one alphabet, no difference between b/p, d/t, g/k, z/s, e/i; nothing doubled."""
    t = "".join(ws).replace("sh", "s").replace("ch", "s").replace("ck", "k").replace("ph", "f").replace("ts", "s")
    t = "".join(_SAME.get(c, c) for c in "".join(_CYR.get(c, c) for c in t))
    return re.sub(r"(.)\1+", r"\1", t)


def _dist(p, t):
    """Fewest changes that turn p into some piece of t -> (changes, end of the piece)."""
    row = [0] * (len(t) + 1)
    for i, a in enumerate(p, 1):
        new = [i]
        for j, b in enumerate(t, 1):
            new.append(min(row[j - 1] + (0 if a == b else 0.6 if a in "aiou" and b in "aiou" else 1), row[j] + 1, new[-1] + 1))
        row = new
    j = min(range(len(row)), key=lambda k: (row[k], k))
    return row[j], j


_SOUNDS = sorted({(fold(p), cmd) for p, cmd in _PHRASES}, key=lambda q: -len(q[0]))


def _sounds_like(rest, spare):
    """The command this sounds like, or None. spare: letters besides the command that are allowed."""
    best = None
    for p, cmd in _SOUNDS:
        off = _dist(p, rest)[0]
        if off > (0 if len(p) <= 3 else 0.6 if len(p) <= 4 else 0.24 * len(p)) or len(rest) - len(p) > (spare if len(p) > 3 else min(spare, 1)):
            continue
        score = len(p) - 2.5 * off
        if best is None or score > best[0]:
            best = (score, cmd)
    return best[1] if best else None


def _by_sound(ws, called):
    """-> (command or None, was it spoken to)."""
    ws = [w for w in ws if w not in _GREET]
    if not ws or any(w.startswith(NOT_NAME) for w in ws[:3]) or ws[0] in _NO:
        return None, False
    if called:
        return _sounds_like(_core(ws), 6), True
    for n in range(1, min(3, len(ws)) + 1):                            # the name may come in pieces: "Ne o"
        if fold(ws[:n]) in _NAME:
            cmd = _sounds_like(_core(ws[n:]), 5)
            if cmd or not ws[n:]:
                return cmd, True
    if len(ws) > 1 and fold(ws[-1:]) in _NAME:                         # "I love you, Neo"
        cmd = _sounds_like(_core(ws[:-1]), 1)
        if cmd:
            return cmd, True
    t = _core(ws)                                                      # or be glued to the command: "Neokart ver"
    if t.startswith("nio"):
        cmd = _sounds_like(t[3:], 1) or _sounds_like(t[2:], 0)
        if cmd:
            return cmd, True
    return None, False


def _core(ws):
    return fold([w for w in ws if w not in _FILL])


def _parse_one(text, called):
    """-> (command or None, was it spoken to, how sure)."""
    ws = words(text)
    at = [i for i, w in enumerate(ws) if w in _NAMES and not (i + 1 < len(ws) and ws[i + 1].startswith(NOT_NAME))]
    if not at and not called:
        if len(ws) <= 2 and (find(ws) == "stop" or fold(ws) in [p for p, c in _SOUNDS if c == "stop" and len(p) > 3]):
            return "stop", True, 2
        return _by_sound(ws, False) + (1,)
    rest = [w for i, w in enumerate(ws) if i not in at and w not in _GREET]
    cmd, sure = find(ws[at[0] + 1:] if at else ws) or find(rest), 2       # "Neo, sit" before "sit, Neo"
    if cmd is None and rest:
        cmd, sure = _sounds_like(_core(rest), 7), 1
    elif cmd not in (None, "stop"):
        cmd = _sounds_like(_core(rest), 1) or cmd                 # all of it is a better match: "arkamca gəl" is not just "gəl"
    if cmd != "stop" and _NO & set(rest):
        cmd = None
    return cmd, True, sure


def certain(text, called=False):
    """Word for word a command with the name: listening again in another language would not change it."""
    cmd, me, sure = _parse_one(text, called)
    return bool(cmd and me and sure >= 2)


def parse(text, called=False):
    """-> (command or None, was it spoken to). called: somebody said just "Neo" a moment ago.
    text: what was heard, or a list: the same words heard as different languages, the best guess first.
    "Stop" alone works without the name: stopping once too often does no harm."""
    got = [_parse_one(t, called) for t in ([text] if isinstance(text, str) else text)]
    votes = {}
    for cmd, _, sure in got:
        if cmd:
            votes[cmd] = votes.get(cmd, 0) + sure
    if votes:
        return "stop" if "stop" in votes else max(votes, key=votes.get), True          # equal: the first one
    return None, any(q[1] for q in got)


def _walking():
    """Only needed to walk to somebody. ears.py wants just the words, and runs with another numpy than scipy expects."""
    global homing, Follower
    import homing
    from nav import Follower


class Come:
    """Walk to whoever called. look (standing, the picture is blurred while turning) -> turn a step -> ... -> go -> done | failed."""
    LOOK_S, STEP, TURN = 1.0, math.radians(40), 0.5
    KEEP_M, NEAR_M = 1.2, 1.45
    LIMIT_S, LOST_S = 60.0, 1.5
    BLOCKED_S = 1.5              # something is in the way: go round it on the map

    def __init__(self, now, yaw, bearing=None):
        _walking()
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
            # It keeps the spot it is walking to: choosing the nearest one again and again made it circle (a near one does not count)
            self.path = self.path and homing.route(grid, pose, [self.path[-1]], now) or homing.route(grid, pose, ring, now)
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
