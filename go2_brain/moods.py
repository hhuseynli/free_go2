"""Moods, idle habits and party mode. Computes only; wander.py sends the actions, body poses and sounds."""
import math
import random


class Mood:
    """sleepy: battery low · excited: a card was just taken · curious: somebody new · calm."""
    SLEEPY_SOC, EXCITED_S, CURIOUS_S = 35, 60.0, 30.0
    SPEED = {"sleepy": 0.7, "excited": 1.2}
    MIN_SPEED = 0.2              # slower commands barely move the Go2
    FADE_S = 75.0                # excitement: after so long about a third is left
    LIVELY, HIGH = 0.4, 0.7      # of 1
    GAIN = {"called": 0.1, "met": 0.2, "play": 0.3, "card": 0.35, "party": 0.6}

    def __init__(self):
        self.excited_until = self.curious_until = -1e9
        self.name = "calm"
        self.level = self.rest = 0.0        # excitement now, and what it sinks to
        self.last = None

    def excite(self, what):
        self.level = min(self.level + self.GAIN[what], 1.0)

    def word(self):
        return "Sleepy" if self.name == "sleepy" else "Excited" if self.level >= self.HIGH or self.name == "excited" else "Lively" if self.level >= self.LIVELY else "Calm"

    def card_taken(self, now):
        self.excited_until = now + self.EXCITED_S
        self.excite("card")

    def met(self, now):
        self.curious_until = now + self.CURIOUS_S
        self.excite("met")

    def update(self, now, soc, charging):
        tired = isinstance(soc, (int, float)) and charging is not True and soc <= (self.SLEEPY_SOC + 2 if self.name == "sleepy" else self.SLEEPY_SOC)
        self.rest = 0.05 if tired else 0.1 + 0.002 * soc if isinstance(soc, (int, float)) else 0.2       # a full battery: 0.3
        self.level = self.rest + (self.level - self.rest) * math.exp(-max(now - self.last, 0.0) / self.FADE_S) if self.last is not None else self.rest
        self.last = now
        self.name = ("excited" if now < self.excited_until or self.level >= self.HIGH and not tired else "sleepy" if tired else
                     "curious" if now < self.curious_until else "calm")
        return self.name

    def speed(self, v, top):
        return min(max(v * self.SPEED.get(self.name, 1.0), min(v, self.MIN_SPEED)), top)


MORNING, EVENING = (5 * 60, 11 * 60), (18 * 60, 24 * 60)        # minutes since midnight: "Sabahiniz xeyir", "Axsaminiz xeyir"


def in_time(name, minute):
    """hi_morning..., hi_evening...: only at that time of the day, where he works. Every other sound: always."""
    for start, (a, b) in (("hi_morning", MORNING), ("hi_evening", EVENING)):
        if name.lower().startswith(start):
            return a <= minute < b
    return True


# steps: ("do", action, seconds) · ("body", (roll, pitch, yaw), seconds) · ("sound", start of the name)
#        ("cross", True, seconds): the cross step, a gait that goes on until it is switched off; the caller does that, whatever happens
LEVEL = ("body", (0.0, 0.0, 0.0), 0.8)


def wiggle(seconds, roll=0.18):
    return [("body", (roll if k % 2 else -roll, 0.0, 0.0), 0.35) for k in range(int(seconds / 0.35))] + [LEVEL]


BEAT = 60 / 124              # s, of our party tune
SIDE, NOD, TURN = 0.45, 0.35, 0.30       # rad: how far he leans in the party. The Go2 takes up to 0.75


def side_to_side(n):
    return [("body", (SIDE if k % 2 else -SIDE, 0.0, 0.0), BEAT) for k in range(n)]


def up_and_down(n):
    return [("body", (0.0, NOD if k % 2 else -NOD, 0.0), BEAT) for k in range(n)]


def crazy(n):
    """Everything at once: from corner to corner, and the nose goes round."""
    corners = ((-1, -1, -1), (1, 1, 1), (1, -1, 1), (-1, 1, -1))
    return [("body", (.8 * SIDE * r, .8 * NOD * p, TURN * y), BEAT) for r, p, y in (corners[k % 4] for k in range(n))]


def dance(n):
    """Our own dances. The two that the Go2 brings along take no STOP: he went on for up to 14 s (2026-12-28), so nothing starts them any more."""
    if n == 1:
        return side_to_side(8) + crazy(8) + up_and_down(8) + crazy(8) + [LEVEL]
    swing = [("body", (SIDE * s, 0.0, TURN * s), 2 * BEAT) for s in (-1, 1) * 4]
    return swing + up_and_down(8) + crazy(12) + swing + crazy(8) + [LEVEL]


DANCES = {"dance": [("sound", "party")] + dance(1), "dance2": [("sound", "party")] + dance(2)}        # the buttons in the app


def party(demo):
    """On the beat of the music. That plays until the last move is over, then comes a happy sound (wander.py)."""
    steps = [("sound", "party"), ("do", "hello", 5.0)] + side_to_side(8) + up_and_down(8) + [LEVEL, ("cross", True, 4.0), ("do", "balancestand", 0.8)]
    return steps + crazy(8) + [LEVEL, ("do", "heart", 8.0)] + ([("do", "balancestand", 1.0)] + dance(1) if demo else [])


# What the app offers. secs: about how long, room: m around his middle, colours: change every so many beats, flash: ms or None.
READY_ROOM = 0.8             # m around his middle, set by the owner on 2026-12-25: 0.42 to turn + 0.35 that he may wander off, as for the cross step
MODES = {
    "classic": {"title": "Classic", "secs": 35, "room": 0.8, "colours": ("purple", "cyan", "green", "yellow"), "beats": 4, "flash": None},
    "disco": {"title": "Disco", "secs": 25, "room": READY_ROOM, "colours": ("red", "blue", "yellow", "purple", "green", "cyan"), "beats": 4, "flash": 500},
    "show": {"title": "Show", "secs": 45, "room": READY_ROOM, "colours": ("blue", "white", "purple"), "beats": 8, "flash": None},
    "chill": {"title": "Chill", "secs": 25, "room": 0.8, "colours": ("cyan", "blue"), "beats": 8, "flash": None},
}


def party_steps(mode, demo=False):
    if mode == "classic":
        return party(demo)
    if mode == "disco":
        return [("sound", "party")] + side_to_side(8) + dance(1) + crazy(8) + [LEVEL]
    if mode == "show":
        return [("sound", "party"), ("do", "hello", 5.0)] + up_and_down(4) + dance(2) + [("do", "heart", 8.0)]
    if mode == "chill":
        slow = [("body", (0.25 if k % 2 else -0.25, 0.0, 0.0), 2 * BEAT) for k in range(8)]
        return [("sound", "party")] + slow + [LEVEL, ("do", "stretch", 6.0), ("do", "heart", 8.0)]
    raise ValueError("Unknown party: %s" % mode)


# single gestures for the app: only his body moves, his feet stay
# Asked for in the app: big, and each pose long enough to get there. 14 deg for 0.45 s looked like nothing (the owner, 2026-12-25).
# rad; the Go2 takes up to 0.75. Nose down no more than 0.45: that is weight on the front legs.
GESTURES = {
    "nod": [("sound", "yes")] + [("body", (0.0, p, 0.0), 0.7) for p in (0.42, -0.35) * 3] + [LEVEL],
    "shake": [("sound", "no")] + [("body", (r, 0.0, y), 0.6) for r, y in ((0.12, 0.5), (-0.12, -0.5)) * 3] + [LEVEL],
    "wiggle": [("sound", "happy")] + [("body", (r, 0.0, y), 0.55) for r, y in ((0.42, 0.25), (-0.42, -0.25)) * 4] + [LEVEL],
    "bow": [("sound", "hi_2"), ("body", (0.0, -0.25, 0.0), 0.7), ("body", (0.0, 0.45, 0.0), 2.4), LEVEL],
    "look": [("sound", "curious"), ("body", (0.0, -0.25, 0.5), 1.7), ("body", (0.0, -0.25, -0.5), 2.2), ("body", (0.0, -0.4, 0.0), 1.2), LEVEL],
    "tilt": [("sound", "curious"), ("body", (0.45, -0.2, 0.15), 1.6), ("body", (-0.45, -0.2, -0.15), 1.9), LEVEL],
}

HABITS = {
    "look around": [("body", (0.0, -0.1, 0.35), 1.6), ("body", (0.0, -0.1, -0.35), 1.8), LEVEL],
    "tilt the head": [("sound", "curious"), ("body", (0.22, -0.15, 0.1), 1.5), LEVEL],
    "stretch": [("sound", "idle"), ("do", "stretch", 6.0)],
    "sit": [("do", "sitdown", 7.0), ("do", "situp", 3.0), ("do", "balancestand", 1.0)],
}
GESTURES["sitdog"] = HABITS["sit"]
LIKES = {"sleepy": ("sit", "stretch"), "excited": ("look around", "tilt the head"), "curious": ("tilt the head", "look around")}


class Idle:
    """When to do one of the habits: wandering, and nobody close for a while."""
    EVERY_S, ALONE_S = (45.0, 100.0), 8.0

    def __init__(self, now, rnd=random):
        self.rnd, self.last, self.seen_t = rnd, None, now
        self.next_t = now + rnd.uniform(*self.EVERY_S)

    def pick(self, now, people, mood):
        if people:
            self.seen_t = now
        if now < self.next_t or now - self.seen_t < self.ALONE_S:
            return None
        self.next_t = now + self.rnd.uniform(*self.EVERY_S)
        names = [n for n in LIKES.get(mood, tuple(HABITS)) if n != self.last] or list(HABITS)
        self.last = self.rnd.choice(names)
        return self.last


class Show:
    """Plays steps one after another. step() -> list of things to do now: ("do", name), ("body", pose), ("sound", kind)."""

    def __init__(self, now, name, steps):
        self.name, self.steps, self.i, self.until = name, steps, 0, now
        self.sitting, self.secs = False, 0.0                      # secs: of the step he is at
        self.asked_lean, self.lean, self.yaw0 = [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], None      # rad, most he should and did: for the log
        self.mode, self.light_t, self.light_n = None, now, 0      # a party: one of MODES
        self.asked = name == "party"          # somebody pressed a button: people in front of him do not end it

    def light(self, now):
        """-> (colour, seconds, flash) when it is time for the next one, else None"""
        if self.mode is None or now < self.light_t or not self.active():
            return None
        m = MODES[self.mode]
        secs, self.light_n = m["beats"] * BEAT, self.light_n + 1
        self.light_t = now + secs
        return m["colours"][(self.light_n - 1) % len(m["colours"])], secs + 0.5, m["flash"]

    def felt(self, rpy):
        """How far he really leans, from his own balance sensor."""
        self.yaw0 = rpy[2] if self.yaw0 is None else self.yaw0
        for k, v in enumerate((rpy[0], rpy[1], math.remainder(rpy[2] - self.yaw0, 2 * math.pi))):
            self.lean[k] = max(self.lean[k], abs(v))

    def posing(self):
        return 0 < self.i <= len(self.steps) and self.steps[self.i - 1][0] == "body"

    def active(self):
        return self.i < len(self.steps) or self.until > -math.inf

    def end(self):
        self.i, self.until = len(self.steps), -math.inf

    def skip(self, now):
        """The robot did not accept the action."""
        self.until = now

    def step(self, now):
        out = []
        while now >= self.until:
            if self.i >= len(self.steps):
                self.end()
                break
            s = self.steps[self.i]
            self.i += 1
            out.append(s[:2])
            if s[0] == "body":
                self.asked_lean = [max(m, abs(v)) for m, v in zip(self.asked_lean, s[1])]
            if s[0] == "do":
                self.sitting = s[1] == "sitdown"
            if s[0] != "sound":
                self.secs = s[2]
                late = now - self.until              # the loop runs at 10 Hz: without this it falls behind the beat
                self.until = now + s[2] - (late if s[0] == "body" and 0 <= late < 0.15 else 0.0)
                break
        return out
