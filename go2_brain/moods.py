"""Moods, idle habits and party mode. Computes only; wander.py sends the actions, body poses and sounds."""
import math
import random


class Mood:
    """sleepy: battery low · excited: a card was just taken · curious: somebody new · calm."""
    SLEEPY_SOC, EXCITED_S, CURIOUS_S = 35, 60.0, 30.0
    SPEED = {"sleepy": 0.7, "excited": 1.2}
    MIN_SPEED = 0.2              # slower commands barely move the Go2

    def __init__(self):
        self.excited_until = self.curious_until = -1e9
        self.name = "calm"

    def card_taken(self, now):
        self.excited_until = now + self.EXCITED_S

    def met(self, now):
        self.curious_until = now + self.CURIOUS_S

    def update(self, now, soc, charging):
        tired = isinstance(soc, (int, float)) and charging is not True and soc <= (self.SLEEPY_SOC + 2 if self.name == "sleepy" else self.SLEEPY_SOC)
        self.name = ("excited" if now < self.excited_until else "sleepy" if tired else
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


def party(dance):
    """On the beat of the music, which is over after 20 s: just before the heart."""
    steps = [("sound", "party"), ("do", "hello", 5.0)] + side_to_side(8) + up_and_down(8) + [LEVEL, ("cross", True, 4.0), ("do", "balancestand", 0.8)]
    return steps + crazy(8) + [LEVEL, ("do", "heart", 8.0)] + ([("do", "dance", 25.0)] if dance else []) + [("sound", "happy")]


HABITS = {
    "look around": [("body", (0.0, -0.1, 0.35), 1.6), ("body", (0.0, -0.1, -0.35), 1.8), LEVEL],
    "tilt the head": [("sound", "curious"), ("body", (0.22, -0.15, 0.1), 1.5), LEVEL],
    "stretch": [("sound", "idle"), ("do", "stretch", 6.0)],
    "sit": [("do", "sitdown", 7.0), ("do", "situp", 3.0), ("do", "balancestand", 1.0)],
}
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
        self.sitting = False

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
            if s[0] == "do":
                self.sitting = s[1] == "sitdown"
            if s[0] != "sound":
                late = now - self.until              # the loop runs at 10 Hz: without this it falls behind the beat
                self.until = now + s[2] - (late if s[0] == "body" and 0 <= late < 0.15 else 0.0)
                break
        return out
