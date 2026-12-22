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


# steps: ("do", action, seconds) · ("body", (roll, pitch, yaw), seconds) · ("sound", start of the name)
LEVEL = ("body", (0.0, 0.0, 0.0), 0.8)


def wiggle(seconds, roll=0.18):
    return [("body", (roll if k % 2 else -roll, 0.0, 0.0), 0.35) for k in range(int(seconds / 0.35))] + [LEVEL]


def party(dance):
    steps = [("sound", "party"), ("do", "hello", 5.0)] + wiggle(2.0) + [("do", "stretch", 6.0), ("do", "heart", 8.0)] + wiggle(2.0)
    return steps + ([("do", "dance", 25.0)] if dance else []) + [("sound", "happy")]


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
                self.until = now + s[2]
                break
        return out
