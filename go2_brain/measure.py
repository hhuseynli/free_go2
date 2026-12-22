"""Measures how this Go2 really moves: short moves in front of the dock tag, standing still before and after each.
Computes only: wander.py sends the motion through check_cmd, and STOP, remote or joystick end it. About 4 minutes.

Walk it to 1.6 m in front of the tag, facing it, off the pad, 60 cm free on both sides (it must have seen the floor behind it). Every move is undone by the next one.
report() turns the result into the numbers sim_office.py needs. The ruler is the LiDAR odometry: good to a few mm over
seconds. The tag, seen while standing still, is kept in the file to compare. Twisted by more than 6 deg it turns back.
"""
import json
import math
import os
import time
from statistics import median

STILL_S, LOOK_S = 1.0, 1.5
MOVES = [("walk", (v, 0., 0.), s) for s in (1.0, 2.0) for v in (.25, -.25)] * 2 \
    + [("slow", (v, 0., 0.), 2.0) for v in (.18, -.18)] \
    + [("side", (0., v, 0.), s) for s in (1.0, 1.5, 2.5) for v in (.25, -.25)] * 2 \
    + [("turn", (0., 0., w), s) for s in (.8, 1.4) for w in (.5, -.5)] * 2 \
    + [("stand", (0., 0., 0.), 20.0)]


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Measure:
    def __init__(self, now, log=print, path=None):
        self.log, self.path = log, path
        self.k, self.phase, self.since = 0, "look", now
        self.see, self.odo, self.before, self.res, self.ran = [], [], None, [], 0.
        self.start, self.squares, self.turn, self.turn_s = None, 0, 0., 0.
        self.result, self.last = "", now
        self.cut, self.sum = 0, 0.

    def active(self):
        return self.phase not in ("done", "failed")

    def name(self):
        return "%s %d" % (MOVES[min(self.k, len(MOVES) - 1)][0], self.k)

    def fail(self, why):
        if self.active():
            self.phase, self.result = "failed", why
            self.log("[measure] stopped: " + why)
        return "stop"

    def step(self, now, tag, raw, sent=None):
        """tag: (D, l, yaw deg) or None, raw: odometry pose, sent: what the safety check let through last time.
        -> command or "stop"."""
        dt, self.last = min(now - self.last, .3), now
        if raw is None or now - self.since > 25 + MOVES[self.k][2]:
            return self.fail("no position" if raw is None else "cannot see the tag")
        name, cmd, secs = MOVES[self.k]
        if self.phase == "move":
            if sent is not None and any(cmd):
                i = max(range(3), key=lambda q: abs(cmd[q]))
                self.sum += sent[i] / cmd[i] * dt
                self.cut += sent[i] / cmd[i] < .7
            if self.cut > 3:
                return self.fail("no room for '%s' - put it back in the middle, 1.6 m from the tag" % name)
            self.ran += dt
            if self.ran < secs:
                return cmd
            self.phase, self.since, self.see, self.odo = "look", now, [], []
            return "stop"
        if self.phase == "square":
            self.ran += dt
            if self.ran < self.turn_s:
                return 0., 0., self.turn
            self.phase, self.since, self.see, self.odo, self.before = "look", now, [], [], None
            return "stop"
        if now - self.since < STILL_S:                                       # still swaying
            return "stop"
        self.odo.append(tuple(raw[:3]))
        if tag is not None and all(map(math.isfinite, tag)) and (not self.see or self.see[-1] != tuple(tag)):
            self.see.append(tuple(tag))
        if now - self.since < STILL_S + LOOK_S or self.start is None and len(self.see) < 6:
            return "stop"
        here = [median(q[i] for q in self.see) for i in range(3)] if len(self.see) >= 4 else None, self.odo[len(self.odo) // 2]
        if self.start is None:
            t = here[0]
            if not (1.1 < t[0] < 2.2 and abs(t[1]) < .3 and abs(t[2]) < 12):
                return self.fail("start 1.6 m from the tag, straight in front (now %.2f m, %.0f cm beside, %.0f deg)" % (t[0], 100 * abs(t[1]), t[2]))
            self.start = here[1][2] + math.radians(t[2])                      # heading square to the tag
        if self.before is not None:
            k = self.sum / self.ran if any(cmd) and self.ran else 1.              # the safety check may have slowed it a little
            self.res.append(dict(move=name, cmd=[c * k for c in cmd], secs=secs, tag0=self.before[0], tag1=here[0], odo0=self.before[1], odo1=here[1]))
            self.k += 1
        if self.k == len(MOVES):
            self.phase, self.result = "done", "Measured %d moves" % len(self.res)
            self._save()
            return "stop"
        self.since, self.ran, self.sum, self.cut = now, 0., 0., 0
        off = wrap(self.start - here[1][2])
        if abs(off) > math.radians(6) and self.squares < 25 and MOVES[self.k][0] != "turn":
            self.squares += 1
            self.phase, self.turn, self.turn_s = "square", math.copysign(.5, off), .35 + abs(off) / .4
            return 0., 0., self.turn
        self.before, self.phase = here, "move"
        return MOVES[self.k][1]

    def _save(self):
        for line in report(self.res):
            self.log("[measure] " + line)
        if self.path:
            os.makedirs(os.path.dirname(self.path), exist_ok=True)
            with open(self.path, "w") as f:
                json.dump(self.res, f)
            self.log("[measure] saved: " + self.path)


def did(m):
    """(forward, left m, turned left deg) as the body stood at the start."""
    (x0, y0, a0), (x1, y1, a1) = m["odo0"], m["odo1"]
    c, s = math.cos(a0), math.sin(a0)
    return c * (x1 - x0) + s * (y1 - y0), -s * (x1 - x0) + c * (y1 - y0), math.degrees(wrap(a1 - a0))


def line(v):
    """Least squares y = gain * (x - lag)."""
    n, mx, my = len(v), sum(x for x, _ in v) / len(v), sum(y for _, y in v) / len(v)
    g = sum((x - mx) * (y - my) for x, y in v) / max(sum((x - mx) ** 2 for x, _ in v), 1e-9)
    return g, mx - my / g if abs(g) > 1e-6 else 0.


def report(res):
    out = []
    pick = lambda n, i, k: [(m["secs"], did(m)[k] / m["cmd"][i]) for m in res if m["move"] == n]
    for n, i, k, what, u in (("walk", 0, 0, "walking", 1.), ("side", 1, 1, "sidestep", 1.), ("turn", 2, 2, "turning", 180 / math.pi)):
        v = [(s, q / u) for s, q in pick(n, i, k)]
        if len(v) > 3:
            g, lag = line(v)
            out.append("%s: %.0f%% of the asked speed, after %.2f s" % (what, 100 * g, lag))
    for n in ("walk", "side"):
        v = [did(m)[2] / m["secs"] * (1 if n == "walk" else -math.copysign(1, m["cmd"][1])) for m in res if m["move"] == n]
        if v:
            out.append("%s: turns %+.1f deg/s by itself%s" % (n, median(v), "" if n == "walk" else ", away from where it goes"))
    for m in res:
        if m["move"] == "stand":
            a, b = m["odo0"], m["odo1"]
            out.append("standing %.0f s: odometry moved %.1f cm, turned %+.2f deg" % (m["secs"], 100 * math.hypot(b[0] - a[0], b[1] - a[1]), math.degrees(b[2] - a[2])))
    e = [did(m)[2] - (m["tag0"][2] - m["tag1"][2]) for m in res if m["tag0"] and m["tag1"] and m["move"] != "stand"]
    if len(e) > 5:
        out.append("tag angle against odometry: %.1f deg apart per move" % median(map(abs, e)))
    return out
