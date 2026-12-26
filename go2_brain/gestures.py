"""What somebody does with the arms, out of the body points of the camera. Computes only: no picture is kept, only the last two seconds of numbers.

Left and right are Neo's own, as in a mirror: a hand on his left side of the picture is "left", whoever's hand it is and however the person stands."""
import math

SURE = .4                 # certainty of a body point
NOSE, SHOULDERS, ELBOWS, WRISTS = 0, (5, 6), (7, 8), (9, 10)


def read(p, t):
    """p: a person of the pose detector. t: when the picture was taken.
    -> {"t", "left", "right": is that hand up, "swing": {side: how far beside the shoulder the hand is}} or None: no shoulder in sight."""
    k = p["kp"]
    sure = [float(k[i][2]) > SURE for i in range(11)]
    arms = [j for j in (0, 1) if sure[SHOULDERS[j]]]
    if not arms:
        return None
    dist = lambda a, b: math.hypot(float(k[a][0] - k[b][0]), float(k[a][1] - k[b][1]))  # noqa: E731
    size = dist(5, 6) if len(arms) == 2 else 0.                             # about 0.35 m; from the side only the upper arm tells the size
    size = max([size] + [dist(SHOULDERS[j], ELBOWS[j]) for j in arms if sure[ELBOWS[j]]])
    if size < 6:                                                            # pixels: too far away to tell
        return None
    middle = sum(float(k[SHOULDERS[j]][0]) for j in arms) / len(arms) if len(arms) == 2 else float(k[NOSE][0]) if sure[NOSE] else None
    out = {"t": t, "left": False, "right": False, "swing": {}}
    for j in arms:
        w, s = WRISTS[j], SHOULDERS[j]
        if not sure[w] or middle is None:
            continue
        x = float(k[s][0]) if abs(float(k[s][0]) - middle) > .15 * size else float(k[w][0])
        side = "left" if x < middle else "right"
        up = float(k[s][1] - k[w][1]) / size                                # above the shoulder
        if up > .35:
            out[side] = True
        if up > -.3 and (not sure[ELBOWS[j]] or k[w][1] < k[ELBOWS[j]][1]):
            out["swing"][side] = float(k[w][0] - k[s][0]) / size
    out["open"] = len(arms) == 2 and middle is not None and _open(k, sure, size, middle)
    return out


def _open(k, sure, size, middle):
    """Both hands held out, below the shoulders: forearms forward (in the picture the hand is about at the elbow) or sideways. Hanging arms, crossed
    arms, hands on the hips or together in front (a phone) are none of that."""
    at = []
    for j in (0, 1):
        s, e, w = SHOULDERS[j], ELBOWS[j], WRISTS[j]
        if not (sure[e] and sure[w]):
            return False
        way = 1. if float(k[s][0]) > middle else -1.                        # outwards
        below, drop = float(k[w][1] - k[s][1]) / size, float(k[w][1] - k[e][1]) / size
        if not .0 < below < 1.3 or drop > .35 or way * float(k[w][0] - k[e][0]) / size < -.3:
            return False
        at.append(way * float(k[w][0] - middle) / size)
    return min(at) > .3 and sum(at) > .9


def join(top, front):
    """The same person in both cameras. The one that looks up often sees shoulders but no hands: that is not "hands down" when the other one sees a hand."""
    if top is None or front is None:
        return front if top is None else top
    best = front if front["swing"] and not top["swing"] else top
    up = any(q["left"] or q["right"] for q in (top, front))
    held = not up and bool(top.get("open") or front.get("open"))
    return best if held == bool(best.get("open")) else dict(best, open=held)


def sign(hands):
    return None if hands is None else "up" if hands["left"] and hands["right"] else "left" if hands["left"] else "right" if hands["right"] else None


class Signs:
    """The sign somebody holds: "left", "right", "up" or None. One odd picture is no sign, one missing picture ends none."""
    HOLD_S, LOST_S = .3, .8

    def __init__(self):
        self.now, self.since = None, -1e9                 # what counts, and since when it is shown
        self.new, self.new_t = None, -1e9
        self.t, self.fresh = None, -1e9                   # the last picture with somebody in it
        self.seen = False                                 # None means: arms down. Not: nobody in the picture

    def look(self, now, hands):
        if hands is None or hands["t"] == self.t:
            if now - self.fresh > self.LOST_S:
                self.now = self.new = None
                self.seen = False
            return self.now
        self.t, self.fresh, s = hands["t"], now, sign(hands)
        if s != self.new:
            self.new, self.new_t = s, now
        elif now - self.new_t >= self.HOLD_S:
            self.since = self.new_t if s != self.now else self.since
            self.now, self.seen = s, True
        return self.now


class Open:
    """Two open hands held out for a second."""
    HOLD_S, GAP_S = 1.0, .5                               # GAP_S: a picture that shows it differently does not end it

    def __init__(self):
        self.t, self.since, self.last = None, None, -1e9

    def look(self, now, hands):
        """-> True as long as they are held out, from HOLD_S on."""
        if hands is not None and hands["t"] != self.t:
            self.t = hands["t"]
            if hands["left"] or hands["right"]:           # up is a greeting or a game
                self.since = None
            elif hands.get("open"):
                self.since, self.last = now if self.since is None else self.since, now
        if self.since is not None and now - self.last > self.GAP_S:
            self.since = None
        return self.since is not None and self.last - self.since >= self.HOLD_S


class Wave:
    """Waving: the hand goes from side to side beside the shoulder, three times within two seconds."""
    LONG_S, WIDE, TIMES = 2.2, .4, 3                      # WIDE: in shoulder widths, about 14 cm
    FIRST_S, MAYBE_S, WAIT_S = 1.0, .8, 2.6

    def __init__(self):
        self.clear()

    def clear(self):
        self.seen, self.raw, self.t = {"left": [], "right": []}, dict.fromkeys(("left", "right"), (-1e9, 0.)), None
        self.swung_t = self.up_t = self.hand_t = -1e9

    def _swings(self, seen):
        """[time of each swing, when it is wide enough]"""
        out, way, end = [], 0, seen[0][1]
        for t, x in seen[1:]:
            if way and (x - end) * way > 0:
                end = x
            elif abs(x - end) >= self.WIDE:
                way, end = 1 if x > end else -1, x
                out.append(t)
        return out

    def look(self, now, hands):
        """-> True when somebody waves, once."""
        if hands is None or hands["t"] == self.t:
            return False
        self.t = hands["t"]
        if hands["swing"]:
            self.up_t, self.hand_t = now if now - self.hand_t > self.MAYBE_S else self.up_t, now
        for side, seen in self.seen.items():
            if side in hands["swing"]:
                x = hands["swing"][side]
                seen.append((now, (x + self.raw[side][1]) / 2 if now - self.raw[side][0] < .15 else x))      # many pictures a second: less noise
                self.raw[side] = now, x
            seen[:] = [q for q in seen if now - q[0] < self.LONG_S]
            swings = self._swings(seen) if len(seen) > 1 else []
            if swings:
                self.swung_t = max(self.swung_t, swings[-1])
            if len(swings) >= self.TIMES:
                self.clear()
                return True
        return False

    def maybe(self, now):
        """A hand has just come up, or it moves: it may become a wave, so nobody is greeted yet. Not for long."""
        return now - self.up_t < (self.WAIT_S if now - self.swung_t < self.MAYBE_S else self.FIRST_S)
