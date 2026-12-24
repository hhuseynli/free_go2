"""Watches the 12 leg motors. Computes only.

2026-12-23: the Go2 switched its own motors off ("winding overheating", front right thigh) and sank to the floor. Shortly after,
that sensor said 51 deg C: the winding inside is hotter than what we can read. So the limits below are close to normal
working temperatures (walking and docking that evening: thigh and calf 48, hip 53). They come from that one time: compare them with the "temp" column of the black box and correct them.
The hips sit next to the warm computers and read 49 after five minutes of lying down: they get 8 deg more.
"""
NAMES = tuple("%s %s" % (leg, joint) for leg in ("front right", "front left", "rear right", "rear left") for joint in ("hip", "thigh", "calf"))
HOT = 52.0               # thigh and calf, deg C: lie down
WARM = 2.0               # this much below: no tricks any more
COOL = 5.0               # this much below: fit again
HIP = 8.0
SANK = 5.0               # it went down by itself: from this much below the limit it was the heat
HOLD_S = 3.0             # one odd reading is not heat
MIN_REST_S = 300.0       # the sensor sinks sooner than the winding


class Heat:
    def __init__(self, hot=HOT):
        self.limit, self.state, self.since, self.hot_t = hot, "ok", None, -1e9
        self.max, self.name, self.over = None, "", None      # over: deg above (+) or below (-) the limit, of the worst motor

    def update(self, now, temps, sank=False, winding=False):
        """temps: 12 numbers or None (no fresh data: it stays what it was). sank: it went down without having been told to.
        winding: the Go2 itself reports an overheated winding: hot, whatever the sensor says.
        -> the new state when it changed, else None."""
        ok = temps is not None and len(temps) >= 12
        if ok:
            self.over, i = max((t - self.limit - (HIP if k % 3 == 0 else 0), k) for k, t in enumerate(temps[:12]))
            self.max, self.name = temps[i], NAMES[i]
        if winding:
            self.hot_t = now                                      # the five minutes begin when it is over
            if self.state != "hot":
                return self._to("hot", now)
        if self.over is None:
            return None
        if sank and self.over >= -SANK and self.state != "hot":
            return self._to("hot", now)
        if not ok:
            return None
        want = "hot" if self.over >= 0 else "warm" if self.over >= -WARM else "ok" if self.over <= -COOL else self.state
        if self.state == "hot" and (want == "warm" or now - self.hot_t < MIN_REST_S):
            want = "hot"                                      # until it is really cool
        if want == self.state:
            self.since = None
            return None
        self.since = self.since if self.since is not None else now
        return self._to(want, now) if now - self.since >= HOLD_S else None

    def _to(self, state, now):
        self.state, self.since = state, None
        if state == "hot":
            self.hot_t = now
        return state

    def json(self):
        return {"state": self.state, "max": self.max, "name": self.name}
