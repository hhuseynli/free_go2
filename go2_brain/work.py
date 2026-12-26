"""When Neo works by himself: "manual" (only when somebody tells him to) or "auto" (between two times of the day, the rest of the
day on the charger). Kept in work.json, set in the app. Computes only; wander.py sends the motion."""
import json
import os
import re
import time

HERE = os.path.dirname(os.path.abspath(__file__))
PATH = os.path.join(HERE, "work.json")
DEFAULT = {"mode": "manual", "from": "10:00", "to": "19:00", "tz": 240}       # tz: minutes ahead of UTC. The Go2's own clock is set to Shanghai


def minutes(text):
    m = re.match(r"^([01]?\d|2[0-3]):([0-5]\d)$", str(text))
    if m is None:
        raise ValueError("A time looks like 10:00")
    return int(m.group(1)) * 60 + int(m.group(2))


class Work:
    def __init__(self, path=PATH):
        self.path, self.set = path, dict(DEFAULT)              # path None: nothing is kept (simulator)
        self.hold, self.why = 0.0, ""                          # until then (time.time()) he does not start by himself; "stop" or "parked". Kept over a restart
        try:
            with open(path) as f:
                d = json.load(f)
            self.change(d, save=False)
            self.hold, self.why = float(d.get("hold", 0)), str(d.get("why", ""))
        except (OSError, ValueError, TypeError, AttributeError, OverflowError):
            pass
        self.extra = False           # asked to walk outside the hours
        self.begin = False           # the working time has begun and he is not out yet
        self.last_in = None
        self.try_t = -1e9

    def change(self, new, save=True):
        s = dict(self.set, **{k: new[k] for k in DEFAULT if k in new})
        if s["mode"] not in ("manual", "auto"):
            raise ValueError("Unknown mode")
        a, b = minutes(s["from"]), minutes(s["to"])
        if a == b:
            raise ValueError("Start and end are the same time")
        s["from"], s["to"] = "%02d:%02d" % divmod(a, 60), "%02d:%02d" % divmod(b, 60)
        try:
            s["tz"] = int(s["tz"])
        except (OverflowError, TypeError):
            raise ValueError("Unknown time zone")
        if not -720 <= s["tz"] <= 840:
            raise ValueError("Unknown time zone")
        fresh = s["mode"] == "auto" and self.set["mode"] != "auto"
        self.set = s
        if save:
            if fresh:                                          # switched on by a person: from now on
                self.hold, self.why, self.extra, self.last_in = 0.0, "", False, None
            elif self.hold:                                    # other times: STOP still counts, until the new beginning
                self.hold = self.next_start()
            self._save()

    def _save(self):
        if self.path is None:
            return
        tmp = self.path + ".tmp"
        with open(tmp, "w") as f:
            json.dump(dict(self.set, hold=self.hold, why=self.why), f)
        os.replace(tmp, self.path)

    def _hold(self, until, why):
        self.hold, self.why = until, why
        try:
            self._save()
        except OSError:                                        # a full disk must not get in the way of STOP
            pass

    def next_start(self, t=None):
        t = time.time() if t is None else t
        return (t // 60 + ((minutes(self.set["from"]) - self.clock(t)) % 1440 or 1440)) * 60.0

    def held(self, t=None):
        return (time.time() if t is None else t) < self.hold

    @property
    def paused(self):
        return self.held() and self.why == "stop"

    def clock(self, t=None):
        """Minutes since midnight where he works."""
        return int(((time.time() if t is None else t) // 60 + self.set["tz"]) % 1440)

    def inside(self, t=None):
        a, b, n = minutes(self.set["from"]), minutes(self.set["to"]), self.clock(t)
        return a <= n < b if a < b else n >= a or n < b            # over midnight too

    def pause(self, t=None):
        """STOP: until the next working time, or until somebody asks him to walk."""
        self.extra = self.begin = False
        self._hold(self.next_start(t), "stop")

    def asked(self):
        """Somebody pressed "Let him live"."""
        self.extra, self.begin = not self.inside(), False
        self._hold(0.0, "")

    def parked(self, t=None):
        """Somebody sent him to the charger: he stays there until the next working time."""
        self.begin = False
        self._hold(self.next_start(t), "parked")

    def off(self, t=None):
        """Automatic, and not working now: on the charger he stays there."""
        return self.set["mode"] == "auto" and not self.inside(t) and not self.extra

    def step(self, now, roam, on_charger, busy, t=None):
        """-> "start" (let him off the charger), "home" (his work is over), or None. It never starts him anywhere but on the charger."""
        if self.set["mode"] != "auto":
            self.last_in = None
            return None
        inside = self.inside(t)
        if inside != self.last_in:
            if self.last_in is not None and inside:
                self.extra = False
            self.last_in, self.try_t, self.begin = inside, -1e9, inside and not self.held(t)
        if busy or now - self.try_t < 60.0:
            return None
        if self.begin and on_charger and not self.held(t):
            self.begin = False
            return "start"
        if not inside and roam and not self.extra and not on_charger:
            self.try_t = now
            return "home"
        return None

    def status(self, t=None):
        n = self.clock(t)
        return dict(self.set, inside=self.inside(t), paused=self.paused, parked=self.held() and self.why == "parked", now="%02d:%02d" % divmod(n, 60))
