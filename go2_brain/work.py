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
        self.path, self.set = path, dict(DEFAULT)
        try:
            with open(path) as f:
                self.change(json.load(f), save=False)
        except (OSError, ValueError, TypeError, AttributeError):
            pass
        self.paused = None           # after STOP: the end of this working time, seconds; he starts again after that, or when asked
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
        s["tz"] = int(s["tz"])
        if not -720 <= s["tz"] <= 840:
            raise ValueError("Unknown time zone")
        self.set = s
        if save:
            tmp = self.path + ".tmp"
            with open(tmp, "w") as f:
                json.dump(s, f)
            os.replace(tmp, self.path)

    def clock(self, t=None):
        """Minutes since midnight where he works."""
        return int(((time.time() if t is None else t) // 60 + self.set["tz"]) % 1440)

    def inside(self, t=None):
        a, b, n = minutes(self.set["from"]), minutes(self.set["to"]), self.clock(t)
        return a <= n < b if a < b else n >= a or n < b            # over midnight too

    def pause(self):
        self.paused, self.extra = True, False

    def asked(self):
        """Somebody pressed "Let him live"."""
        self.paused, self.extra, self.begin = None, not self.inside(), False

    def parked(self):
        """Somebody sent him to the charger: he stays there until the next working time."""
        self.begin = False

    def step(self, now, roam, on_charger, busy, t=None):
        """-> "start" (let him off the charger), "home" (his work is over), or None. It never starts him anywhere but on the charger."""
        if self.set["mode"] != "auto":
            self.last_in = None
            return None
        inside = self.inside(t)
        if inside != self.last_in:
            if self.last_in is not None:
                self.paused = None                                # a new working time: STOP does not count any more
                if inside:
                    self.extra = False
            self.last_in, self.try_t, self.begin = inside, -1e9, inside
        if self.paused or busy or now - self.try_t < 60.0:
            return None
        if self.begin and on_charger:
            self.begin = False
            return "start"
        if not inside and roam and not self.extra and not on_charger:
            self.try_t = now
            return "home"
        return None

    def status(self, t=None):
        n = self.clock(t)
        return dict(self.set, inside=self.inside(t), paused=bool(self.paused), now="%02d:%02d" % divmod(n, 60))
