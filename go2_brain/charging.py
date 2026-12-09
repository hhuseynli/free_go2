"""
Charging confirmation from Go2 battery (BMS) state. Read-only: this module never sends commands.

Two independent signals, either one confirms charging:
  1. Current sign: bms current has the "charging" sign and magnitude >= min_current_ma
     continuously for hold_s seconds (default 5 s). The sign is not known yet for Go2 B, so
     it is a setting (current_sign = +1 or -1). With current_sign = None this signal is off.
  2. SOC rise: state of charge went up by at least soc_rise percent within soc_window_s
     (default 10 minutes). Slow, but works without knowing the current sign.

Usage:
    mon = ChargeMonitor(current_sign=None)
    mon.update(now, soc=..., current_ma=..., status=..., power_v=..., power_a=...)
    mon.state   -> "charging" | "not_charging" | "unknown"
    mon.as_dict() for the web panel
"""
from collections import deque

CHARGING = "charging"
NOT_CHARGING = "not_charging"
UNKNOWN = "unknown"


class ChargeMonitor:
    def __init__(self, current_sign=None, min_current_ma=200, hold_s=5.0,
                 soc_window_s=600.0, soc_rise=1, stale_s=2.0):
        if current_sign not in (None, 1, -1):
            raise ValueError("current_sign must be None, 1 or -1")
        self.current_sign = current_sign
        self.min_current_ma = float(min_current_ma)
        self.hold_s = float(hold_s)
        self.soc_window_s = float(soc_window_s)
        self.soc_rise = soc_rise
        self.stale_s = float(stale_s)

        self._soc_hist = deque()     # (t, soc)
        self._sign_since = None      # time the charging-sign current started
        self._last_t = None
        self.last = {}               # last raw sample
        self.state = UNKNOWN
        self.reason = "no battery data yet"
        self.since = None            # time the current state began

    # ------------------------------------------------------------------ input
    def update(self, now, soc=None, current_ma=None, status=None, power_v=None, power_a=None):
        """Feed one BMS sample. Returns the new state."""
        self._last_t = now
        self.last = {"soc": soc, "current_ma": current_ma, "status": status,
                     "power_v": power_v, "power_a": power_a}

        if soc is not None:
            self._soc_hist.append((now, soc))
            while self._soc_hist and now - self._soc_hist[0][0] > self.soc_window_s:
                self._soc_hist.popleft()

        sign_ok = self._sign_ok(current_ma)
        if sign_ok:
            if self._sign_since is None:
                self._sign_since = now
        else:
            self._sign_since = None

        if sign_ok and now - self._sign_since >= self.hold_s:
            self._set(now, CHARGING, f"current {current_ma:+.0f} mA for {now - self._sign_since:.0f} s")
        elif self._soc_rose():
            lo = min(s for _, s in self._soc_hist)
            self._set(now, CHARGING, f"SOC rose {lo}% -> {soc}% within {self.soc_window_s / 60:.0f} min")
        elif soc is None and current_ma is None:
            self._set(now, UNKNOWN, "no battery data")
        elif sign_ok:
            self._set(now, self.state if self.state == CHARGING else NOT_CHARGING,
                      f"charging current seen, waiting {self.hold_s - (now - self._sign_since):.0f} s")
        else:
            self._set(now, NOT_CHARGING, "no charging current and SOC not rising")
        return self.state

    def tick(self, now):
        """Call from the main loop: marks the state unknown when samples stop arriving."""
        if self._last_t is None or now - self._last_t > self.stale_s:
            self._sign_since = None
            self._set(now, UNKNOWN, "battery data stale")
        return self.state

    # ------------------------------------------------------------------ helpers
    def _sign_ok(self, current_ma):
        if self.current_sign is None or current_ma is None:
            return False
        return current_ma * self.current_sign >= self.min_current_ma

    def _soc_rose(self):
        if len(self._soc_hist) < 2:
            return False
        lo = min(s for _, s in self._soc_hist)
        return self._soc_hist[-1][1] - lo >= self.soc_rise

    def _set(self, now, state, reason):
        if state != self.state:
            self.since = now
        self.state, self.reason = state, reason

    @property
    def charging(self):
        return self.state == CHARGING

    def as_dict(self, now=None):
        d = {"state": self.state, "reason": self.reason, **self.last}
        if now is not None and self.since is not None:
            d["for_s"] = round(now - self.since, 1)
        return d


def from_args(args):
    """Build a ChargeMonitor from app.py command-line args."""
    sign = {"unknown": None, "positive": 1, "negative": -1}[args.charge_current_sign]
    return ChargeMonitor(current_sign=sign, min_current_ma=args.charge_min_ma)
