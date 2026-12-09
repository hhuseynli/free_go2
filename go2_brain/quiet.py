"""
Quiet hours for the office Go2. This module only ever BLOCKS autonomy; it never starts motion.

During the quiet window (for example 19:00-09:00, local time):
  - autonomous modes (FREE, TRACK) are refused, and a running one is dropped to MANUAL
  - panel actions (stand up, hello, ...) are refused
An operator can start a temporary override from the panel (default 30 min). When it runs out,
quiet hours apply again and any autonomous mode is dropped to MANUAL.

The remote controller still forces MANUAL above everything (handled in app.py).

Disabled unless a window is given (app.py --quiet 19:00-09:00).
"""
import datetime as _dt

AUTONOMOUS_MODES = ("FREE", "TRACK")


def parse_hhmm(s):
    h, m = s.strip().split(":")
    h, m = int(h), int(m)
    if not (0 <= h < 24 and 0 <= m < 60):
        raise ValueError(f"bad time {s!r}")
    return h * 60 + m


def parse_window(s):
    """'19:00-09:00' -> (1140, 540) in minutes after midnight. '' or None -> None (disabled)."""
    if not s:
        return None
    a, b = s.split("-")
    start, end = parse_hhmm(a), parse_hhmm(b)
    if start == end:
        raise ValueError("quiet window start and end must differ")
    return start, end


class QuietHours:
    def __init__(self, window=None, override_min=30.0, clock=None):
        """
        window: (start_min, end_min) or a string like '19:00-09:00', or None to disable.
        clock: function returning a local datetime (tests pass a fake one).
        Times passed to the methods are time.time() seconds; only the override uses them.
        """
        self.window = parse_window(window) if isinstance(window, str) else window
        self.override_s = float(override_min) * 60.0
        self.clock = clock or _dt.datetime.now
        self.override_until = 0.0

    @property
    def enabled(self):
        return self.window is not None

    def in_window(self, dt=None):
        if not self.enabled:
            return False
        dt = dt or self.clock()
        m = dt.hour * 60 + dt.minute
        start, end = self.window
        if start < end:                 # same day, e.g. 12:00-14:00
            return start <= m < end
        return m >= start or m < end    # crosses midnight, e.g. 19:00-09:00

    def override_active(self, now):
        return now < self.override_until

    def is_quiet(self, now, dt=None):
        """True when autonomy must be blocked right now."""
        return self.in_window(dt) and not self.override_active(now)

    def start_override(self, now):
        self.override_until = now + self.override_s
        return self.override_until

    def cancel_override(self):
        self.override_until = 0.0

    def mode_allowed(self, mode, now, dt=None):
        """(ok, reason). MANUAL is always allowed."""
        if mode in AUTONOMOUS_MODES and self.is_quiet(now, dt):
            return False, "Quiet hours: autonomous modes are off (use the override button)"
        return True, ""

    def action_allowed(self, now, dt=None):
        if self.is_quiet(now, dt):
            return False, "Quiet hours: robot actions are off (use the override button)"
        return True, ""

    def as_dict(self, now, dt=None):
        if not self.enabled:
            return {"enabled": False}
        fmt = lambda v: f"{v // 60:02d}:{v % 60:02d}"  # noqa: E731
        left = max(0.0, self.override_until - now)
        return {
            "enabled": True,
            "window": f"{fmt(self.window[0])}-{fmt(self.window[1])}",
            "in_window": self.in_window(dt),
            "quiet": self.is_quiet(now, dt),
            "override_left_s": round(left) if left else 0,
        }
