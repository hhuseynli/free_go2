"""
Failed-docking retry state machine for Go2 B (NEO-T-36).

It drives the Unitree built-in autocharge flow through a small backend interface and never
talks to the robot itself:

    1. APPROACH   backend.start_approach(): navigation to the pre-dock goal (about 0.15 m in
                  front of the dock), wait for navigation state REACHED.
    2. AUTOCHARGE backend.start_autocharge(), wait for autocharge state SUCCESS.
    3. VERIFY     SUCCESS alone is not enough: wait up to verify_s for the charge monitor
                  (charging.py, PR #1) to report "charging". SUCCESS without charging counts
                  as a failed attempt (contacts not mated).
    4. BACKOFF    on a failed attempt: backend.abort(), wait backoff_s, then try again.
    5. After max_attempts failed attempts: FAILED, send the "dock_failed" alert (notifier.py,
       PR #3) and call on_give_up() so the app can switch to MANUAL.

Safety: every tick first asks safety() (remote override, panel heartbeat, stale sensors).
If it says no, the backend is aborted and the run ends as ABORTED with no retry.
TIMEOUT_POINTCLOUD and ABNORMAL from navigation are treated as fatal (LiDAR or robot problem),
so they also end the run without retry.

The real backend (DDS or WebRTC calls to navigation/autocharge) is not written yet because we
do not know which route Go2 B firmware exposes to the Jetson. Any real backend makes the robot
move and needs operator approval. This module ships with:
    ScriptedDockBackend  scripted states, used by the unit tests and by --simulate below.

Simulation (no robot, nothing moves):
    python3 dock_retry.py --simulate fail_detect,no_charge,ok
"""
import time

# run states
IDLE = "IDLE"
APPROACH = "APPROACH"
AUTOCHARGE = "AUTOCHARGE"
VERIFY = "VERIFY"
BACKOFF = "BACKOFF"
DOCKED = "DOCKED"
FAILED = "FAILED"
ABORTED = "ABORTED"
ACTIVE = (APPROACH, AUTOCHARGE, VERIFY, BACKOFF)

# navigation states reported by the backend
NAV_REACHED = "REACHED"
NAV_RETRY = ("FAILURE", "TIMEOUT")
NAV_FATAL = ("TIMEOUT_POINTCLOUD", "ABNORMAL")

# autocharge states reported by the backend
AC_SUCCESS = "SUCCESS"
AC_RETRY = ("TIMEOUT_DETECT", "TIMEOUT_CONNECT_POWER", "FAILURE", "EXIT")


class DockBackend:
    """Interface. All methods must return quickly; the state machine polls them every tick."""

    def start_approach(self):
        """Start navigation to the pre-dock goal. Return 0 on success, any other code on error."""
        raise NotImplementedError

    def approach_state(self):
        """Return the current navigation state string (WAITING, TRACKING, REACHED, ...)."""
        raise NotImplementedError

    def start_autocharge(self):
        """Start the built-in autocharge. Return 0 on success."""
        raise NotImplementedError

    def autocharge_state(self):
        """Return the current autocharge state string (GO_TO_CHARGE_BOARD, CONNECTING, SUCCESS, ...)."""
        raise NotImplementedError

    def abort(self):
        """Stop navigation and autocharge. Must be safe to call at any time, more than once."""
        raise NotImplementedError


class ScriptedDockBackend(DockBackend):
    """
    Fake backend for tests and simulation. Each attempt follows one outcome from `outcomes`:
        ok            REACHED, then SUCCESS (and the fake charger starts charging)
        no_charge     REACHED, then SUCCESS, but charging never starts
        fail_detect   REACHED, then TIMEOUT_DETECT
        fail_power    REACHED, then TIMEOUT_CONNECT_POWER
        nav_fail      navigation FAILURE
        nav_pointcloud navigation TIMEOUT_POINTCLOUD (fatal)
        nav_stuck     navigation stays TRACKING forever (tests the approach timeout)
        start_error   start_approach returns error code 3104
    """

    def __init__(self, outcomes, log=None):
        self.outcomes = list(outcomes)
        self.calls = []
        self.charging = False
        self._cur = None
        self._ac_started = False
        self.log = log

    def _note(self, call):
        self.calls.append(call)
        if self.log:
            self.log(f"[backend] {call}")

    def start_approach(self):
        self._cur = self.outcomes.pop(0) if self.outcomes else "fail_detect"
        self._ac_started = False
        self._note(f"start_approach ({self._cur})")
        return 3104 if self._cur == "start_error" else 0

    def approach_state(self):
        return {"nav_fail": "FAILURE", "nav_pointcloud": "TIMEOUT_POINTCLOUD",
                "nav_stuck": "TRACKING"}.get(self._cur, NAV_REACHED)

    def start_autocharge(self):
        self._ac_started = True
        self._note("start_autocharge")
        return 0

    def autocharge_state(self):
        if not self._ac_started:
            return "WAITING"
        state = {"ok": AC_SUCCESS, "no_charge": AC_SUCCESS, "fail_detect": "TIMEOUT_DETECT",
                 "fail_power": "TIMEOUT_CONNECT_POWER"}.get(self._cur, "FAILURE")
        if self._cur == "ok":
            self.charging = True
        return state

    def abort(self):
        self._note("abort")
        return 0

    def charge_state(self):
        return "charging" if self.charging else "not_charging"


def _always_safe():
    return True, ""


class DockRetry:
    """
    Usage from the app main loop:
        dock = DockRetry(backend, charge_state=lambda: monitor.state,
                         alert=alerts.alert, safety=app_safety, on_give_up=to_manual)
        dock.start(now)      # operator pressed "Go charge"
        dock.tick(now)       # every loop iteration
        dock.as_dict()       # for the web panel
    """

    def __init__(self, backend, charge_state, alert=None, safety=None, on_give_up=None,
                 max_attempts=3, approach_timeout_s=60.0, autocharge_timeout_s=90.0,
                 verify_s=20.0, backoff_s=3.0, log=print):
        if max_attempts < 1:
            raise ValueError("max_attempts must be at least 1")
        self.backend = backend
        self.charge_state = charge_state
        self.alert = alert or (lambda event, text: None)
        self.safety = safety or _always_safe
        self.on_give_up = on_give_up or (lambda reason: None)
        self.max_attempts = int(max_attempts)
        self.approach_timeout_s = float(approach_timeout_s)
        self.autocharge_timeout_s = float(autocharge_timeout_s)
        self.verify_s = float(verify_s)
        self.backoff_s = float(backoff_s)
        self.log = log

        self.state = IDLE
        self.attempt = 0
        self.reason = ""
        self.history = []          # one dict per finished attempt, for the 10-test protocol
        self._t_state = None
        self._t_attempt = None

    # ------------------------------------------------------------------ control
    @property
    def active(self):
        return self.state in ACTIVE

    def start(self, now):
        """Begin a docking run. Returns (ok, reason)."""
        if self.active:
            return False, "docking already running"
        ok, why = self.safety()
        if not ok:
            return False, f"not safe to start: {why}"
        self.attempt = 0
        self.history = []
        self.reason = ""
        if self.charge_state() == "charging":
            self._set(DOCKED, now, "already charging")
            return True, "already charging"
        self._begin_attempt(now)
        return True, ""

    def cancel(self, now, why="cancelled by operator"):
        if self.active:
            self.backend.abort()
            self._end_attempt(now, "cancelled", why)
            self._set(ABORTED, now, why)

    def tick(self, now):
        if not self.active:
            return self.state

        ok, why = self.safety()
        if not ok:
            self.backend.abort()
            self._end_attempt(now, "aborted", why)
            self._set(ABORTED, now, f"safety: {why}")
            return self.state

        elapsed = now - self._t_state

        if self.state == APPROACH:
            nav = self.backend.approach_state()
            if nav == NAV_REACHED:
                code = self.backend.start_autocharge()
                if code != 0:
                    self._fail_attempt(now, f"autocharge start error {code}")
                else:
                    self._set(AUTOCHARGE, now)
            elif nav in NAV_FATAL:
                self._give_up(now, f"navigation {nav}", fatal=True)
            elif nav in NAV_RETRY:
                self._fail_attempt(now, f"navigation {nav}")
            elif elapsed > self.approach_timeout_s:
                self._fail_attempt(now, f"approach timeout ({self.approach_timeout_s:.0f} s)")

        elif self.state == AUTOCHARGE:
            ac = self.backend.autocharge_state()
            if ac == AC_SUCCESS:
                self._set(VERIFY, now)
            elif ac in AC_RETRY:
                self._fail_attempt(now, f"autocharge {ac}")
            elif elapsed > self.autocharge_timeout_s:
                self._fail_attempt(now, f"autocharge timeout ({self.autocharge_timeout_s:.0f} s)")

        if self.state == VERIFY:
            if self.charge_state() == "charging":
                self._end_attempt(now, "docked", "charging confirmed")
                self._set(DOCKED, now, "charging confirmed")
            elif now - self._t_state > self.verify_s:
                self._fail_attempt(now, "SUCCESS but no charging (contacts not mated?)")

        elif self.state == BACKOFF and now - self._t_state >= self.backoff_s:
            self._begin_attempt(now)

        return self.state

    # ------------------------------------------------------------------ internals
    def _set(self, state, now, reason=None):
        if state != self.state:
            self.log(f"[dock] {self.state} -> {state}" + (f" ({reason})" if reason else ""))
        self.state = state
        self._t_state = now
        if reason is not None:
            self.reason = reason

    def _begin_attempt(self, now):
        self.attempt += 1
        self._t_attempt = now
        code = self.backend.start_approach()
        self._set(APPROACH, now, f"attempt {self.attempt}/{self.max_attempts}")
        if code != 0:
            self._fail_attempt(now, f"approach start error {code}")

    def _end_attempt(self, now, outcome, reason):
        if self._t_attempt is None:
            return
        self.history.append({"attempt": self.attempt, "outcome": outcome, "reason": reason,
                             "seconds": round(now - self._t_attempt, 1)})
        self._t_attempt = None

    def _fail_attempt(self, now, reason):
        self.backend.abort()
        self._end_attempt(now, "failed", reason)
        if self.attempt >= self.max_attempts:
            self._give_up(now, reason)
        else:
            self._set(BACKOFF, now, reason)

    def _give_up(self, now, reason, fatal=False):
        if fatal:
            self.backend.abort()
            self._end_attempt(now, "failed", reason)
        self._set(FAILED, now, reason)
        tries = f"after {self.attempt} attempt(s)"
        text = f"Go2 B docking failed {tries}: {reason}" + (" (no retry: fatal)" if fatal else "")
        try:
            self.alert("dock_failed", text)
        except Exception as e:  # noqa: BLE001  an alert problem must never block MANUAL
            self.log(f"[dock] alert error: {e!r}")
        self.on_give_up(reason)

    def as_dict(self):
        return {"state": self.state, "attempt": self.attempt, "max_attempts": self.max_attempts,
                "reason": self.reason, "history": list(self.history)}


def main(argv=None):
    import argparse
    ap = argparse.ArgumentParser(description="Simulate the docking retry state machine (no robot).")
    ap.add_argument("--simulate", default="fail_detect,no_charge,ok",
                    help="comma separated outcomes per attempt, see ScriptedDockBackend")
    ap.add_argument("--max-attempts", type=int, default=3)
    args = ap.parse_args(argv)

    backend = ScriptedDockBackend(args.simulate.split(","), log=print)
    dock = DockRetry(backend, charge_state=backend.charge_state, max_attempts=args.max_attempts,
                     alert=lambda e, t: print(f"[alert:{e}] {t}"),
                     on_give_up=lambda r: print(f"[app] switch to MANUAL ({r})"),
                     backoff_s=0.0, verify_s=0.3, approach_timeout_s=1.0)
    now = time.time()
    dock.start(now)
    for _ in range(200):
        if not dock.active:
            break
        now += 0.1
        dock.tick(now)
    print(f"result: {dock.state} ({dock.reason})")
    for h in dock.history:
        print(f"  attempt {h['attempt']}: {h['outcome']} after {h['seconds']} s, {h['reason']}")
    return 0 if dock.state == DOCKED else 1


if __name__ == "__main__":
    raise SystemExit(main())
