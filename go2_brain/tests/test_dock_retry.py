"""Unit tests for dock_retry.py. Run: cd go2_brain && python3 -m unittest discover -s tests"""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from dock_retry import (ABORTED, APPROACH, AUTOCHARGE, BACKOFF, DOCKED, FAILED, VERIFY,  # noqa: E402
                        DockRetry, ScriptedDockBackend, main)


class Harness:
    def __init__(self, outcomes, safe=True, **kw):
        self.backend = ScriptedDockBackend(outcomes)
        self.alerts = []
        self.gave_up = []
        self.safe = [safe, "remote override"]
        self.now = 1000.0
        opts = dict(backoff_s=2.0, verify_s=5.0, approach_timeout_s=10.0, autocharge_timeout_s=10.0)
        opts.update(kw)
        self.dock = DockRetry(self.backend, charge_state=self.backend.charge_state,
                              alert=lambda e, t: self.alerts.append((e, t)),
                              safety=lambda: tuple(self.safe),
                              on_give_up=self.gave_up.append, log=lambda s: None, **opts)

    def run(self, max_ticks=500, dt=0.5):
        for _ in range(max_ticks):
            if not self.dock.active:
                break
            self.now += dt
            self.dock.tick(self.now)
        return self.dock.state


class TestDockRetry(unittest.TestCase):
    def test_first_try_success(self):
        h = Harness(["ok"])
        self.assertEqual(h.dock.start(h.now), (True, ""))
        self.assertEqual(h.run(), DOCKED)
        self.assertEqual(h.dock.attempt, 1)
        self.assertEqual(h.alerts, [])
        self.assertEqual(h.dock.history[0]["outcome"], "docked")

    def test_retry_then_success(self):
        h = Harness(["fail_detect", "fail_power", "ok"])
        h.dock.start(h.now)
        self.assertEqual(h.run(), DOCKED)
        self.assertEqual(h.dock.attempt, 3)
        self.assertEqual([x["outcome"] for x in h.dock.history], ["failed", "failed", "docked"])
        self.assertIn("TIMEOUT_DETECT", h.dock.history[0]["reason"])
        self.assertIn("TIMEOUT_CONNECT_POWER", h.dock.history[1]["reason"])
        self.assertEqual(h.alerts, [])
        self.assertEqual(h.gave_up, [])
        # abort is called after every failed attempt
        self.assertEqual(h.backend.calls.count("abort"), 2)

    def test_gives_up_after_max_attempts_and_alerts(self):
        h = Harness(["fail_detect", "fail_detect", "fail_detect", "ok"])
        h.dock.start(h.now)
        self.assertEqual(h.run(), FAILED)
        self.assertEqual(h.dock.attempt, 3)
        self.assertEqual(len(h.alerts), 1)
        self.assertEqual(h.alerts[0][0], "dock_failed")
        self.assertIn("3 attempt", h.alerts[0][1])
        self.assertEqual(len(h.gave_up), 1)
        self.assertEqual(len(h.dock.history), 3)

    def test_success_without_charging_is_a_failure(self):
        h = Harness(["no_charge", "ok"])
        h.dock.start(h.now)
        self.assertEqual(h.run(), DOCKED)
        self.assertIn("no charging", h.dock.history[0]["reason"])

    def test_verify_waits_for_verify_window(self):
        h = Harness(["no_charge"], max_attempts=1, verify_s=5.0)
        h.dock.start(h.now)
        h.now += 0.5
        h.dock.tick(h.now)          # REACHED -> AUTOCHARGE
        self.assertEqual(h.dock.state, AUTOCHARGE)
        h.now += 0.5
        h.dock.tick(h.now)          # SUCCESS -> VERIFY
        self.assertEqual(h.dock.state, VERIFY)
        h.now += 4.0
        h.dock.tick(h.now)
        self.assertEqual(h.dock.state, VERIFY)
        h.now += 1.5
        h.dock.tick(h.now)
        self.assertEqual(h.dock.state, FAILED)

    def test_backoff_waits_before_next_attempt(self):
        h = Harness(["nav_fail", "ok"], backoff_s=2.0)
        h.dock.start(h.now)
        h.now += 0.5
        h.dock.tick(h.now)
        self.assertEqual(h.dock.state, BACKOFF)
        h.now += 1.0
        h.dock.tick(h.now)
        self.assertEqual(h.dock.state, BACKOFF)
        h.now += 1.0
        h.dock.tick(h.now)
        self.assertEqual(h.dock.state, APPROACH)
        self.assertEqual(h.dock.attempt, 2)

    def test_pointcloud_timeout_is_fatal_no_retry(self):
        h = Harness(["nav_pointcloud", "ok"])
        h.dock.start(h.now)
        self.assertEqual(h.run(), FAILED)
        self.assertEqual(h.dock.attempt, 1)
        self.assertIn("TIMEOUT_POINTCLOUD", h.alerts[0][1])
        self.assertIn("fatal", h.alerts[0][1])

    def test_approach_timeout(self):
        h = Harness(["nav_stuck", "ok"], approach_timeout_s=3.0)
        h.dock.start(h.now)
        self.assertEqual(h.run(), DOCKED)
        self.assertIn("approach timeout", h.dock.history[0]["reason"])

    def test_start_error_counts_as_attempt(self):
        h = Harness(["start_error", "ok"])
        h.dock.start(h.now)
        self.assertEqual(h.dock.state, BACKOFF)
        self.assertEqual(h.run(), DOCKED)
        self.assertIn("3104", h.dock.history[0]["reason"])

    def test_safety_abort_mid_run(self):
        h = Harness(["nav_stuck"])
        h.dock.start(h.now)
        h.now += 0.5
        h.dock.tick(h.now)
        h.safe[0] = False
        h.now += 0.5
        h.dock.tick(h.now)
        self.assertEqual(h.dock.state, ABORTED)
        self.assertIn("remote override", h.dock.reason)
        self.assertEqual(h.backend.calls[-1], "abort")
        self.assertEqual(h.alerts, [])       # operator took over, no alert needed

    def test_refuses_start_when_unsafe(self):
        h = Harness(["ok"], safe=False)
        ok, why = h.dock.start(h.now)
        self.assertFalse(ok)
        self.assertIn("not safe", why)
        self.assertEqual(h.backend.calls, [])

    def test_already_charging_does_nothing(self):
        h = Harness(["ok"])
        h.backend.charging = True
        self.assertEqual(h.dock.start(h.now), (True, "already charging"))
        self.assertEqual(h.dock.state, DOCKED)
        self.assertEqual(h.backend.calls, [])

    def test_cancel(self):
        h = Harness(["nav_stuck"])
        h.dock.start(h.now)
        h.dock.cancel(h.now + 1)
        self.assertEqual(h.dock.state, ABORTED)
        self.assertEqual(h.backend.calls[-1], "abort")

    def test_alert_exception_still_gives_up(self):
        h = Harness(["fail_detect"], max_attempts=1)

        def boom(e, t):
            raise RuntimeError("network down")
        h.dock.alert = boom
        h.dock.start(h.now)
        self.assertEqual(h.run(), FAILED)
        self.assertEqual(len(h.gave_up), 1)

    def test_simulate_cli(self):
        import contextlib
        import io
        with contextlib.redirect_stdout(io.StringIO()):
            self.assertEqual(main(["--simulate", "fail_detect,ok"]), 0)
            self.assertEqual(main(["--simulate", "fail_detect,fail_detect,fail_detect"]), 1)


if __name__ == "__main__":
    unittest.main()
