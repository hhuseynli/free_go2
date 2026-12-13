import os
import sys
import tempfile
import unittest
import unittest.mock

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import uslam  # noqa: E402


class FakeClock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


class ParseTest(unittest.TestCase):
    def test_navigation_transition(self):
        ev = uslam.parse_line("navigation/state_transition/REACHED")
        self.assertEqual((ev.kind, ev.state), ("navigation", "REACHED"))
        self.assertTrue(ev.known())

    def test_autocharge_transition_inside_text(self):
        ev = uslam.parse_line("[AutoCharge] autocharge/state_transition/TIMEOUT_DETECT now")
        self.assertEqual((ev.kind, ev.state), ("autocharge", "TIMEOUT_DETECT"))

    def test_localization(self):
        self.assertEqual(uslam.parse_line("[Localization] initialization succeed!").state, "OK")
        self.assertEqual(uslam.parse_line("[Localization] relocation failed").state, "FAILED")

    def test_other_and_empty(self):
        self.assertEqual(uslam.parse_line("hello").kind, "other")
        self.assertEqual(uslam.parse_line(None).kind, "other")

    def test_unknown_state_flagged(self):
        ev = uslam.parse_line("autocharge/state_transition/NEW_THING")
        self.assertFalse(ev.known())


class QueryGuardTest(unittest.TestCase):
    def test_status_query_allowed(self):
        self.assertEqual(uslam.check_query("autocharge/get_status"), "autocharge/get_status")

    def test_motion_commands_refused(self):
        for cmd in ("autocharge/start", "navigation/start", "navigation/set_goal_pose/-0.150/0.000/0.000",
                    "localization/start", "patrol/start", "autocharge/get_status; autocharge/start"):
            with self.assertRaises(ValueError):
                uslam.check_query(cmd)


class TrackerTest(unittest.TestCase):
    def setUp(self):
        self.clock = FakeClock()
        self.tr = uslam.UslamTracker(clock=self.clock)

    def test_defaults(self):
        self.assertEqual(self.tr.approach_state(), "WAITING")
        self.assertEqual(self.tr.autocharge_state(), "WAITING")
        self.assertGreater(self.tr.silent_for(), 1e8)

    def test_latched_until_cleared(self):
        self.tr.feed("navigation/state_transition/REACHED")
        self.tr.feed("autocharge/state_transition/SUCCESS")
        self.assertEqual(self.tr.approach_state(), "REACHED")
        self.tr.feed("some unrelated line")
        self.assertEqual(self.tr.approach_state(), "REACHED")
        self.tr.clear_navigation()
        self.tr.clear_autocharge()
        self.assertEqual(self.tr.approach_state(), "WAITING")
        self.assertEqual(self.tr.autocharge_state(), "WAITING")

    def test_silent_for(self):
        self.tr.feed("x")
        self.clock.t += 7
        self.assertAlmostEqual(self.tr.silent_for(), 7)

    def test_summary_counts_and_history_cap(self):
        tr = uslam.UslamTracker(clock=self.clock, keep=3)
        for s in ("TRACKING", "REACHED", "TRACKING", "REACHED"):
            tr.feed(f"navigation/state_transition/{s}")
        tr.feed("autocharge/state_transition/WEIRD")
        s = tr.summary()
        self.assertEqual(s["messages"], 3)
        self.assertEqual(s["unknown_states"], ["autocharge/WEIRD"])
        self.assertEqual(s["navigation"], "REACHED")


class ReplayCliTest(unittest.TestCase):
    def test_replay_writes_csv(self):
        with tempfile.TemporaryDirectory() as d:
            log = os.path.join(d, "server_log.txt")
            out = os.path.join(d, "logs", "uslam.csv")
            with open(log, "w") as f:
                f.write("[Localization] initialization succeed!\n\n"
                        "navigation/state_transition/REACHED\n"
                        "autocharge/state_transition/CONNECTING\n"
                        "autocharge/state_transition/SUCCESS\n")
            self.assertEqual(uslam.main(["--replay", log, "--csv", out]), 0)
            with open(out) as f:
                rows = f.read().strip().splitlines()
            self.assertEqual(rows[0], "time,kind,state,text")
            self.assertEqual(len(rows), 5)
            self.assertIn("autocharge,SUCCESS", rows[-1])

    def test_dry_run_touches_no_dds(self):
        # unitree_sdk2py is not installed here; dry run must not import it
        self.assertEqual(uslam.main(["--dry-run", "--query-status"]), 0)
        self.assertNotIn("unitree_sdk2py", sys.modules)


class FakeDdsTest(unittest.TestCase):
    """Runs the DDS path against fake SDK modules and checks only the status query is published."""

    def test_listen_publishes_only_query(self):
        import types
        published, subs = [], []

        class String_:
            def __init__(self, data=""):
                self.data = data

        class Sub:
            def __init__(self, topic, typ):
                self.topic = topic
                subs.append(self)

            def Init(self, cb, depth):
                self.cb = cb
                cb(String_("navigation/state_transition/REACHED"))

        class Pub:
            def __init__(self, topic, typ):
                self.topic = topic

            def Init(self):
                pass

            def Write(self, msg):
                published.append((self.topic, msg.data))

        chan = types.SimpleNamespace(ChannelFactoryInitialize=lambda d, i: None,
                                     ChannelPublisher=Pub, ChannelSubscriber=Sub)
        std = types.SimpleNamespace(String_=String_)
        mods = {"unitree_sdk2py": types.ModuleType("unitree_sdk2py"),
                "unitree_sdk2py.core": types.ModuleType("c"), "unitree_sdk2py.core.channel": chan,
                "unitree_sdk2py.idl": types.ModuleType("i"), "unitree_sdk2py.idl.std_msgs": types.ModuleType("s"),
                "unitree_sdk2py.idl.std_msgs.msg": types.ModuleType("m"),
                "unitree_sdk2py.idl.std_msgs.msg.dds_": std}
        saved_sleep = uslam.time.sleep
        uslam.time.sleep = lambda s: None
        try:
            with unittest.mock.patch.dict(sys.modules, mods):
                tr = uslam.UslamTracker()
                args = uslam.argparse.Namespace(iface="eth0", query_status=True, seconds=0.001)
                uslam._dds_listen(args, tr, None)
        finally:
            uslam.time.sleep = saved_sleep
        self.assertEqual(subs[0].topic, uslam.LOG_TOPIC)
        self.assertEqual(published, [(uslam.CMD_TOPIC, "autocharge/get_status")])
        self.assertEqual(tr.approach_state(), "REACHED")


if __name__ == "__main__":
    unittest.main()
