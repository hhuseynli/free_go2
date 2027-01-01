"""Motor temperatures: lies down before the Go2 gives up, stays down, gets up again. No network, no robot."""
import math
import unittest
from unittest.mock import Mock

import heat
from tests.test_neo import Base


class HeatTest(unittest.TestCase):
    def test_the_go2_reports_the_winding(self):
        h = heat.Heat()
        self.assertEqual(h.update(0., [40] * 12, winding=True), "hot")
        self.assertIsNone(h.update(200., [40] * 12, winding=True))
        self.assertIsNone(h.update(400., [40] * 12))                       # five minutes from the end of it
        h.update(501., [40] * 12)
        self.assertEqual(h.update(505., [40] * 12), "ok")

    def test_limits(self):
        h, cool = heat.Heat(), [40] * 12

        def feed(t0, t1, temps):
            return [q for q in (h.update(t / 10., temps) for t in range(int(t0 * 10), int(t1 * 10))) if q]
        thigh, hip = cool[:1] + [53] + cool[2:], [58] + cool[1:]
        self.assertEqual(feed(0, 2, thigh), [])                       # one odd second is not heat
        self.assertEqual(feed(2, 10, cool), [])
        self.assertEqual(feed(10, 20, hip), ["warm"])                 # hips are next to the computers
        self.assertEqual(feed(20, 30, cool), ["ok"])
        self.assertEqual(feed(30, 40, thigh), ["hot"])
        self.assertEqual((h.name, h.max), ("front right thigh", 53))
        self.assertEqual(feed(40, 200, cool), [])                     # the winding cools later than the sensor
        self.assertEqual(feed(200, 400, cool[:1] + [49] + cool[2:]), [])
        self.assertEqual(feed(400, 800, None), [])                    # no data: it stays what it was
        self.assertEqual(feed(800, 810, cool), ["ok"])

    def test_went_down_by_itself(self):
        h = heat.Heat()
        self.assertIsNone(h.update(0., [40] * 12, sank=True))         # cool: somebody laid it down
        self.assertEqual(h.update(1., [48] * 12, sank=True), "hot")
        self.assertIsNone(heat.Heat().update(0., None, sank=True))


class HotRobotTest(Base):
    def hot(self, auto=True, life=True):
        ctl, r = self.world((0., 0., 0.))
        ctl.args.life, ctl.auto, ctl.args.greet = life, auto, False
        self.temp = [40] * 12
        r.temps = lambda: list(self.temp)
        r.body = Mock(return_value=0)
        act = r.action

        def action(name):
            if name in ("standdown", "recovery"):
                r.state.body_height = .1 if name == "standdown" else .32
            return act(name)
        r.action = action
        self.go(ctl, 15)
        r.actions.clear()
        return ctl, r

    def test_lies_down_stays_down_and_goes_on(self):
        ctl, r = self.hot()
        self.temp[1] = 53
        self.go(ctl, 10)
        self.assertEqual(r.actions, ["standdown"])
        self.assertIn("hot", [a["kind"] for a in ctl.alerts.list()])
        for path, body in (("/api/action", {"name": "stand"}), ("/api/action", {"name": "heart"}), ("/api/party", {"on": True}),
                           ("/api/track", {"on": True}), ("/api/home", {"on": True}), ("/api/voice", {"text": "Neo, stretch"})):
            self.assertIn("hot", ctl.api(path, body)["error"], path)
        x = r.x, r.y
        self.go(ctl, 120)
        self.assertEqual(r.actions, ["standdown"])
        self.assertLess(math.hypot(r.x - x[0], r.y - x[1]), .01)
        self.temp[1] = 43
        self.go(ctl, 100)
        self.assertEqual(r.actions, ["standdown"])                    # five minutes at least
        self.go(ctl, 120)
        self.assertEqual(r.actions[:3], ["standdown", "recovery", "balancestand"])
        self.assertTrue(ctl.auto)

    def test_stop_while_cooling_and_it_stays_down(self):
        ctl, r = self.hot()
        self.temp[1] = 53
        self.go(ctl, 10)
        ctl.api("/api/stop", {})
        self.temp[1] = 40
        self.go(ctl, 400)
        self.assertEqual(r.actions, ["standdown"])

    def test_standing_about_with_wandering_off(self):
        ctl, r = self.hot(auto=False)
        self.temp[4] = 53
        self.go(ctl, 10)
        self.assertEqual(r.actions, ["standdown"])
        self.assertFalse(ctl.auto)
        self.temp[4] = 40
        self.go(ctl, 400)
        self.assertEqual(r.actions, ["standdown"])                    # nobody asked it to walk
        self.assertTrue(ctl.api("/api/action", {"name": "stand"})["ok"])

    def test_the_go2_gave_up_first(self):
        """2026-12-23: with wandering on it would have been told to stand up at once."""
        ctl, r = self.hot()
        self.temp[1] = 48                                             # below the limit
        self.go(ctl, 5)
        r.state.body_height = .08
        self.go(ctl, 60)
        self.assertEqual((ctl.heat.state, r.actions), ("hot", []))

    def test_warm_no_tricks_but_walks(self):
        ctl, r = self.hot()
        self.temp[1] = 51
        self.go(ctl, 10)
        self.assertIn("warm", ctl.api("/api/action", {"name": "heart"})["error"])
        self.go(ctl, 60)
        self.assertNotIn("standdown", r.actions)
        self.assertNotIn("stretch", r.actions)

    def test_remote_and_joystick_are_not_interrupted(self):
        ctl, r = self.hot(auto=False)
        self.temp[1] = 53
        r.remote = True
        self.go(ctl, 10)
        self.assertEqual(r.actions, [])
        r.remote = False
        self.go(ctl, 6)
        self.assertEqual(r.actions, ["standdown"])


if __name__ == "__main__":
    unittest.main()
