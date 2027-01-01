"""Neo over the internet: late joystick commands, and a tunnel that must not skip the login. No robot."""
import json
import time
from unittest.mock import patch

import wander
from tests.test_neo import Base
from tests.test_phone import ServerTest as Server


class LateJoystick(Base):
    def setUp(self):
        super().setUp()
        self.ctl, self.r = self.world()
        self.n = 0

    def joy(self, vx, age=0.1, n=None, page="a"):
        self.n += 1
        return self.ctl.api("/api/joy", {"vx": vx, "at": time.monotonic() - age, "n": self.n if n is None else n, "page": page})

    def test_a_fresh_one_drives_and_the_answer_is_small(self):
        self.assertEqual(self.joy(.5), {"ok": True})
        self.assertEqual(self.ctl.joy[0], .5)

    def test_a_late_one_does_not(self):
        for age in (wander.JOY_LATE + .1, 5., -3.):
            self.assertEqual(self.joy(.5, age), {"ok": False, "late": True})
            self.assertEqual(self.ctl.joy, (0., 0., 0.))

    def test_one_that_overtook_the_finger_letting_go(self):
        self.joy(.5, n=1)
        self.joy(0., n=3)
        self.assertTrue(self.joy(.5, n=2)["late"])
        self.assertEqual(self.ctl.joy[0], 0.)

    def test_letting_go_counts_however_old(self):
        self.joy(.5)
        self.assertTrue(self.joy(0., age=4.)["ok"])
        self.assertEqual(self.ctl.joy[0], 0.)

    def test_from_before_stop(self):
        self.ctl.api("/api/stop", {})
        self.assertTrue(self.joy(.5, age=.2)["late"])
        self.clock.t += .02                     # the tests have their own clock
        self.assertTrue(self.joy(.5, age=0.)["ok"])

    def test_two_phones_do_not_mix(self):
        self.joy(.5, n=90)
        self.assertTrue(self.joy(.3, n=1, page="b")["ok"])

    def test_nonsense_never_drives(self):
        for bad in ({"at": "x"}, {"at": None}, {"at": float("nan")}, {"at": float("inf")}, {"n": None}, {"n": float("inf")}, {"page": None, "n": "y"}):
            self.assertFalse(self.ctl.api("/api/joy", dict({"vx": .5, "at": time.monotonic(), "n": 5, "page": "z"}, **bad))["ok"], bad)
            self.assertEqual(self.ctl.joy, (0., 0., 0.))


class Tunnel(Server):
    """The login behind a tunnel or proxy that runs on Neo."""
    def test_a_tunnel_on_neo_does_not_skip_the_login(self):
        class Login:
            def inside(self, cookie): return False
            def is_set(self): return True
        self.ctl.login = Login()
        host = "127.0.0.1:%d" % self.port
        self.assertEqual(self.ask("GET", "/api/status")[0], 200)                              # ears.py
        for h in ({"Host": "neo.example.ts.net"}, {"Host": host, "X-Forwarded-For": "100.1.2.3"}, {"Host": host, "Tailscale-User-Login": "a@b"},
                  {"Host": host, "Cf-Connecting-Ip": "1.2.3.4"}, {"Host": ""}):
            self.assertEqual(self.ask("GET", "/api/status", headers=h)[0], 401, h)
            self.assertEqual(self.ask("POST", "/api/joy", "{}", h)[0], 401, h)
            self.assertEqual(self.ask("POST", "/api/stop", "{}", h)[0], 200, h)                # STOP works for everybody

    def test_the_phone_gets_his_clock(self):
        d = json.loads(self.ask("GET", "/api/status?app=1")[2])
        self.assertAlmostEqual(d["clk"], time.monotonic(), delta=2.)
