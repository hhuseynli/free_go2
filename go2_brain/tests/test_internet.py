"""Neo over the internet: late joystick commands, and a tunnel that must not skip the login. No robot."""
import http.client
import json
import os
import queue
import tempfile
import threading
import time
from unittest.mock import patch

import login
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
        for h in ({"Host": "neo.example.ts.net"}, {"Host": host, "X-Forwarded-For": "100.1.2.3"}, {"Host": host, "Via": "1.1 x"},
                  {"Host": host, "Cf-Connecting-Ip": "1.2.3.4"}, {"Host": ""}):
            self.assertEqual(self.ask("GET", "/api/status", headers=h)[0], 401, h)
            self.assertEqual(self.ask("POST", "/api/joy", "{}", h)[0], 401, h)
            self.assertEqual(self.ask("POST", "/api/stop", "{}", h)[0], 200, h)                # STOP works for everybody

    FAR = {"Host": "neo.example.com", "Cf-Connecting-Ip": "9.9.9.9"}

    def test_strangers_cannot_choose_the_password_or_lock_out_his_own_wifi(self):
        d = tempfile.mkdtemp()
        lg = self.ctl.login = login.Login(os.path.join(d, "l.json"), log=lambda *a: None)
        say = lambda pw, h: json.loads(self.ask("POST", "/api/login", json.dumps({"password": pw}), h)[2])
        self.assertFalse(say("strangers1", self.FAR)["ok"])
        self.assertFalse(lg.is_set())
        self.assertTrue(say("right-one-1", {})["ok"])
        with patch.object(login, "_hash", lambda p, s: p.encode()):
            lg.d["hash"] = "cmlnaHQtb25lLTE="
            for i in range(login.ALL_TRIES + 2):
                self.assertFalse(say("wrong", dict(self.FAR, **{"Cf-Connecting-Ip": "9.9.9.%d" % i}))["ok"])
            self.assertIn("Too many", say("right-one-1", self.FAR)["error"])
            self.assertTrue(say("right-one-1", {})["ok"])

    def test_the_key_of_a_phone_only_travels_encrypted(self):
        self.assertIn("; Secure", login.cookie("x", True))
        self.assertNotIn("Secure", login.cookie("x"))

    def test_the_internet_gets_no_joystick_without_a_time(self):
        self.assertTrue(json.loads(self.ask("POST", "/api/joy", '{"vx": 0.5}', self.FAR)[2])["late"])
        self.assertEqual(self.ctl.joy, (0., 0., 0.))

    def test_pictures_one_by_one(self):
        q = queue.Queue()
        self.ctl.args.sim = False
        self.ctl.shots = {w: wander.Shots(lambda: iter(q.get, None)) for w in (False, True)}
        q.put(b"ONE")
        c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=5)
        def get(n):
            c.request("GET", "/shot?tall&n=%s" % n)
            r = c.getresponse()
            return r.status, r.getheader("X-N"), r.read()
        self.assertEqual(get(-1), (200, "1", b"ONE"))
        threading.Timer(.2, q.put, (b"TWO",)).start()
        self.assertEqual(get(1), (200, "2", b"TWO"))                  # waits for the next one, never the same again
        q.put(None)
        self.assertEqual(get("x&&=")[0] in (200, 503), True)

    def test_an_old_picture_is_not_shown_again(self):
        s = wander.Shots(lambda: iter([b"OLD"]))
        s._run()
        self.assertIsNone(s.jpeg)

    def test_the_phone_gets_his_clock(self):
        self.assertFalse(json.loads(self.ask("GET", "/api/status?app=1")[2])["far"])
        self.assertTrue(json.loads(self.ask("GET", "/api/status?app=1", headers=self.FAR)[2])["far"])
        d = json.loads(self.ask("GET", "/api/status?app=1")[2])
        self.assertAlmostEqual(d["clk"], time.monotonic(), delta=2.)
