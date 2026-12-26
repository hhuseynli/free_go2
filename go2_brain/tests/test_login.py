"""The login of the app, over real connections. 127.0.0.2 stands for a phone: only 127.0.0.1 is Neo himself."""
import http.client
import json
import os
import stat
import tempfile
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import login
import wander

PW = "correct horse"


class WebTest(unittest.TestCase):
    def setUp(self):
        self.file = os.path.join(tempfile.mkdtemp(), "login.json")
        self.said, self.t = [], 1e9
        self.ctl = Mock(args=SimpleNamespace(sim=True), cam=None)
        self.ctl.api.side_effect = lambda path, body: {"ok": True, "status": {"state": "STOPPED", "secret": 1}}
        self.ctl.people.return_value = {"people": ["Leyla"]}
        self.ctl.login = self.new()
        made, cls = [], wander.ThreadingHTTPServer
        with patch.object(wander, "ThreadingHTTPServer", lambda addr, h: made.append(cls(("0.0.0.0", 0), h)) or made[-1]):
            wander.serve(self.ctl, 0)
        self.addCleanup(made[0].server_close)
        self.addCleanup(made[0].shutdown)
        self.port = made[0].server_address[1]

    def new(self):
        return login.Login(self.file, self.said.append, lambda: self.t)

    def ask(self, path, body=None, key=None, who="127.0.0.2", **headers):
        c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=10, source_address=(who, 0))
        self.addCleanup(c.close)
        if key:
            headers["Cookie"] = "other=1; %s=%s" % (login.COOKIE, key)
        c.request("GET" if body is None else "POST", path, None if body is None else json.dumps(body), headers)
        r = c.getresponse()
        data, self.cookie = r.read(), r.getheader("Set-Cookie")
        self.where = r.getheader("Location")
        return r.status, data

    def enter(self, **body):
        code, data = self.ask("/api/login", body)
        d = json.loads(data)
        return d["ok"] and self.cookie.split(";")[0].partition("=")[2], d.get("error")

    PRIVATE = ("/api/status?app=1", "/api/status", "/api/people", "/api/people/new", "/api/wifi", "/api/map.png", "/api/scene.json", "/api/view.json", "/front", "/both", "/stream", "/nothing")

    def closed(self, key=None):
        self.ctl.api.reset_mock()
        for path in self.PRIVATE:
            code, data = self.ask(path, key=key)
            self.assertEqual((code, json.loads(data).get("login")), (401, True), path)
        for path in ("/api/auto", "/api/action", "/api/drive", "/api/people", "/api/wifi", "/api/talk", "/api/status", "/api/status_short", "/api/stop/", "/api/stop?x"):
            self.assertEqual(self.ask(path, {"on": True}, key)[0], 401, path)
        self.assertEqual(self.ask("/classic", key=key)[0], 302)
        self.assertEqual(self.where, "/login")
        self.ctl.api.assert_not_called()

    def test_nothing_without_a_login(self):
        self.closed()                                            # no password yet: not open either
        self.enter(password=PW)
        self.closed()
        self.closed("made-up")

    def test_stop_always_works_and_tells_nothing(self):
        for _ in range(2):
            code, data = self.ask("/api/stop", {})
            self.assertEqual((code, json.loads(data)), (200, {"ok": True}))
            self.assertEqual(self.ctl.api.call_args[0], ("/api/stop", {}))
            self.enter(password=PW)
        self.assertEqual(self.ask("/api/stop", {}, Origin="http://evil.example")[0], 403)

    def test_choose_log_in_and_use(self):
        self.assertEqual(json.loads(self.ask("/api/login")[1]), {"set": False, "in": False})
        self.assertIn("at least 8", self.enter(password="short")[1])
        self.assertFalse(self.ctl.login.is_set())
        key, _ = self.enter(password=PW)
        self.assertTrue(all(w in self.cookie for w in ("HttpOnly", "SameSite=Lax", "Path=/")))
        self.assertIn("not right", self.enter(password="another one")[1])      # nobody chooses it twice
        second, _ = self.enter(password=PW)
        for k in (key, second):
            self.assertEqual(self.ask("/api/people", key=k)[0], 200)
            self.assertEqual(self.ask("/api/auto", {"on": True}, k)[0], 200)
            self.assertEqual(self.ask("/classic", key=k)[0], 200)
            self.assertEqual(json.loads(self.ask("/api/login", key=k)[1]), {"set": True, "in": True})

    def test_the_apps_own_files_open(self):
        for path in ("/", "/app.js", "/sw.js", "/login", "/login?change", "/setup"):
            self.assertEqual(self.ask(path)[0], 200, path)

    def test_programs_on_neo_himself(self):
        self.assertEqual(self.ask("/api/status_short", {}, who="127.0.0.1")[0], 200)
        self.assertEqual(self.ask("/api/status?app=1", who="127.0.0.1")[0], 200)

    def test_a_restart_and_half_a_year(self):
        key, _ = self.enter(password=PW)
        self.ctl.login = self.new()
        self.assertEqual(self.ask("/api/people", key=key)[0], 200)
        self.t += login.KEEP_S + 1
        self.assertEqual(self.ask("/api/people", key=key)[0], 401)

    def test_change_and_log_out(self):
        a, b = self.enter(password=PW)[0], self.enter(password=PW)[0]
        self.assertFalse(self.enter(password="wrong one", new="a new password")[0])
        self.assertIn("at least 8", self.enter(password=PW, new="x")[1])
        c, _ = self.enter(password=PW, new="a new password")
        self.assertEqual([self.ask("/api/people", key=k)[0] for k in (a, b, c)], [401, 401, 200])
        self.assertFalse(self.enter(password=PW)[0])
        d, _ = self.enter(password="a new password")
        self.ask("/api/login", {"out": True}, d)
        self.assertIn("Max-Age=0", self.cookie)
        self.assertEqual([self.ask("/api/people", key=k)[0] for k in (c, d)], [200, 401])

    def test_guessing(self):
        self.enter(password=PW)
        for _ in range(login.TRIES):
            self.assertIn("not right", self.enter(password="wrong one")[1])
        self.assertIn("Wait", self.enter(password=PW)[1])                       # the right one too
        self.assertEqual(self.ask("/api/stop", {})[0], 200)
        self.t += login.WAIT_S + 1
        self.assertTrue(self.enter(password=PW)[0])

    def test_nothing_readable_is_kept(self):
        key, _ = self.enter(password=PW)
        self.enter(password="wrong secret")
        with open(self.file) as f:
            text = f.read() + repr(self.said)
        for s in (PW, key, "wrong secret"):
            self.assertNotIn(s, text)
        self.assertEqual(stat.S_IMODE(os.stat(self.file).st_mode), 0o600)

    def test_a_damaged_file_does_not_open_him(self):
        for text in ("", "{", "[]", "{}", '{"salt": "a"}', "null"):
            with open(self.file, "w") as f:
                f.write(text)
            self.ctl.login = self.new()
            self.assertIn("reset", self.enter(password=PW)[1], text)
            self.assertEqual(self.ask("/api/people")[0], 401)

    def test_odd_requests(self):
        for body in ({}, {"password": 5}, {"password": None}, {"password": "x" * 200}, {"password": PW, "new": 3}):
            self.assertFalse(self.enter(**body)[0], body)
        self.assertEqual(self.ask("/api/login", {"password": "x" * 9000})[0], 413)
        self.assertFalse(self.ctl.login.is_set())


if __name__ == "__main__":
    unittest.main()
