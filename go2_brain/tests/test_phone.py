"""The phone app's files and the web server around them. Real HTTP(S) on localhost, no robot."""
import base64
import http.client
import json
import os
import re
import shutil
import ssl
import subprocess
import tempfile
import threading
import unittest
from unittest.mock import Mock, patch

import numpy as np

import wander
from test_neo import Base


class ServerTest(Base):
    def setUp(self):
        super().setUp()
        self.ctl, self.r = self.world()
        self.made = []

        def on_a_free_port(cls):
            return lambda addr, h: self.made.append(cls(("127.0.0.1", 0), h)) or self.made[-1]
        self.tls = None
        if shutil.which("openssl"):
            d = tempfile.mkdtemp()
            self.tls = (os.path.join(d, "c.pem"), os.path.join(d, "k.pem"), 0)
            subprocess.run(["openssl", "req", "-x509", "-newkey", "rsa:2048", "-nodes", "-days", "2", "-subj", "/CN=localhost",
                            "-out", self.tls[0], "-keyout", self.tls[1]], check=True, capture_output=True)
        with patch.object(wander, "ThreadingHTTPServer", on_a_free_port(wander.ThreadingHTTPServer)), \
                patch.object(wander, "TLSServer", on_a_free_port(wander.TLSServer)):
            wander.serve(self.ctl, 0, self.tls)
        for s in self.made:
            self.addCleanup(s.server_close)
            self.addCleanup(s.shutdown)
        self.port = self.made[0].server_address[1]

    def ask(self, method, path, body=None, headers=None, con=None):
        c = con or http.client.HTTPConnection("127.0.0.1", self.port, timeout=5)
        c.request(method, path, body, headers or {})
        r = c.getresponse()
        return r.status, r.getheader("Content-Type"), r.read()

    def test_files(self):
        for path in wander.PHONE:
            code, kind, data = self.ask("GET", path)
            self.assertEqual((code, kind), (200, wander.PHONE[path][1]), path)
            self.assertTrue(data)
        self.assertIn(b"Neo", self.ask("GET", "/?x=1")[2])
        for path in ("/../wander.py", "/phone/app.js", "/wander.py", "/%2e%2e/wander.py", "/faces/people.json", "/push/vapid.pem", "/app.js/../../wander.py"):
            self.assertEqual(self.ask("GET", path)[0], 404, path)

    def test_the_app_asks_for_files_that_exist(self):
        here = os.path.join(wander.HERE, "phone")
        with open(os.path.join(here, "manifest.webmanifest")) as f:
            for i in json.load(f)["icons"]:
                self.assertIn(i["src"], wander.PHONE)
        with open(os.path.join(here, "index.html")) as f:
            self.assertNotIn("//cdn", f.read())

    def test_map_for_the_3d_picture(self):
        g = self.ctl.grid
        g.clear()
        code, kind, data = self.ask("GET", "/api/map.json")
        self.assertEqual((code, kind, json.loads(data)["w"]), (200, "application/json", 0))
        g._keep_inside(0.0, 0.0)
        g.pose = (1.0, 0.5, 0.0)
        (a, b), (c, d) = g.cell(0, 0), g.cell(4, 2)
        g.known[a:c, b:d] = True
        for q in (np.s_[a:c, b:b + 2], np.s_[a:c, d - 2:d], np.s_[a:a + 2, b:d], np.s_[c - 2:c, b:d]):      # walls all around
            g.ev[q] = g.EV_MAX
        g.known[c + 20:c + 40, b:d] = True                                                  # a shred seen through glass
        self.ctl.walls.lines = [(1.0, 0.0, 1.0, 1.0)]
        m = json.loads(self.ask("GET", "/api/map.json")[2])
        cells = np.frombuffer(base64.b64decode(m["cells"]), np.uint8).reshape(m["h"], m["w"])
        self.assertEqual((m["w"], m["h"], m["res"]), (40, 20, 0.1))
        self.assertAlmostEqual(m["x0"], 0.0, 2)
        self.assertTrue((cells[0] == 2).all() and (cells[:, -1] == 2).all() and (cells[1:-1, 1:-1] == 1).all())
        self.assertEqual((m["lines"], m["pose"]), ([[1.0, 0.0, 1.0, 1.0]], [1.0, 0.5, 0.0]))

    def test_the_app_keeps_every_file_it_needs(self):
        here = os.path.join(wander.HERE, "phone")
        with open(os.path.join(here, "sw.js")) as f:
            kept = set(re.findall(r'"(/[^"]*)"', f.read().split("FILES = [")[1].split("]")[0]))
        text = "".join(open(os.path.join(here, n)).read() for n in ("index.html", "app.js", "app.css"))
        for path in set(re.findall(r'["(](/[a-z0-9-]+\.(?:js|css|webp))[")]', text)) - {"/sw.js"}:
            self.assertIn(path, wander.PHONE)
            self.assertIn(path, kept)

    def test_other_web_pages_cannot_drive_it(self):
        self.ctl.auto = True
        own = "http://127.0.0.1:%d" % self.port
        for o in ("https://evil.example", "null", "http://127.0.0.1:1"):
            self.assertEqual(self.ask("POST", "/api/stop", "{}", {"Origin": o})[0], 403, o)
        self.assertTrue(self.ctl.auto)
        self.assertEqual(self.ask("POST", "/api/stop", "{}", {"Origin": own})[0], 200)
        self.assertFalse(self.ctl.auto)
        self.assertEqual(self.ask("POST", "/api/stop", "{}")[0], 200)              # programs on the robot send no Origin

    def test_https_and_a_phone_that_hangs(self):
        if self.tls is None:
            self.skipTest("openssl")
        import socket
        port = self.made[1].server_address[1]
        slow = socket.create_connection(("127.0.0.1", port))                       # connects and says nothing
        self.addCleanup(slow.close)
        ctx = ssl._create_unverified_context()
        c = http.client.HTTPSConnection("127.0.0.1", port, timeout=5, context=ctx)
        self.assertEqual(self.ask("GET", "/", con=c)[0], 200)
        c = http.client.HTTPSConnection("127.0.0.1", port, timeout=5, context=ctx)
        self.assertEqual(self.ask("POST", "/api/stop", "{}", {"Origin": "https://127.0.0.1:%d" % port}, con=c)[0], 200)

    def test_bad_certificate_does_not_stop_the_robot(self):
        n = threading.active_count()
        with patch.object(wander, "ThreadingHTTPServer", lambda *a: Mock()):
            wander.serve(self.ctl, 0, ("/nowhere", "/nowhere", 0))
        self.assertGreaterEqual(threading.active_count(), n - 1)
        self.assertIn("HTTPS is off", self.ctl.log.call_args[0][0])


if __name__ == "__main__":
    unittest.main()
