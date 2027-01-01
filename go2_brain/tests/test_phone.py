"""The phone app's files and the web server around them. Real HTTP(S) on localhost, no robot."""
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

import wander
from tests.test_neo import Base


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

    def test_scene_for_the_3d_picture(self):
        code, kind, data = self.ask("GET", "/api/scene.json?have=0")
        d = json.loads(data)
        self.assertEqual((code, kind), (200, "application/json"))
        self.assertLessEqual({"key", "people", "pose", "q", "path", "lines", "charger", "state"}, set(d))
        self.assertEqual(set(json.loads(self.ask("GET", "/api/scene.json?me=1")[2])), {"q", "state", "pose"})
        self.assertEqual(self.ask("GET", "/api/scene.json?have=x%22&&=")[0], 200)
        self.assertEqual(json.loads(self.ask("GET", "/api/view.json?wide")[2]), None)                # no picture yet
        self.assertIsInstance(json.loads(self.ask("GET", "/api/scene.json?have=0")[2]).get("names", []), list)

    def test_the_app_keeps_every_file_it_needs(self):
        here = os.path.join(wander.HERE, "phone")
        with open(os.path.join(here, "sw.js")) as f:
            kept = set(re.findall(r'"(/[^"]*)"', f.read().split("FILES = [")[1].split("]")[0]))
        text = "".join(open(os.path.join(here, n)).read() for n in ("index.html", "app.js", "app.css", "twin.js", "faces.js", "wifi.js"))
        for path in set(re.findall(r'["(](/[a-z0-9-]+\.(?:js|css|webp|bin))[")]', text)) - {"/sw.js"}:
            self.assertIn(path, wander.PHONE)
            self.assertIn(path, kept)

    def test_new_faces_have_their_own_address(self):
        self.ctl.new_faces = lambda: {"rev": "r", "new": [{"id": "1", "photos": ["JPEG"]}]}
        self.assertEqual(json.loads(self.ask("GET", "/api/people/new")[2])["rev"], "r")
        for path in ("/api/status", "/api/status?app=1", "/api/people", "/api/people?short=1", "/api/scene.json?have=0"):
            self.assertNotIn(b"JPEG", self.ask("GET", path)[2], path)

    def test_how_the_learning_goes_is_in_the_short_answer(self):
        import faces
        with patch.object(threading.Thread, "start"):
            self.ctl.faces = faces.FaceID(Mock(), faces.Book("/nowhere/x"), None, Mock())
        d = json.loads(self.ask("GET", "/api/people?short=1")[2])
        self.assertEqual((d["learning"]["looks"], d["learning"]["best"], d["learning"]["needed"]), (0, None, faces.SHARP))
        for do in ("join", "unlearn"):
            self.assertIn("error", json.loads(self.ask("POST", "/api/people", json.dumps(dict(do=do, id="x", name="Nobody")))[2]))

    def test_questions_never_block_stop(self):
        """STOP while a question is open: the page does not freeze, and what was asked is never sent."""
        if not shutil.which("node"):
            self.skipTest("node")
        here = os.path.dirname(os.path.abspath(__file__))
        r = subprocess.run(["node", os.path.join(here, "app_ask.js")] + [os.path.join(wander.HERE, "phone", n) for n in ("app.js", "faces.js", "wifi.js")], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, timeout=60)
        self.assertEqual(r.returncode, 0, r.stdout.decode())

    def test_other_web_pages_cannot_drive_it(self):
        self.ctl.auto = True
        own = "http://127.0.0.1:%d" % self.port
        for o in ("https://evil.example", "null", "http://127.0.0.1:1"):
            self.assertEqual(self.ask("POST", "/api/stop", "{}", {"Origin": o})[0], 403, o)
        self.assertTrue(self.ctl.auto)
        self.assertEqual(self.ask("POST", "/api/stop", "{}", {"Origin": own})[0], 200)
        self.assertFalse(self.ctl.auto)
        self.assertEqual(self.ask("POST", "/api/stop", "{}")[0], 200)              # programs on the robot send no Origin

    def test_only_pictures_of_people_may_be_big(self):
        self.ctl.faces = Mock()
        self.ctl.faces.upload.return_value = None
        body = json.dumps(dict(do="upload", name="X", consent=True, pictures=["a" * 2_000_000] * 6))
        self.assertTrue(json.loads(self.ask("POST", "/api/people", body)[2])["ok"])
        self.assertEqual(len(self.ctl.faces.upload.call_args[0][3]), 6)
        for path, n in (("/api/people", 12_300_000), ("/api/voice", 100_001), ("/api/people?x", 100_001)):
            c = http.client.HTTPConnection("127.0.0.1", self.port, timeout=5)
            c.putrequest("POST", path)
            c.putheader("Content-Length", str(n))
            c.endheaders()
            self.assertEqual(c.getresponse().status, 413, path)
        self.assertEqual(self.ask("POST", "/api/people", "{}", {"Origin": "https://evil.example"})[0], 403)
        self.ctl.faces = None
        self.assertEqual(json.loads(self.ask("GET", "/api/people?short=1")[2])["on"], False)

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
