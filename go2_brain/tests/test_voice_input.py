"""Hold to talk: recording -> speech-to-text -> command. Real HTTP on localhost, a made-up speech-to-text, no robot."""
import io
import json
import threading
import unittest
import urllib.request
import wave
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from unittest.mock import patch

import numpy as np

import ears
import wander
from tests.test_neo import Base


def recording(rate=ears.RATE):
    b = io.BytesIO()
    with wave.open(b, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(rate)
        w.writeframes(np.zeros(rate, np.int16).tobytes())
    return b.getvalue()


class TalkTest(Base):
    def setUp(self):
        super().setUp()
        test = self
        self.text, self.asked = {}, []

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def do_POST(self):
                lang = json.loads(self.rfile.read(int(self.headers["Content-Length"])))["language"]
                test.asked.append(lang)
                b = json.dumps({"text": test.text.get(lang, "") if isinstance(test.text, dict) else test.text}).encode()
                self.send_response(200)
                self.send_header("Content-Length", str(len(b)))
                self.end_headers()
                self.wfile.write(b)
        srv = ThreadingHTTPServer(("127.0.0.1", 0), H)
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        self.addCleanup(srv.server_close)
        self.addCleanup(srv.shutdown)
        self.url = "http://127.0.0.1:%d" % srv.server_address[1]

    def test_hold_to_talk(self):
        ctl, r = self.world()
        self.assertFalse(ctl.talk(recording())["ok"])                              # no speech-to-text set
        ctl.args.stt = self.url
        self.text = "stretch please"                                               # the name is not needed
        self.assertEqual(ctl.talk(recording())["command"], "stretch")
        self.assertEqual(r.actions, ["stretch"])
        self.text = "what is the weather"
        self.assertIn("do not know", ctl.talk(recording())["error"])
        self.text = ""
        self.assertFalse(ctl.talk(recording())["ok"])
        for bad in (b"x", b"", recording(8000)):
            self.assertFalse(ctl.talk(bad)["ok"])
        ctl.args.stt = "http://127.0.0.1:1"                                         # it is not running
        self.assertIn("does not answer", ctl.talk(recording())["error"])

    def test_mixed_languages(self):
        ctl, r = self.world()
        ctl.args.stt = self.url
        self.text = {None: "", "az": "salam ver, davay", "ru": "салам вер"}
        self.assertEqual(ctl.talk(recording())["command"], "hello")
        self.assertEqual(self.asked[:2], [None, "az"])

    def test_over_http(self):
        ctl, r = self.world()
        ctl.args.stt = self.url
        self.text = "hello"
        made = []
        real = wander.ThreadingHTTPServer
        with patch.object(wander, "ThreadingHTTPServer", side_effect=lambda *a: made.append(real(("127.0.0.1", 0), a[1])) or made[0]):
            wander.serve(ctl, 0)
        self.addCleanup(made[0].shutdown)
        base = "http://127.0.0.1:%d" % made[0].server_address[1]
        with urllib.request.urlopen(urllib.request.Request(base + "/api/talk", recording(), {"Content-Type": "audio/wav"}), timeout=5) as q:
            self.assertEqual(json.loads(q.read())["command"], "hello")
        ctl.audio.status.return_value = {"playing": True, "names": []}
        self.assertEqual(ears.post(base + "/api/status_short", {}, 5), {"playing": True})
        self.assertEqual(ears.post(base + "/api/voice", {"texts": ["stop"]}, 5)["command"], "stop")
        with urllib.request.urlopen(base + "/api/status?app=1", timeout=5) as q:                  # the phone asks 4-5 times a second
            d = q.read()
        self.assertLess(len(d), 12000)
        self.assertTrue(json.loads(d)["status"]["state"])


if __name__ == "__main__":
    unittest.main()
