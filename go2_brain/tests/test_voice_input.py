"""Hold to announce: a recording -> his speaker, never a command. Real HTTP on localhost, a made-up speech-to-text, no robot."""
import http.client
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

    def test_hold_to_announce(self):
        ctl, r = self.world()
        ctl.args.stt, self.text = self.url, "Neo stretch"
        ctl.audio.status.return_value = {"ok": True}
        ctl.audio.announce.return_value = 1.0
        self.assertEqual(ctl.talk(recording()), {"ok": True, "secs": 1.0})
        self.assertEqual((r.actions, self.asked), ([], []))                        # no command, whatever is said: nobody even listens to it
        ctl.audio.announce.return_value = None                                     # the queue is full
        self.assertFalse(ctl.talk(recording())["ok"])
        ctl.audio.announce.side_effect = EOFError
        self.assertIn("cannot be played", ctl.talk(b"")["error"])
        ctl.audio.status.return_value = {"ok": False}
        self.assertIn("speaker", ctl.talk(recording())["error"])
        ctl.audio = None
        self.assertFalse(ctl.talk(recording())["ok"])

    def test_over_http(self):
        ctl, r = self.world()
        ctl.audio.status.return_value = {"ok": True}
        ctl.audio.announce.return_value = 1.0
        made = []
        real = wander.ThreadingHTTPServer
        with patch.object(wander, "ThreadingHTTPServer", side_effect=lambda *a: made.append(real(("127.0.0.1", 0), a[1])) or made[0]):
            wander.serve(ctl, 0)
        self.addCleanup(made[0].shutdown)
        base = "http://127.0.0.1:%d" % made[0].server_address[1]
        with urllib.request.urlopen(urllib.request.Request(base + "/api/talk", recording(), {"Content-Type": "audio/wav"}), timeout=5) as q:
            self.assertEqual(json.loads(q.read())["secs"], 1.0)
        c = http.client.HTTPConnection("127.0.0.1", made[0].server_address[1], timeout=5)      # one connection, many questions
        for k in range(3):
            c.request("GET", "/api/login")
            self.assertEqual(c.getresponse().read()[:1], b"{")
            sock = c.sock if k == 0 else sock
            self.assertIs(c.sock, sock)
        c.request("POST", "/api/stop", b"{}", {"Content-Type": "application/json"})
        self.assertTrue(json.loads(c.getresponse().read())["ok"])
        c.close()
        ctl.audio.status.return_value = {"playing": True, "names": []}
        self.assertEqual(ears.post(base + "/api/status_short", {}, 5), {"playing": True})
        self.assertEqual(ears.post(base + "/api/voice", {"texts": ["stop"]}, 5)["command"], "stop")
        with urllib.request.urlopen(base + "/api/status?app=1", timeout=5) as q:                  # the phone asks 4-5 times a second
            d = q.read()
        self.assertLess(len(d), 12000)
        self.assertTrue(json.loads(d)["status"]["state"])


if __name__ == "__main__":
    unittest.main()
