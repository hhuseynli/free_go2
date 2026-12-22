"""Recording -> speech server -> command. Real HTTP on localhost, a made-up speech model, no robot."""
import json
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

import ears
import stt_server
import wander
from test_neo import Base


def tone(sec, amp):
    t = np.arange(int(sec * ears.RATE)) / ears.RATE
    return (np.sin(2 * np.pi * 300 * t) * amp + np.random.default_rng(0).normal(0, 40, len(t))).astype(np.int16)


class CutterTest(unittest.TestCase):
    def cut(self, pcm):
        c, out = ears.Cutter(), []
        for i in range(0, len(pcm) - ears.FRAME + 1, ears.FRAME):
            p = c.push(pcm[i:i + ears.FRAME])
            if p is not None:
                out.append(len(p) / ears.RATE)
        return out

    def test_pieces(self):
        got = self.cut(np.concatenate([tone(1, 0), tone(1.2, 5000), tone(1.5, 0), tone(.5, 5000), tone(1, 0)]))
        self.assertEqual(len(got), 2)
        self.assertTrue(1.2 < got[0] < 2.4)
        self.assertEqual(self.cut(tone(5, 0)), [])
        self.assertEqual(self.cut(np.concatenate([tone(1, 0), tone(.06, 5000), tone(1, 0)])), [])       # a click
        self.assertLessEqual(max(self.cut(np.concatenate([tone(1, 0), tone(15, 5000)]))), 6.01)


class TalkTest(Base):
    def setUp(self):
        super().setUp()
        self.text = "come here"
        self.stt = stt_server.serve(lambda data: (self.text, "en"), 0, "127.0.0.1")
        threading.Thread(target=self.stt.serve_forever, daemon=True).start()
        self.addCleanup(self.stt.server_close)
        self.addCleanup(self.stt.shutdown)
        self.url = "http://127.0.0.1:%d" % self.stt.server_address[1]

    def test_hold_to_talk(self):
        ctl, r = self.world()
        self.assertFalse(ctl.talk(b"x", "audio/webm")["ok"])                       # no server set
        ctl.args.stt = self.url
        self.text = "stretch please"
        self.assertEqual(ctl.talk(b"x", "audio/webm")["command"], "stretch")
        self.assertEqual(r.actions, ["stretch"])
        self.text = "what is the weather"
        self.assertIn("do not know", ctl.talk(b"x", "audio/webm")["error"])
        self.text = ""
        self.assertFalse(ctl.talk(b"x", "audio/webm")["ok"])
        ctl.args.stt = "http://127.0.0.1:1"                                         # the PC is off
        self.assertIn("does not answer", ctl.talk(b"x", "audio/webm")["error"])

    def test_server_answers_again(self):
        ears.post(self.url + "/stt", b"abc", "audio/wav")
        self.assertEqual(ears.post(self.url + "/stt", b"abc", "audio/wav")["text"], "come here")

    def test_ears_go_on_without_network(self):
        said = []
        a = SimpleNamespace(wav="x", stt="http://127.0.0.1:1", neo="http://127.0.0.1:1", device="")
        pcm = np.concatenate([tone(1, 0), tone(1, 5000), tone(1, 0), tone(1, 5000), tone(1, 0)])
        with patch.object(ears, "frames", lambda a: (pcm[i:i + ears.FRAME] for i in range(0, len(pcm) - ears.FRAME, ears.FRAME))):
            ears.listen(a, lambda *q: said.append(q))
        self.assertEqual(len(said), 2)
        self.assertTrue(all(q[0] == "not understood:" for q in said))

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
        self.assertEqual(ears.post(base + "/api/talk", b"abc", "audio/webm")["command"], "hello")
        ctl.audio.status.return_value = {"playing": True, "names": []}
        self.assertEqual(ears.post(base + "/api/status_short", b"{}"), {"playing": True})
        self.assertEqual(ears.post(base + "/api/voice", json.dumps({"text": "stop"}).encode())["command"], "stop")


if __name__ == "__main__":
    unittest.main()
