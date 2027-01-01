"""Alerts and life without network. No robot, no internet."""
import tempfile
from http.server import BaseHTTPRequestHandler, HTTPServer
import time
import threading
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

import alerts
from dispenser import Dispenser, DispenserClient
from tests.test_neo import Base

PHONE = {"endpoint": "https://fcm.googleapis.com/fcm/send/abc", "keys": {}}


class AlertsTest(unittest.TestCase):
    def setUp(self):
        self.t = 1000.0
        self.sent, self.online = [], True

        def send(sub, data):
            if not self.online:
                raise OSError("no network")
            self.sent.append(data)
        self.push = alerts.Push(tempfile.mkdtemp(), Mock(), send)
        self.a = alerts.Alerts(self.push, Mock(), lambda: self.t, background=False)

    def test_waits_for_the_network_but_not_forever(self):
        self.assertTrue(self.push.add(PHONE))
        self.online = False
        self.a.add("empty", "Empty")
        self.assertEqual(self.a.flush(), 1)
        self.t += 60
        self.online = True
        self.assertEqual((self.a.flush(), len(self.sent)), (0, 1))
        self.online = False
        self.a.add("fell", "Fell")
        self.a.flush()
        self.t += alerts.EXPIRE_S + 1
        self.online = True
        self.assertEqual((self.a.flush(), len(self.sent)), (0, 1))                   # too old: dropped
        self.assertEqual([q["kind"] for q in self.a.list()], ["empty", "fell"])      # the app still shows it

    def test_not_again_and_again(self):
        self.assertTrue(self.a.add("x", "X"))
        self.assertFalse(self.a.add("x", "X"))
        self.a.over("x")
        self.assertTrue(all(q.get("over") for q in self.a.list() if q["kind"] == "x"))
        self.assertTrue(self.a.add("x", "X"))

    def test_only_push_services(self):
        for bad in ("http://fcm.googleapis.com/x", "https://192.168.1.1/x", "https://evilgoogleapis.com/x", "https://a.b/?fcm.googleapis.com"):
            self.assertFalse(self.push.add({"endpoint": bad}), bad)
        self.assertFalse(self.push.add("x"))

    def test_a_phone_really_gets_it(self):
        """The whole way but the push service itself: signed, encrypted, sent - and read as a phone reads it."""
        try:
            alerts.Push(tempfile.mkdtemp(), Mock())      # finds the library
            import http_ece
            import pywebpush  # noqa: F401
        except ImportError:
            self.skipTest("pywebpush")
        import base64
        from cryptography.hazmat.backends import default_backend
        from cryptography.hazmat.primitives.asymmetric import ec
        from cryptography.hazmat.primitives.serialization import Encoding, PublicFormat
        got = []

        class Service(BaseHTTPRequestHandler):
            def do_POST(self):
                got.append((self.headers, self.rfile.read(int(self.headers["Content-Length"]))))
                self.send_response(201)
                self.end_headers()

            def log_message(self, *a):
                pass
        srv = HTTPServer(("127.0.0.1", 0), Service)
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        self.addCleanup(srv.shutdown)
        key, auth = ec.generate_private_key(ec.SECP256R1(), default_backend()), b"0123456789abcdef"
        b64 = lambda b: base64.urlsafe_b64encode(b).rstrip(b"=").decode()  # noqa: E731
        p = alerts.Push(tempfile.mkdtemp(), Mock())
        p.subs = [{"endpoint": "http://127.0.0.1:%d/x" % srv.server_port, "keys": {
            "p256dh": b64(key.public_key().public_bytes(Encoding.X962, PublicFormat.UncompressedPoint)), "auth": b64(auth)}}]
        self.assertEqual(p.test(wait=0.), 1)
        t = time.time() + 5
        while not got and time.time() < t:
            time.sleep(.02)
        head, data = got[0]
        self.assertIn("Test alert", http_ece.decrypt(data, private_key=key, auth_secret=auth).decode())
        self.assertIn("vapid", head["Authorization"])

    def test_real_keys(self):
        try:
            alerts.Push(tempfile.mkdtemp(), Mock())      # finds the library
            import pywebpush  # noqa: F401
        except ImportError:
            self.skipTest("pywebpush")
        d = tempfile.mkdtemp()
        k = alerts.Push(d, Mock()).key
        self.assertEqual(len(k), 87)
        self.assertEqual(alerts.Push(d, Mock()).key, k)

    def test_links(self):
        log = Mock()
        k = alerts.Links("http://10.0.0.1:9000", log, background=False)
        self.assertEqual(k.stt, ("10.0.0.1", 9000))
        with patch.object(alerts.Links, "reach", return_value=False):
            k.check()
        self.assertEqual(k.state, {"internet": False, "stt": False})
        self.assertEqual(log.call_count, 2)
        with patch.object(alerts.Links, "reach", side_effect=lambda h, p: h == "web.push.apple.com"):
            k.check()
        self.assertTrue(k.state["internet"])                        # 1.1.1.1 is blocked, the rest is not


class OfflineTest(Base):
    def test_wanders_and_greets_without_any_network(self):
        """Dispenser, internet and speech server are all gone: it wanders, meets people and says no to a card."""
        from tests.test_greet import GreetTest

        def prepare(ctl):
            real = Dispenser(client=DispenserClient("127.0.0.1:1", timeout=.2), log=Mock(), poll=.01)
            ctl.disp = real.start()
            ctl.args.stt = "http://127.0.0.1:1"
        ctl, r = GreetTest.meet(self, 1, prepare=prepare)
        import time as _t
        t0 = self.clock.t
        while ctl.state == "GREET" and self.clock.t - t0 < 60:
            self.clock.t += .1
            ctl.step(self.clock.t)
            _t.sleep(.005)
        self.assertEqual([c[0][0] for c in ctl.audio.play.call_args_list][-1], "sorry_1")
        self.go(ctl, 90)
        self.assertIn(ctl.state, ("WANDER", "GREET"))
        self.assertIn("cards", [a["kind"] for a in ctl.alerts.list()])

    def test_what_it_reports(self):
        ctl, r = self.world(battery=14)
        self.go(ctl, 15)
        self.assertEqual(ctl.alerts.list(), [])
        self.go(ctl, 10)
        self.assertEqual([a["kind"] for a in ctl.alerts.list()], ["battery"])
        r.state = SimpleNamespace(body_height=.3, mode=0, imu_state=SimpleNamespace(rpy=[1.5, 0, 0]))
        self.go(ctl, 4)
        self.assertEqual(ctl.alerts.list()[-1]["text"], "Neo fell over")
        ctl.disp = Mock()
        ctl.disp.status.return_value = {"online": True, "device": {"cards_available": False}, "last": None}
        self.go(ctl, 8)
        self.assertEqual(ctl.alerts.list()[-1]["kind"], "empty")


if __name__ == "__main__":
    unittest.main()
