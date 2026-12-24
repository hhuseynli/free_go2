"""Tests for dispenser.py against a fake ESP32 (local HTTP server). Run from go2_brain/:
    python3 -m unittest tests.test_dispenser -v
"""
import json
import os
import sys
import threading
import time
import unittest
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import dispenser as D  # noqa: E402


class FakeESP:
    """Same API and state changes as the device page shows. outcome = what the next dispense does."""

    def __init__(self):
        self.lock = threading.Lock()
        self.s = {"ok": True, "state": "idle", "last_result": "none", "dispense_id": 0,
                  "cards_available": True, "card_at_exit": False, "exit_state": "clear",
                  "error": None, "rssi": -50, "uptime_s": 1}
        self.outcome, self.dispense_secs, self.refuse = "success", 0.4, None
        self.posts, self.forced = 0, False

    def dispense(self, query):
        with self.lock:
            self.posts += 1
            self.forced = self.forced or "force" in query
            if self.refuse:
                return {"ok": False, "error": self.refuse}
            if self.s["state"] == "dispensing":
                return {"ok": False, "error": "busy"}
            self.s["state"] = "dispensing"
        threading.Timer(self.dispense_secs, self._finish).start()
        return {"ok": True}

    def _finish(self):
        with self.lock:
            self.s.update(state="idle", last_result=self.outcome, dispense_id=self.s["dispense_id"] + 1)
            if self.outcome == "success":
                self.s.update(card_at_exit=True, exit_state="waiting")

    def take_card(self):
        with self.lock:
            self.s.update(card_at_exit=False, exit_state="clear")

    def handler(self):
        fake = self

        class H(BaseHTTPRequestHandler):
            def log_message(self, *a):
                pass

            def _json(self, obj):
                b = json.dumps(obj).encode()
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(b)))
                self.end_headers()
                self.wfile.write(b)

            def do_GET(self):
                if self.path.startswith("/api/status"):
                    with fake.lock:
                        self._json(dict(fake.s))
                else:
                    self._json({"ok": True})

            def do_POST(self):
                if self.path.startswith("/api/dispense"):
                    self._json(fake.dispense(self.path))
                else:
                    self._json({"ok": False, "error": "not_found"})
        return H


class DispenserTest(unittest.TestCase):
    def setUp(self):
        self.fake = FakeESP()
        self.srv = ThreadingHTTPServer(("127.0.0.1", 0), self.fake.handler())
        threading.Thread(target=self.srv.serve_forever, daemon=True).start()
        self.serving = True
        self.host = "127.0.0.1:%d" % self.srv.server_address[1]
        self.done = []
        self.d = D.Dispenser(self.host, log=lambda m: None, on_done=self.done.append, poll=0.05, reach_timeout=2.0,
                             result_timeout=2.0, take_timeout=0.8, idle_poll=0.2).start()

    def tearDown(self):
        if self.serving:
            self.srv.shutdown()
            self.srv.server_close()

    def wait_idle(self, limit=5.0):
        t = time.time()
        time.sleep(0.05)
        while self.d.status()["phase"] != "idle" and time.time() - t < limit:
            time.sleep(0.02)
        return self.d.status()["last"]

    def test_success_and_taken(self):
        self.assertTrue(self.d.give_card("p1"))
        time.sleep(0.6)
        self.assertEqual(self.d.status()["phase"], "waiting_take")
        self.fake.take_card()
        out = self.wait_idle()
        self.assertEqual((out["result"], out["taken"], out["tag"]), ("success", True, "p1"))
        self.assertEqual(self.done[-1]["result"], "success")
        self.assertEqual(self.d.status()["given"], 1)

    def test_success_not_taken(self):
        self.d.give_card()
        out = self.wait_idle()
        self.assertEqual((out["result"], out["taken"]), ("success", False))

    def test_empty_is_refused_before_post(self):
        self.fake.s["cards_available"] = False
        self.d.give_card()
        self.assertEqual(self.wait_idle()["result"], "empty")
        self.assertEqual(self.fake.posts, 0)

    def test_card_still_at_exit_is_refused_before_post(self):
        self.fake.s.update(card_at_exit=True, exit_state="overdue")
        self.d.give_card()
        self.assertEqual(self.wait_idle()["result"], "exit_blocked")
        self.assertEqual(self.fake.posts, 0)

    def test_jam(self):
        self.fake.outcome = "no_card_out"
        self.d.give_card()
        out = self.wait_idle()
        self.assertEqual((out["result"], out["taken"]), ("no_card_out", None))
        self.assertEqual(self.d.status()["failed"], 1)

    def test_device_refuses(self):
        self.fake.refuse = "busy"
        self.d.give_card()
        self.assertEqual(self.wait_idle()["result"], "busy")

    def test_no_result_times_out(self):
        self.fake.dispense_secs = 5.0
        self.d.give_card()
        self.assertEqual(self.wait_idle(limit=4)["result"], "timeout")

    def test_one_card_at_a_time(self):
        self.assertTrue(self.d.give_card())
        self.assertFalse(self.d.give_card())
        self.fake.take_card()
        self.wait_idle()
        self.assertTrue(self.d.give_card())

    def test_never_forces(self):
        self.d.give_card()
        self.wait_idle()
        self.assertEqual(self.fake.posts, 1)
        self.assertFalse(self.fake.forced)

    def test_short_wifi_gap(self):
        """Not reachable at the moment somebody is greeted, back a second later: still one card, and only one."""
        real, t0 = self.d.c.status, time.time()

        def status():
            if time.time() - t0 < 1.0:
                raise D.DispenserError("unreachable", "gap")
            return real()
        self.d.c.status = status
        self.assertTrue(self.d.give_card())
        threading.Timer(2.2, self.fake.take_card).start()
        self.assertEqual(self.wait_idle()["result"], "success")
        self.assertEqual(self.fake.posts, 1)

    def test_the_wait_for_its_wifi_does_not_use_up_the_time_for_the_card(self):
        self.fake.dispense_secs = 1.5
        real, t0 = self.d.c.status, time.time()

        def gone():
            if time.time() - t0 < 1.5:
                raise D.DispenserError("unreachable")
            return real()
        self.d.c.status = gone
        self.d.give_card()
        self.assertEqual(self.wait_idle(8.0)["result"], "success")

    def test_no_power_for_a_moment(self):
        said, self.d.log = [], lambda m: said.append(m)
        self.fake.s["uptime_s"], self.fake.dispense_secs = 500, 1.5
        time.sleep(.6)
        self.d.give_card()
        time.sleep(.6)
        with self.fake.lock:
            self.fake.s.update(uptime_s=3, dispense_id=0, state="idle", last_result="none")
        self.assertEqual(self.wait_idle(8.0)["result"], "restarted")
        self.assertEqual((self.fake.posts, self.d.restarts), (1, 1))                  # never a second card
        self.assertEqual(sum("started again" in m for m in said), 1)

    def test_unreachable(self):
        self.srv.shutdown()
        self.srv.server_close()
        self.serving = False
        self.d.give_card()
        self.assertEqual(self.wait_idle()["result"], "unreachable")
        self.assertIsInstance(self.d.status()["gone"], float)
        self.assertFalse(self.d.status()["online"])



class LastAddressTest(unittest.TestCase):
    def test_name_not_found(self):
        import io
        import socket
        import urllib.error
        from unittest.mock import patch
        asked, dns = [], [True]

        def answer(req, timeout=None):
            asked.append((req.get_method(), req.full_url))
            if "local" in req.full_url and not dns[0]:
                raise urllib.error.URLError(socket.gaierror(-2, "Name or service not known"))
            if dns[0] is None:
                raise urllib.error.URLError(TimeoutError())
            return io.BytesIO(b'{"ok": true, "state": "idle", "ip": "192.168.100.137"}')
        with patch("urllib.request.urlopen", answer):
            c = D.DispenserClient("carddispenser.local")
            c.status()
            dns[0] = False
            self.assertEqual(c.status()["state"], "idle")
            del asked[:]
            self.assertEqual(c.dispense(), (True, ""))
            self.assertEqual([q for q in asked if "137" in q[1]], [("POST", "http://192.168.100.137/api/dispense")])
            dns[0] = True
            c.base = "http://192.168.100.137"
            dns[0] = None
            del asked[:]
            self.assertRaises(D.DispenserError, c.dispense)                 # it may have got that one: do not ask twice
            self.assertEqual(len(asked), 1)


if __name__ == "__main__":
    unittest.main()
