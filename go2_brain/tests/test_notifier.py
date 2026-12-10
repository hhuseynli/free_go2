"""Unit tests for notifier.py. Run: cd go2_brain && python3 -m unittest discover -s tests"""
import os
import sys
import time
import unittest
import urllib.error

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

from notifier import (AlertManager, LogNotifier, NullNotifier, WebhookNotifier,  # noqa: E402
                      WhatsAppCloudNotifier, make_notifier)


class Clock:
    def __init__(self):
        self.t = 1000.0

    def __call__(self):
        return self.t


class FakePost:
    def __init__(self, status=200, exc=None):
        self.calls = []
        self.status = status
        self.exc = exc

    def __call__(self, url, payload, headers=None, timeout=8.0):
        self.calls.append((url, payload, headers))
        if self.exc:
            raise self.exc
        return self.status, b"{}"


class Recorder(LogNotifier):
    def __init__(self):
        self.lines = []
        super().__init__(self.lines.append)


class TestAlertManager(unittest.TestCase):
    def test_off_sends_nothing(self):
        m = AlertManager(NullNotifier())
        self.assertFalse(m.enabled)
        self.assertFalse(m.alert("safety_stop", "x"))

    def test_rate_limit_per_event(self):
        clk, rec = Clock(), Recorder()
        m = AlertManager(rec, clock=clk, background=False)
        self.assertTrue(m.alert("safety_stop", "a"))
        self.assertFalse(m.alert("safety_stop", "b"))     # inside 10 min
        self.assertTrue(m.alert("battery_low", "c"))      # other event type is independent
        clk.t += 599
        self.assertFalse(m.alert("safety_stop", "d"))
        clk.t += 2
        self.assertTrue(m.alert("safety_stop", "e"))
        self.assertEqual(len(rec.lines), 3)
        self.assertEqual(m.status()["dropped"], 2)

    def test_message_has_robot_name(self):
        rec = Recorder()
        AlertManager(rec, background=False).alert("test", "hello")
        self.assertIn("Go2 B: hello", rec.lines[0])

    def test_custom_gap(self):
        clk, rec = Clock(), Recorder()
        m = AlertManager(rec, gaps={"safety_stop": 5}, clock=clk, background=False)
        m.alert("safety_stop", "a")
        clk.t += 6
        self.assertTrue(m.alert("safety_stop", "b"))

    def test_notifier_exception_does_not_raise(self):
        class Boom(LogNotifier):
            def send(self, event, text):
                raise RuntimeError("network down")
        logs = []
        m = AlertManager(Boom(), log=logs.append, background=False)
        self.assertTrue(m.alert("error", "x"))
        self.assertEqual(m.status()["failed"], 1)
        self.assertTrue(any("network down" in line for line in logs))

    def test_background_worker_delivers(self):
        rec = Recorder()
        m = AlertManager(rec)
        m.alert("test", "bg")
        for _ in range(200):
            if rec.lines:
                break
            time.sleep(0.01)
        self.assertEqual(len(rec.lines), 1)


class TestWhatsApp(unittest.TestCase):
    ENV = {"WHATSAPP_TOKEN": "tok", "WHATSAPP_PHONE_NUMBER_ID": "123",
           "WHATSAPP_TO": "+994501111111, 994502222222"}

    def test_text_payload_and_auth(self):
        post = FakePost()
        n = WhatsAppCloudNotifier.from_env(self.ENV, post=post)
        self.assertTrue(n.send("test", "hi"))
        self.assertEqual(len(post.calls), 2)
        url, payload, headers = post.calls[0]
        self.assertEqual(url, "https://graph.facebook.com/v21.0/123/messages")
        self.assertEqual(payload["to"], "994501111111")
        self.assertEqual(payload["type"], "text")
        self.assertEqual(payload["text"]["body"], "hi")
        self.assertEqual(headers["Authorization"], "Bearer tok")

    def test_template_payload(self):
        env = dict(self.ENV, WHATSAPP_TEMPLATE="robot_alert", WHATSAPP_TEMPLATE_LANG="en_US")
        post = FakePost()
        WhatsAppCloudNotifier.from_env(env, post=post).send("test", "hi")
        p = post.calls[0][1]
        self.assertEqual(p["type"], "template")
        self.assertEqual(p["template"]["name"], "robot_alert")
        self.assertEqual(p["template"]["components"][0]["parameters"][0]["text"], "hi")

    def test_missing_env_raises(self):
        with self.assertRaises(ValueError):
            WhatsAppCloudNotifier.from_env({})

    def test_http_error_returns_false(self):
        n = WhatsAppCloudNotifier.from_env(self.ENV, post=FakePost(exc=urllib.error.URLError("x")))
        self.assertFalse(n.send("test", "hi"))
        self.assertFalse(WhatsAppCloudNotifier.from_env(self.ENV, post=FakePost(status=401)).send("t", "x"))


class TestWebhook(unittest.TestCase):
    def test_payload(self):
        post = FakePost()
        n = WebhookNotifier.from_env({"ALERT_WEBHOOK_URL": "https://hooks.example/abc"}, post=post)
        self.assertTrue(n.send("dock_failed", "3 tries"))
        url, payload, _ = post.calls[0]
        self.assertEqual(url, "https://hooks.example/abc")
        self.assertEqual(payload["event"], "dock_failed")
        self.assertEqual(payload["text"], "3 tries")

    def test_missing_url(self):
        with self.assertRaises(ValueError):
            WebhookNotifier.from_env({})


class TestFactory(unittest.TestCase):
    def test_kinds(self):
        self.assertIsInstance(make_notifier("off"), NullNotifier)
        self.assertIsInstance(make_notifier(None), NullNotifier)
        self.assertIsInstance(make_notifier("log"), LogNotifier)
        with self.assertRaises(ValueError):
            make_notifier("telegram")


if __name__ == "__main__":
    unittest.main()
