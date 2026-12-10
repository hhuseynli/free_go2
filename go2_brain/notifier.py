#!/usr/bin/env python3
"""
Team alerts for Go2 Brain (NEO-T-36).

The team uses WhatsApp. The sender sits behind a small Notifier interface so the
channel can change without touching app.py. Nothing here moves the robot.

Backends (pick with --alerts or the GO2_ALERTS environment variable):
  off       - default, no alerts
  log       - print alerts to the console / brain.log only
  whatsapp  - WhatsApp Business Cloud API (Meta Graph API)
  webhook   - POST JSON to a Zapier / Make / any webhook that forwards to WhatsApp

Secrets are read from environment variables only. Never put them in code or Notion.
  whatsapp: WHATSAPP_TOKEN, WHATSAPP_PHONE_NUMBER_ID, WHATSAPP_TO (comma separated, digits with
            country code, for example 994501234567). Optional: WHATSAPP_API_VERSION (default v21.0),
            WHATSAPP_TEMPLATE + WHATSAPP_TEMPLATE_LANG (use an approved template with one body
            parameter; plain text only reaches people who wrote to the business number in the last 24 h).
  webhook:  ALERT_WEBHOOK_URL. Body is {"event", "text", "robot", "time"}.

Manual test on the Jetson (sends one message, robot does not move):
  python3 notifier.py --alerts log --test
  python3 notifier.py --alerts whatsapp --test
"""
import argparse
import json
import os
import queue
import threading
import time
import urllib.error
import urllib.request

ROBOT_NAME = os.environ.get("GO2_ROBOT_NAME", "Go2 B")

# Event types and the default minimum gap between two messages of the same type (seconds).
EVENTS = {
    "dock_failed": 600,      # docking failed after all retries
    "battery_low": 600,      # battery under threshold and not charging
    "safety_stop": 600,      # autonomous mode dropped to MANUAL (stale sensor, panel lost, remote)
    "error": 600,            # exception in the main loop
    "test": 0,
}


class Notifier:
    """Interface: send(event, text) returns True if the message was delivered."""
    name = "base"

    def send(self, event, text):
        raise NotImplementedError


class NullNotifier(Notifier):
    name = "off"

    def send(self, event, text):
        return True


class LogNotifier(Notifier):
    name = "log"

    def __init__(self, printer=print):
        self.printer = printer

    def send(self, event, text):
        self.printer(f"[ALERT {event}] {text}")
        return True


def _post_json(url, payload, headers=None, timeout=8.0):
    data = json.dumps(payload).encode()
    req = urllib.request.Request(url, data=data, method="POST",
                                 headers={"Content-Type": "application/json", **(headers or {})})
    with urllib.request.urlopen(req, timeout=timeout) as r:  # noqa: S310 (fixed https URLs)
        return r.status, r.read()


class WhatsAppCloudNotifier(Notifier):
    name = "whatsapp"

    def __init__(self, token, phone_number_id, recipients, api_version="v21.0",
                 template=None, template_lang="en", post=_post_json):
        if not token or not phone_number_id or not recipients:
            raise ValueError("WHATSAPP_TOKEN, WHATSAPP_PHONE_NUMBER_ID and WHATSAPP_TO are required")
        self.token = token
        self.url = f"https://graph.facebook.com/{api_version}/{phone_number_id}/messages"
        self.recipients = recipients
        self.template = template
        self.template_lang = template_lang
        self.post = post

    @classmethod
    def from_env(cls, env=None, **kw):
        env = os.environ if env is None else env
        to = [t.strip().lstrip("+") for t in env.get("WHATSAPP_TO", "").split(",") if t.strip()]
        return cls(env.get("WHATSAPP_TOKEN", ""), env.get("WHATSAPP_PHONE_NUMBER_ID", ""), to,
                   api_version=env.get("WHATSAPP_API_VERSION", "v21.0"),
                   template=env.get("WHATSAPP_TEMPLATE") or None,
                   template_lang=env.get("WHATSAPP_TEMPLATE_LANG", "en"), **kw)

    def payload(self, to, text):
        if self.template:
            return {"messaging_product": "whatsapp", "to": to, "type": "template",
                    "template": {"name": self.template, "language": {"code": self.template_lang},
                                 "components": [{"type": "body",
                                                 "parameters": [{"type": "text", "text": text[:1000]}]}]}}
        return {"messaging_product": "whatsapp", "to": to, "type": "text",
                "text": {"preview_url": False, "body": text[:4000]}}

    def send(self, event, text):
        ok = True
        for to in self.recipients:
            try:
                status, _ = self.post(self.url, self.payload(to, text),
                                      {"Authorization": f"Bearer {self.token}"})
                ok = ok and 200 <= status < 300
            except (urllib.error.URLError, OSError, ValueError):
                ok = False
        return ok


class WebhookNotifier(Notifier):
    name = "webhook"

    def __init__(self, url, post=_post_json):
        if not url:
            raise ValueError("ALERT_WEBHOOK_URL is required")
        self.url = url
        self.post = post

    @classmethod
    def from_env(cls, env=None, **kw):
        env = os.environ if env is None else env
        return cls(env.get("ALERT_WEBHOOK_URL", ""), **kw)

    def send(self, event, text):
        try:
            status, _ = self.post(self.url, {"event": event, "text": text, "robot": ROBOT_NAME,
                                             "time": time.strftime("%Y-%m-%d %H:%M:%S")})
            return 200 <= status < 300
        except (urllib.error.URLError, OSError, ValueError):
            return False


def make_notifier(kind, env=None, printer=print):
    kind = (kind or "off").lower()
    if kind == "off":
        return NullNotifier()
    if kind == "log":
        return LogNotifier(printer)
    if kind == "whatsapp":
        return WhatsAppCloudNotifier.from_env(env)
    if kind == "webhook":
        return WebhookNotifier.from_env(env)
    raise ValueError(f"unknown alerts backend: {kind}")


class AlertManager:
    """Rate limited, non-blocking alerts. alert() never blocks the control loop and never raises."""

    def __init__(self, notifier, gaps=None, clock=time.time, log=print, background=True):
        self.notifier = notifier
        self.gaps = dict(EVENTS, **(gaps or {}))
        self.clock = clock
        self.log = log
        self.last = {}
        self.sent = 0
        self.dropped = 0
        self.failed = 0
        self.lock = threading.Lock()
        self.q = None
        if background and not isinstance(notifier, NullNotifier):
            self.q = queue.Queue(maxsize=20)
            threading.Thread(target=self._worker, daemon=True).start()

    @property
    def enabled(self):
        return not isinstance(self.notifier, NullNotifier)

    def alert(self, event, text):
        """Returns True if the alert was queued (or sent), False if rate limited or disabled."""
        if not self.enabled:
            return False
        now = self.clock()
        with self.lock:
            gap = self.gaps.get(event, 600)
            if event in self.last and now - self.last[event] < gap:
                self.dropped += 1
                return False
            self.last[event] = now
        msg = f"{ROBOT_NAME}: {text}"
        if self.q is None:
            self._deliver(event, msg)
            return True
        try:
            self.q.put_nowait((event, msg))
        except queue.Full:
            with self.lock:
                self.dropped += 1
            return False
        return True

    def _deliver(self, event, msg):
        try:
            ok = self.notifier.send(event, msg)
        except Exception as e:  # noqa: BLE001  never let alerts crash the brain
            ok = False
            self.log(f"Alert error ({self.notifier.name}): {e!r}")
        with self.lock:
            if ok:
                self.sent += 1
            else:
                self.failed += 1
        if not ok:
            self.log(f"Alert not delivered ({self.notifier.name}, {event})")
        return ok

    def _worker(self):
        while True:
            event, msg = self.q.get()
            self._deliver(event, msg)

    def status(self):
        with self.lock:
            return {"backend": self.notifier.name, "sent": self.sent,
                    "failed": self.failed, "dropped": self.dropped}


def main():
    ap = argparse.ArgumentParser(description="Send one test alert (robot does not move)")
    ap.add_argument("--alerts", default=os.environ.get("GO2_ALERTS", "log"),
                    choices=["off", "log", "whatsapp", "webhook"])
    ap.add_argument("--test", action="store_true", help="send one test message")
    ap.add_argument("--text", default="test alert from go2_brain, please ignore")
    args = ap.parse_args()
    if not args.test:
        ap.print_help()
        return
    mgr = AlertManager(make_notifier(args.alerts), background=False)
    mgr.alert("test", args.text)
    st = mgr.status()
    print(json.dumps(st))
    raise SystemExit(0 if st["sent"] == 1 or args.alerts == "off" else 1)


if __name__ == "__main__":
    main()
