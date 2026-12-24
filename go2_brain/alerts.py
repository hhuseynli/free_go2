"""What people should know about: a short list for the app, and push messages to phones when there is internet.
Never blocks the control loop, never raises. Without internet a message waits; after EXPIRE_S it is dropped, not sent late."""
import json
import os
import socket
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
PUSH_DIR = os.path.join(HERE, "push")
PUSH_LIB = os.path.expanduser("~/push_lib")      # pip install --target ~/push_lib "pywebpush<2" "py-vapid<1.9": nothing else on the robot changes
GAP_S = 600.0                # the same thing at most every 10 minutes
EXPIRE_S = 900.0
KEEP = 30


class Push:
    """Web push (needs `pip install pywebpush` and the app over HTTPS). Without it alerts show in the open app only."""

    def __init__(self, folder=PUSH_DIR, log=print, send=None):
        self.folder, self.log, self.key, self.subs = folder, log, "", []
        self.lock = threading.Lock()
        self._send = send
        try:
            if send is None:
                self._setup()
            with open(os.path.join(folder, "phones.json")) as f:
                self.subs = json.load(f)
        except (ImportError, OSError, ValueError) as e:
            if isinstance(e, ImportError):
                log("Push messages are off: pywebpush is not installed")

    def _setup(self):
        if os.path.isdir(PUSH_LIB) and PUSH_LIB not in sys.path:
            sys.path.append(PUSH_LIB)                    # last: what the system has goes first
        import base64
        from cryptography.hazmat.primitives.serialization import Encoding, PublicFormat
        from py_vapid import Vapid01
        from pywebpush import webpush
        os.makedirs(self.folder, mode=0o700, exist_ok=True)
        pem = os.path.join(self.folder, "vapid.pem")
        if not os.path.exists(pem):
            v = Vapid01()
            v.generate_keys()
            v.save_key(pem)
            os.chmod(pem, 0o600)
        raw = Vapid01.from_file(pem).public_key.public_bytes(Encoding.X962, PublicFormat.UncompressedPoint)
        self.key = base64.urlsafe_b64encode(raw).rstrip(b"=").decode()
        self._send = lambda sub, data: webpush(sub, data, vapid_private_key=pem, vapid_claims={"sub": "mailto:neo@example.com"},
                                               ttl=int(EXPIRE_S), timeout=8)

    def _save(self):
        os.makedirs(self.folder, mode=0o700, exist_ok=True)
        with os.fdopen(os.open(os.path.join(self.folder, "phones.json"), os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600), "w") as f:
            json.dump(self.subs, f)

    def add(self, sub):
        # only real push services: the robot must not be made to call any address somebody sends
        url = str(sub.get("endpoint", "")) if isinstance(sub, dict) else ""
        host = url[8:].split("/")[0].split(":")[0].lower() if url.startswith("https://") else ""
        if not any(host == h or host.endswith("." + h) for h in
                   ("googleapis.com", "push.apple.com", "push.services.mozilla.com", "notify.windows.com")):
            return False
        with self.lock:
            self.subs = [s for s in self.subs if s["endpoint"] != url][-19:] + [{"endpoint": url, "keys": sub.get("keys", {})}]
            self._save()
        return True

    def send(self, data):
        """True: every phone was reached or is gone for good."""
        if self._send is None:
            return True
        ok = True
        for s in list(self.subs):
            try:
                self._send(s, data)
            except Exception as e:  # noqa: BLE001
                code = getattr(getattr(e, "response", None), "status_code", None)
                if code in (404, 410):                       # the app was removed from that phone
                    with self.lock:
                        self.subs = [q for q in self.subs if q is not s]
                        self._save()
                else:
                    ok = False
                    self.log("Alert not sent to a phone: %s" % (code or type(e).__name__))
        return ok

    def test(self, wait=10.0):
        """In a few seconds, so that the app can be closed first. -> to how many phones"""
        def go():
            time.sleep(wait)
            ok = self.send(json.dumps({"title": "Neo", "body": "Test alert: this phone gets my alerts", "tag": "test", "urgent": False}))
            self.log("Test alert " + ("sent, not confirmed" if ok else "NOT sent to every phone"))
        if self.subs:
            threading.Thread(target=go, daemon=True).start()
        return len(self.subs)


class Alerts:
    def __init__(self, push=None, log=print, clock=time.time, background=True):
        self.push, self.log, self.clock = push, log, clock
        self.lock = threading.Lock()
        self.items, self.last, self.n, self.waiting = [], {}, 0, []
        self.wake = threading.Event()
        if background:
            threading.Thread(target=self._run, name="alerts", daemon=True).start()

    def add(self, kind, text, urgent=False):
        now = self.clock()
        with self.lock:
            if now - self.last.get(kind, -1e18) < GAP_S:
                return False
            self.last[kind] = now
            self.n += 1
            a = dict(id=self.n, t=round(now), kind=kind, text=text, urgent=urgent)
            self.items = (self.items + [a])[-KEEP:]
            if self.push is not None:
                self.waiting.append(a)
        self.log("ALERT: " + text)
        self.wake.set()
        return True

    def over(self, kind):
        """The problem is gone: next time it is news again."""
        with self.lock:
            self.last.pop(kind, None)
            self.items = [dict(a, over=True) if a["kind"] == kind else a for a in self.items]      # the app shows it as solved

    def list(self):
        with self.lock:
            return list(self.items)

    def flush(self):
        """Send what waits. -> how many still wait."""
        with self.lock:
            todo = [a for a in self.waiting if self.clock() - a["t"] < EXPIRE_S]
            self.waiting = []
        left = [a for a in todo if not self.push.send(json.dumps({"title": "Neo", "body": a["text"], "tag": a["kind"], "urgent": a["urgent"]}))]
        with self.lock:
            self.waiting = left + self.waiting
            return len(self.waiting)

    def _run(self):
        while True:
            self.wake.wait()
            self.wake.clear()
            try:
                if self.push is not None and self.flush():
                    time.sleep(20.0)
                    self.wake.set()
            except Exception as e:  # noqa: BLE001
                self.log("Alerts: {!r}".format(e))
                time.sleep(20.0)


# What the alerts need. Some networks block 1.1.1.1 and 8.8.8.8 but nothing else: seen on Neo, 2026-12-23.
INTERNET = ("fcm.googleapis.com", "web.push.apple.com", "1.1.1.1", "8.8.8.8")


class Links:
    """Is there internet, does the speech server answer? Own thread, every 10 s. None = not known yet."""

    def __init__(self, stt="", log=print, background=True):
        self.log, self.state = log, {"internet": None, "stt": None}
        host = stt.split("//")[-1].split("/")[0]
        self.stt = (host.split(":")[0], int(host.split(":")[1]) if ":" in host else 80) if host else None
        if background:
            threading.Thread(target=self._run, name="links", daemon=True).start()

    @staticmethod
    def reach(host, port, timeout=2.0):
        try:
            socket.create_connection((host, port), timeout).close()
            return True
        except OSError:
            return False

    def check(self):
        new = {"internet": any(self.reach(h, 443) for h in INTERNET), "stt": self.reach(*self.stt) if self.stt else None}
        for k, name in (("internet", "Internet"), ("stt", "Speech server")):
            if new[k] is not None and new[k] != self.state[k] and not (self.state[k] is None and new[k]):
                self.log(name + (" is back" if new[k] else " not reachable - going on without it"))
        self.state = new

    def _run(self):
        while True:
            self.check()
            time.sleep(10.0)
