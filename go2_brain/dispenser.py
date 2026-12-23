#!/usr/bin/env python3
"""
Client for the ESP32 card dispenser on the office Wi-Fi. Never moves the robot.

HTTP API (read from the device's own web page, captured 2026-12-21):
    GET  /api/status            state (idle/dispensing), last_result, dispense_id, cards_available,
                                card_at_exit, exit_state (clear/waiting/overdue/unexpected_obstacle),
                                error, rssi, uptime_s, ...
    POST /api/dispense          returns at once: {"ok":true} = started, {"ok":false,"error":code} = refused
    GET  /api/rgb?r=&g=&b=      LED colour (manual mode);  GET /api/led?auto=1  back to automatic
    (GET /api/servo moves the pusher: deliberately not exposed here)
Result codes: success, no_card_out, empty, exit_blocked, unexpected_obstacle, busy; this client adds
unreachable, timeout and bad_reply.

Dispenser runs one worker thread that does every network call. give_card() only queues a request
and returns, so the 10 Hz control loop never waits on Wi-Fi. One card at a time:
    1. read status (again for 20 s: its Wi-Fi has short gaps); refuse if offline, busy, empty, or a card is still at the exit
    2. POST /api/dispense (never with force)
    3. poll status until dispense_id moves on and the device is idle -> result
    4. on success, poll exit_state until "clear" (card taken) or take_timeout (not taken)
The outcome is in status()["last"] and is passed to on_done(outcome) if given (worker thread).

CLI (read-only unless --give):
    python3 dispenser.py --status
    python3 dispenser.py --watch 30          # print status changes for 30 s
    python3 dispenser.py --give              # really pushes out one card
"""
import argparse
import ipaddress
import json
import queue
import socket
import threading
import time
import urllib.error
import urllib.request

HOST = "carddispenser.local"


class DispenserError(Exception):
    """Network or protocol failure. code is one of: unreachable, bad_reply."""

    def __init__(self, code, detail=""):
        super().__init__("%s: %s" % (code, detail) if detail else code)
        self.code = code


class DispenserClient:
    """Thin HTTP client. Every method raises DispenserError on failure."""

    def __init__(self, host=HOST, timeout=2.0):
        self.base = "http://%s" % host
        self.timeout = timeout
        self.last_ip = None      # from its status: the name was not found for half an hour on 2026-12-23

    def _req(self, path, method="GET", base=None):
        req = urllib.request.Request((base or self.base) + path, method=method,
                                     data=b"" if method == "POST" else None)
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as r:
                body = r.read()
        except urllib.error.HTTPError as e:      # the device answers errors with JSON too
            body = e.read()
        except (urllib.error.URLError, OSError, ValueError) as e:
            if base is None and self.last_ip and isinstance(getattr(e, "reason", None), socket.gaierror):
                return self._req(path, method, "http://" + self.last_ip)       # nothing was sent yet: never two cards
            raise DispenserError("unreachable", str(e))
        try:
            return json.loads(body.decode("utf-8"))
        except (ValueError, UnicodeDecodeError) as e:
            raise DispenserError("bad_reply", str(e))

    def status(self):
        s = self._req("/api/status")
        if not isinstance(s, dict) or "state" not in s:
            raise DispenserError("bad_reply", "no state in status")
        try:
            self.last_ip = str(ipaddress.IPv4Address(s.get("ip")))
        except ValueError:
            pass
        return s

    def dispense(self):
        """Start one dispense. Returns (True, "") or (False, error code). Never forces."""
        r = self._req("/api/dispense", "POST")
        if r.get("ok"):
            return True, ""
        return False, str(r.get("error") or "unknown")

    def rgb(self, r, g, b):
        c = [max(0, min(255, int(v))) for v in (r, g, b)]
        return self._req("/api/rgb?r=%d&g=%d&b=%d" % tuple(c))

    def led_auto(self):
        return self._req("/api/led?auto=1")


STATUS_KEYS = ("state", "last_result", "dispense_id", "cards_available", "card_at_exit",
               "exit_state", "error", "rssi", "uptime_s")


class Dispenser:
    def __init__(self, host=HOST, log=print, on_done=None, client=None, poll=0.3,
                 result_timeout=10.0, take_timeout=20.0, idle_poll=5.0, reach_timeout=20.0):
        self.c = client or DispenserClient(host)
        self.log, self.on_done = log, on_done
        self.poll, self.result_timeout, self.take_timeout = poll, result_timeout, take_timeout
        self.idle_poll, self.reach_timeout = idle_poll, reach_timeout
        self.q = queue.Queue(maxsize=4)
        self.lock = threading.Lock()
        self._st = {"online": None, "device": {}, "phase": "idle", "last": None,
                    "given": 0, "failed": 0, "error": "", "gone": None}       # gone: time.time() since when it does not answer
        self._thread = threading.Thread(target=self._run, name="dispenser", daemon=True)

    # ------------------------------------------------------------ for other threads
    def start(self):
        self._thread.start()
        return self

    def give_card(self, tag=""):
        """Queue one card. tag is free text kept in the outcome (e.g. a person id).
        Returns False if a card is already being handled or queued."""
        with self.lock:
            if self._st["phase"] != "idle" or not self.q.empty():
                return False
            self._st["phase"] = "queued"
        if self._put(("give", tag)):
            return True
        self._set(phase="idle")
        return False

    def set_light(self, r, g, b):
        return self._put(("rgb", (r, g, b)))

    def light_auto(self):
        return self._put(("led_auto", None))

    def status(self):
        with self.lock:
            d = dict(self._st)
            d["device"] = dict(d["device"])
            return d

    def _put(self, item):
        try:
            self.q.put_nowait(item)
            return True
        except queue.Full:
            return False

    def _set(self, **kw):
        with self.lock:
            self._st.update(kw)

    # ------------------------------------------------------------ worker thread
    def _read(self):
        """Status or None; keeps online/device/error up to date."""
        try:
            s = self.c.status()
        except DispenserError as e:
            if self._st["online"] is not False:
                self.log("[card] dispenser not reachable: %s" % e)
                self._set(gone=time.time())
            self._set(online=False, error=str(e))
            return None
        if self._st["online"] is False:
            self.log("[card] dispenser reachable again")
        self._set(online=True, gone=None, device={k: s.get(k) for k in STATUS_KEYS}, error="")
        return s

    def _give(self, tag):
        t0 = time.time()
        out = {"result": "", "taken": None, "tag": tag, "t": t0, "secs": 0.0}

        def done(result, taken=None):
            out.update(result=result, taken=taken, secs=round(time.time() - t0, 1))
            with self.lock:
                self._st["last"] = dict(out)
                self._st["phase"] = "idle"
                self._st["given" if result == "success" else "failed"] += 1
            self.log("[card] %s%s (%.1f s)" % (result, "" if taken is None else
                                               (", card taken" if taken else ", card NOT taken"), out["secs"]))
            if self.on_done is not None:
                try:
                    self.on_done(dict(out))
                except Exception as e:  # noqa: BLE001
                    self.log("[card] on_done failed: %s" % e)

        self._set(phase="dispensing")
        s = self._read()
        while s is None and time.time() - t0 < self.reach_timeout:       # its Wi-Fi drops for up to 15 s, a few times in 15 minutes
            time.sleep(self.poll)
            s = self._read()
        if s is None:
            return done("unreachable")
        if s.get("state") == "dispensing":
            return done("busy")
        if not s.get("cards_available", True):
            return done("empty")
        if s.get("exit_state") not in (None, "clear"):
            return done("exit_blocked")      # previous card still there, or something at the exit
        id0 = s.get("dispense_id", 0)
        try:
            ok, err = self.c.dispense()
        except DispenserError as e:
            # the request may or may not have reached the device: report it, do not retry
            self._set(error=str(e))
            if e.code == "unreachable":
                self._set(online=False)
            return done(e.code)
        if not ok:
            return done(err)

        # wait for the result
        result = None
        while time.time() - t0 < self.result_timeout:
            time.sleep(self.poll)
            s = self._read()
            if s is None:
                continue                      # a lost poll is not a failure; keep trying until timeout
            if s.get("dispense_id", id0) != id0 and s.get("state") == "idle":
                result = s.get("error") or s.get("last_result") or "unknown"
                break
        if result is None:
            return done("timeout")
        if result != "success":
            return done(result)

        # wait for the person to take the card
        self._set(phase="waiting_take")
        t1 = time.time()
        while time.time() - t1 < self.take_timeout:
            time.sleep(self.poll)
            s = self._read()
            if s is not None and s.get("exit_state") == "clear":
                return done("success", True)
        return done("success", False)

    def _run(self):
        self._read()
        while True:
            try:
                kind, arg = self.q.get(timeout=self.idle_poll)
            except queue.Empty:
                self._read()                  # keep "online" fresh for the panel
                continue
            try:
                if kind == "give":
                    self._give(arg)
                elif kind == "rgb":
                    self.c.rgb(*arg)
                elif kind == "led_auto":
                    self.c.led_auto()
            except Exception as e:  # noqa: BLE001  never let the worker die
                self.log("[card] %s failed: %s" % (kind, e))
                with self.lock:
                    if kind == "give":
                        self._st["phase"] = "idle"
                    self._st["error"] = str(e)


def main(argv=None):
    ap = argparse.ArgumentParser(description="Card dispenser client (no robot motion)")
    ap.add_argument("--host", default=HOST)
    ap.add_argument("--status", action="store_true", help="print the device status once (read only)")
    ap.add_argument("--watch", type=float, metavar="SEC", help="print status changes for SEC seconds (read only)")
    ap.add_argument("--give", action="store_true", help="push out ONE card and follow it until taken")
    a = ap.parse_args(argv)

    c = DispenserClient(a.host)
    if a.status:
        try:
            print(json.dumps(c.status(), indent=1))
        except DispenserError as e:
            print("[card]", e)
            return 1
    if a.watch:
        last, t_end = None, time.time() + a.watch
        while time.time() < t_end:
            try:
                s = c.status()
                cur = {k: s.get(k) for k in STATUS_KEYS if k not in ("rssi", "uptime_s")}
            except DispenserError as e:
                cur = {"error": str(e)}
            if cur != last:
                print(time.strftime("%T"), cur, flush=True)
                last = cur
            time.sleep(0.3)
    if a.give:
        d = Dispenser(a.host).start()
        time.sleep(0.5)
        if not d.give_card("cli"):
            print("[card] could not queue")
            return 1
        while d.status()["phase"] != "idle":
            time.sleep(0.2)
        print("[card] outcome:", d.status()["last"])
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
