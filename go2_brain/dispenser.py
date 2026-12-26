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
    GET  /api/wifi              its networks; POST /api/wifi (ssid, pass), /api/wifi/scan. The program before 2026-12-24 answers 404
Result codes: success, no_card_out, empty, exit_blocked, unexpected_obstacle, busy; this client adds
unreachable, timeout and bad_reply.

Dispenser runs one worker thread that does every network call. give_card() only queues a request
and returns, so the 10 Hz control loop never waits on Wi-Fi. One card at a time:
    1. read status (again for 20 s: its Wi-Fi has short gaps); refuse if offline, busy, empty, or a card is still at the exit
    2. POST /api/dispense (never with force)
    3. poll status until dispense_id moves on and the device is idle -> result
    4. on success, poll exit_state until "clear" (card taken) or take_timeout (not taken)
Its Wi-Fi (the page in the app): only while somebody looks at that page, and never while a card is under way.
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
import urllib.parse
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

    def _req(self, path, method="GET", base=None, form=None):
        """form: fields in the body, never in the address. They may hold a password: keep them out of every message."""
        req = urllib.request.Request((base or self.base) + path, method=method,
                                     data=urllib.parse.urlencode(form or {}).encode() if method == "POST" else None)
        try:
            with urllib.request.urlopen(req, timeout=self.timeout) as r:
                body = r.read()
        except urllib.error.HTTPError as e:      # the device answers errors with JSON too
            body = e.read()
        except (urllib.error.URLError, OSError, ValueError) as e:
            if base is None and self.last_ip and isinstance(getattr(e, "reason", None), socket.gaierror):
                return self._req(path, method, "http://" + self.last_ip, form)       # nothing was sent yet: never two cards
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

    def wifi(self):
        """-> its networks, or None: the old program, that cannot do this."""
        try:
            w = self._req("/api/wifi")
        except DispenserError as e:
            if e.code == "bad_reply":
                return None
            raise
        return w if isinstance(w, dict) and w.get("ok") and "result" in w else None

    def wifi_scan(self):
        return self._req("/api/wifi/scan", "POST")

    def wifi_join(self, ssid, password):
        """It answers first and changes then. -> "" or its error code"""
        r = self._req("/api/wifi", "POST", form={"ssid": ssid, "pass": password})
        return "" if isinstance(r, dict) and r.get("ok") else str(isinstance(r, dict) and r.get("error") or "unknown")

    def rgb(self, r, g, b):
        c = [max(0, min(255, int(v))) for v in (r, g, b)]
        return self._req("/api/rgb?r=%d&g=%d&b=%d" % tuple(c))

    def led_auto(self):
        return self._req("/api/led?auto=1")


STATUS_KEYS = ("state", "last_result", "dispense_id", "cards_available", "card_at_exit",
               "exit_state", "error", "rssi", "uptime_s")
WIFI_LOOK = 8.0        # s: the page in the app asked for its networks not longer ago than this
WIFI_JOIN = 50.0       # s: 20 to try a new network, up to 36 to come back to an old one, of which most need a few


class Dispenser:
    def __init__(self, host=HOST, log=print, on_done=None, client=None, poll=0.3,
                 result_timeout=14.0, take_timeout=20.0, idle_poll=5.0, reach_timeout=20.0, join_timeout=WIFI_JOIN):
        self.c = client or DispenserClient(host)
        self.log, self.on_done = log, on_done
        self._up, self.restarts = None, 0      # (when, its uptime); how often it started again
        self.poll, self.result_timeout, self.take_timeout = poll, result_timeout, take_timeout
        self.idle_poll, self.reach_timeout, self.join_timeout = idle_poll, reach_timeout, join_timeout
        self.q = queue.Queue(maxsize=4)
        self.lock = threading.Lock()
        self._st = {"online": None, "device": {}, "phase": "idle", "last": None,
                    "given": 0, "failed": 0, "error": "", "gone": None}       # gone: time.time() since when it does not answer
        self._look_t, self._scan, self._join = -1e9, False, None      # what the Wi-Fi page wants
        self._wifi = {"net": None, "old": False, "job": None}         # net: its last answer; job: a new network it was given
        self._thread = threading.Thread(target=self._run, name="dispenser", daemon=True)

    # ------------------------------------------------------------ for other threads
    def start(self):
        self._thread.start()
        return self

    def give_card(self, tag=""):
        """Queue one card. tag is free text kept in the outcome (e.g. a person id).
        Returns False if a card is already being handled or queued."""
        with self.lock:
            if self._st["phase"] != "idle" or not self.q.empty() or self._joining():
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
            d["device"], d["wifi"] = dict(d["device"]), self._joining()        # wifi: it changes its network
            return d

    def _joining(self):
        return self._wifi["job"] is not None and self._wifi["job"]["state"] == "trying"

    def wifi(self, look=True):
        """For the Wi-Fi page. look: read it again soon."""
        with self.lock:
            if look:
                self._look_t = time.monotonic()
            return dict(self._wifi, online=self._st["online"], busy=self._st["phase"] != "idle")

    def wifi_scan(self):
        with self.lock:
            if self._st["phase"] != "idle" or self._joining():
                return False
            self._scan, self._look_t = True, time.monotonic()
        return True

    def wifi_join(self, ssid, password):
        """Give it a new network. False while a card is under way. How it went is in wifi()["job"]: state trying, ok,
        failed (why: password, name, old, unreachable, busy, network) or left: it did not come back, so it is most likely in the new network."""
        with self.lock:
            if self._st["phase"] != "idle" or not self.q.empty() or self._joining():
                return False
            self._join = (ssid, password)
            self._wifi["job"] = {"state": "trying", "ssid": ssid, "why": ""}
        return True

    def moved(self):
        """Neo is in another network: the dispenser's old address may belong to somebody else there."""
        self.c.last_ip = None
        with self.lock:
            self._wifi["net"] = None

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
        up, now = s.get("uptime_s"), time.monotonic()
        if isinstance(up, (int, float)):
            if self._up is not None and up < self._up[1] + (now - self._up[0]) - 5.0:       # its clock began again
                self.restarts += 1
                self.log("[card] the dispenser started again %d s ago, it had run %d s: no power for a moment? (reason %s)" % (up, self._up[1], s.get("reset")))
            self._up = now, up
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
        id0, starts = s.get("dispense_id", 0), self.restarts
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

        # wait for the result. Counted from here: the wait for its Wi-Fi above must not use this time up. It may push twice: 6.5 s
        result, t1 = None, time.time()
        while time.time() - t1 < self.result_timeout:
            time.sleep(self.poll)
            s = self._read()
            if s is None:
                continue                      # a lost poll is not a failure; keep trying until timeout
            if self.restarts != starts:
                result = "restarted"          # what became of the card nobody knows: not asked for a second one
                break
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

    def _wifi_read(self):
        w = self.c.wifi()
        with self.lock:
            self._wifi.update(net=w, old=w is None)
        return w

    def _wifi_join(self, ssid, password):
        """-> (state, why). It goes back by itself when the new network does not work."""
        try:
            s = self._read()
            if s is None:
                return "failed", "unreachable"
            if s.get("state") == "dispensing":
                return "failed", "busy"
            if self._wifi_read() is None:
                return "failed", "old"
        except DispenserError:
            return "failed", "unreachable"
        sure, err = True, ""
        try:
            err = self.c.wifi_join(ssid, password)
        except DispenserError:
            sure = False                      # the answer got lost: it may have it or not
        password = ""
        if err:
            return "failed", {"bad_password": "password", "bad_ssid": "name"}.get(err, "unreachable")
        t0 = time.monotonic()
        while time.monotonic() - t0 < self.join_timeout:
            time.sleep(self.poll)
            try:
                w = self._wifi_read()
            except DispenserError:
                continue                      # on its way, or in a network Neo is not in
            if w and w.get("result") == "failed":
                return "failed", "network"
            if w and w.get("result") == "ok" and w.get("connected") and w.get("ssid") == ssid:
                self._read()
                return "ok", ""
            if not sure and w and w.get("result") != "trying":
                return "failed", "unreachable"
        return "left", ""

    def _wifi_tick(self):
        """Between cards: what the Wi-Fi page asked for."""
        with self.lock:
            join, self._join = self._join, None
            scan, self._scan = self._scan, False
            look = time.monotonic() - self._look_t < WIFI_LOOK
        if join is not None:
            state, why = "failed", "unreachable"
            try:
                state, why = self._wifi_join(*join)
            finally:
                with self.lock:
                    self._wifi["job"] = {"state": state, "ssid": join[0], "why": why}
            self.log("[card] dispenser: new Wi-Fi " + {"ok": "works", "left": "sent, not confirmed: it does not answer from there"}.get(state, "did not work (%s)" % why))
        elif scan or look:
            try:
                if scan:
                    self.c.wifi_scan()
                self._wifi_read()
            except DispenserError:
                with self.lock:
                    self._wifi["net"] = None

    def _run(self):
        self._read()
        t = time.monotonic()
        while True:
            try:
                kind, arg = self.q.get(timeout=min(self.idle_poll, 1.0))
            except queue.Empty:
                try:
                    self._wifi_tick()
                except Exception as e:  # noqa: BLE001
                    self.log("[card] Wi-Fi page: %s" % type(e).__name__)
                if time.monotonic() - t >= self.idle_poll:
                    self._read()              # keep "online" fresh for the panel
                    t = time.monotonic()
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
