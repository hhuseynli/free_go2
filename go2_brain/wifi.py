#!/usr/bin/env python3
"""Which Wi-Fi network Neo is in, for the page in the app, and changing it. Never moves the robot, never touches eth0.

Looking needs no rights (nmcli). Changing goes through the root helper neo-wifi (wifi_helper.py, installed once with
"sudo ./wifi_setup.sh"): it tries the new network, and goes back by itself when that does not work, also when this program has died.
Everything here runs in one thread of its own, and only while somebody looks at the page or a change is under way.

Taking the card dispenser along: once Neo has left, he cannot reach a dispenser that stayed behind. And if the dispenser went first and Neo
then could not follow, he could not reach it either. So: he tries the network himself, comes back, sends the dispenser there, then goes.

Passwords are held in memory until they are used, and go to the helper through stdin: never in a log, the status, an alert or "ps".
"""
import json
import os
import re
import socket
import subprocess
import threading
import time

DEV = "wlan0"
HELPER = "/usr/local/sbin/neo-wifi"
STATE = "/run/neo-wifi/state.json"
HOT = "6e656f00-0000-4000-8000-000000000001"               # his own network, see Hotspot in wifi_helper.py
SEEN = "/run/neo-wifi/seen.txt"                            # what he saw before he opened it
LAST = os.path.join(os.path.dirname(os.path.abspath(__file__)), "wifi_last.json")        # his last address in each network
LOOK = 8.0                 # s: the page asked not longer ago than this
EVERY = 2.0                # s between two looks
HELPER_MAX = 140.0         # s: 25 to connect, and up to three times 25 to come back
TOLD = 900.0               # s: how long the page shows how it went
WIFI = "802-11-wireless"
NO_RIGHT = "He may not change networks yet. The setup has to be run once on the robot"


def run(args, data=None, wait=10.0):
    """-> (exit code, output). What a program says about an error is not kept: it goes nowhere."""
    try:
        p = subprocess.run(args, input=data, stdin=subprocess.DEVNULL if data is None else None, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                           timeout=wait, env=dict(os.environ, LC_ALL="C"))
        return p.returncode, p.stdout.decode("utf-8", "replace")
    except (OSError, subprocess.TimeoutExpired):
        return 124, ""


def cells(line):
    """One line of an nmcli -t table: \\ stands before every : and \\ of a value."""
    return [re.sub(r"\\(.)", r"\1", c) for c in re.findall(r"(?:^|:)((?:\\.|[^:\\])*)", line)]


def kind(security):
    """What it needs: open, wpa, or something neither he nor this page can do."""
    s = security.split()
    if not s or s == ["--"]:
        return "open"
    if "802.1X" in s:
        return "enterprise"
    return "wpa" if "WPA1" in s or "WPA2" in s else "wpa3" if "WPA3" in s else "wep" if "WEP" in s else "other"


def bad_password(p):
    if not isinstance(p, str) or not (8 <= len(p) <= 63 and all(" " <= c <= "~" for c in p) or re.fullmatch(r"[0-9a-fA-F]{64}", p)):
        return "A Wi-Fi password has 8 to 63 letters, numbers or signs, without letters like ə or ş"
    return None


def networks(text):
    """nmcli's list -> one entry a name, the strongest first. id: the name as hex, exactly as it is sent through the air."""
    out = {}
    for r in map(cells, text.splitlines()):
        if len(r) != 5 or not re.fullmatch(r"([0-9A-Fa-f]{2}){1,32}", r[1]) or not r[1].strip("0"):
            continue                                       # hidden ones have no name
        i, sig = r[1].lower(), int(r[2]) if r[2].isdigit() else 0
        n = out.setdefault(i, {"id": i, "ssid": bytes.fromhex(i).decode("utf-8", "replace"), "signal": 0, "kind": kind(r[4]), "slow": False, "now": False})
        n["signal"] = max(n["signal"], sig)
        n["now"] = n["now"] or r[0] == "*"
        n["slow"] = n["slow"] or r[3].startswith("24")       # 2.4 GHz: the only band the dispenser hears
    return sorted(out.values(), key=lambda n: (-n["signal"], n["ssid"]))


class Wifi:
    def __init__(self, log=print, disp=None, done=None, port=8080, run=run, helper=HELPER, state=STATE, last=LAST, clock=time.monotonic, sleep=time.sleep, seen=SEEN):
        self.log, self.disp, self.done, self.port = log, disp, done, port
        self.run, self.helper, self.state, self.last_file, self.clock, self.sleep = run, helper, state, last, clock, sleep
        self.lock, self.wake = threading.Lock(), threading.Event()
        self.seen, self.hotspot = seen, ""                  # hotspot: name of his own network while it is on
        self.look_t, self.read_t, self.right, self.right_t = -1e9, -1e9, False, -1e9
        self.now, self.saved, self.nets, self.names, self.names_t = None, [], [], {}, -1e9
        self.want_scan = self.scanning = False
        self.todo, self.job = None, None
        try:
            with open(last) as f:
                self.last = {str(k): str(v) for k, v in json.load(f).items()}
        except (OSError, ValueError, AttributeError):
            self.last = {}
        s = self._state()                                   # this program was started again in the middle of a change
        if s is not None and s.get("state") in ("trying", "back") and self._age(s) < HELPER_MAX:
            self.job = {"state": "trying", "step": "go", "ssid": s.get("ssid", ""), "why": "", "take": False}
            self.todo = ("follow", s)

    def start(self):
        threading.Thread(target=self._loop, name="wifi", daemon=True).start()
        return self

    # ------------------------------------------------------------ for other threads
    def busy(self):
        j = self.job
        return j is not None and j["state"] == "trying"

    def view(self):
        """For the page. No passwords in here: this class does not keep any."""
        self.look_t = self.clock()
        self.wake.set()
        with self.lock:
            j = None if self.job is None else {k: v for k, v in self.job.items() if k != "t"}
            if j is not None and j["state"] != "trying" and self.clock() - self.job["t"] > TOLD:
                j = None
            s = self._state()
            prev = (s or {}).get("prev") or {}
            known = {q["uuid"] for q in self.saved}
            return {"right": self.right, "now": self.now, "saved": self.saved, "networks": self.nets, "scanning": self.want_scan or self.scanning, "job": j,
                    "prev": prev.get("uuid") if prev.get("uuid") in known and prev.get("uuid") != (self.now or {}).get("uuid") else None,
                    "hotspot": self.hotspot, "port": self.port, "name": self._name()}

    def scan(self):
        if not self.right:
            return NO_RIGHT + ". Until then he sees only the network he is in"
        self.want_scan = True
        self.look_t = self.clock()
        self.wake.set()
        return None

    def use(self, uuid):
        """Go to a stored network."""
        q = next((q for q in self.saved if q["uuid"] == uuid), None)
        return "He does not know this network any more" if q is None else self._begin(("use", {"uuid": uuid}, None), q["ssid"], False)

    def join(self, net, password, hidden=False, take=False):
        """net: the name as hex. take: the card dispenser comes along."""
        if not isinstance(net, str) or not re.fullmatch(r"([0-9a-f]{2}){1,32}", net):
            return "The name of a network has 1 to 32 letters"
        q = next((q for q in self.nets if q["id"] == net), None)
        k = q["kind"] if q is not None else "wpa" if password else "open"
        if k not in ("open", "wpa"):
            return {"enterprise": "This network wants a user name as well. He cannot do that", "wpa3": "This network only takes WPA3. He needs WPA2"}.get(k, "This network is too old or unknown to him")
        err = bad_password(password) if k == "wpa" else None
        if err:
            return err
        password = password if k == "wpa" else ""
        ssid = bytes.fromhex(net).decode("utf-8", "replace")
        if take:
            d = self.disp.wifi(look=False) if self.disp is not None else {}
            if not d.get("online") or d.get("old") or d.get("busy"):
                return "The card dispenser cannot come along: " + ("it needs the new program first" if d.get("old") else "a card is under way" if d.get("busy") else "it does not answer")
            if "\ufffd" in ssid:
                return "The card dispenser cannot read the name of this network"
            if q is not None and not q["slow"]:
                return "The card dispenser cannot come along: it only hears 2.4 GHz, and this network is 5 GHz here"
            if self.now is None or not self.now["uuid"]:
                return "He is in no network now, so he cannot reach the card dispenser"
            if self.now["id"] == net:
                return "He is in this network already"
        return self._begin(("join", {"ssid": net, "password": password, "hidden": hidden is True}, self.now["uuid"] if take else None), ssid, take)

    def _begin(self, todo, ssid, take):
        if not self.right:
            return NO_RIGHT
        with self.lock:
            if self.busy():
                return "He is changing his Wi-Fi already"
            self.job = {"state": "trying", "step": "test" if take else "go", "ssid": ssid, "why": "", "take": take}
            self.todo = todo
        self.wake.set()
        return None

    # ------------------------------------------------------------ looking
    def _name(self):
        """A name that finds him in every network, on phones that know such names. Only while the robot really answers to it."""
        return socket.gethostname().split(".")[0] + ".local" if os.path.exists("/run/avahi-daemon/pid") else ""

    def _state(self):
        try:
            with open(self.state) as f:
                s = json.load(f)
            return s if isinstance(s, dict) else None
        except (OSError, ValueError):
            return None

    def _age(self, s):
        t = s.get("t")
        return max(0.0, self.clock() - t) if isinstance(t, (int, float)) else 1e9

    def _sudo(self, word, ask=None, wait=20.0):
        code, out = self.run(["sudo", "-n", self.helper, word], None if ask is None else json.dumps(ask).encode(), wait)
        try:
            d = json.loads(out)
            return d if isinstance(d, dict) else {"ok": False, "error": "failed"}
        except ValueError:
            return {"ok": False, "error": "right" if code else "failed"}

    def _ip(self):
        m = re.search(r"\binet (\d+\.\d+\.\d+\.\d+)", self.run(["ip", "-4", "-o", "addr", "show", "dev", DEV])[1])
        return m.group(1) if m else ""

    def _setting(self, uuid):
        """-> name of the network behind a stored connection, None if it is not one for him"""
        d = {}
        for q in self.run(["nmcli", "-t", "-f", "connection.interface-name,802-11-wireless.mode,802-11-wireless.ssid", "connection", "show", "uuid", uuid])[1].split("\n"):
            k, _, v = q.partition(":")
            d.setdefault(k, v)
        ok = d.get("connection.interface-name", "") in ("", DEV) and d.get("802-11-wireless.mode", "") in ("", "infrastructure")
        return d.get("802-11-wireless.ssid") or None if ok else None

    def read(self):
        t = self.clock()
        if not self.right and t - self.right_t > 10.0:
            self.right_t = t
            self.right = os.path.exists(self.helper) and self._sudo("check").get("ok") is True      # without the file: do not even ask sudo
        conns = [r for r in map(cells, self.run(["nmcli", "-t", "-f", "UUID,TYPE,DEVICE,TIMESTAMP", "connection", "show"])[1].splitlines()) if len(r) == 4 and r[1] == WIFI]
        if {r[0] for r in conns} != set(self.names) or t - self.names_t > 60.0:
            self.names, self.names_t = {r[0]: self._setting(r[0]) for r in conns}, t
        nets = networks(self.run(["nmcli", "-t", "-f", "IN-USE,SSID-HEX,SIGNAL,FREQ,SECURITY", "device", "wifi", "list", "ifname", DEV, "--rescan", "no"])[1])
        hot = ""
        if any(r[0] == HOT and r[2] == DEV for r in conns):
            hot = self.run(["nmcli", "-g", "802-11-wireless.ssid", "connection", "show", "uuid", HOT])[1].strip() or "?"
            try:
                with open(self.seen) as f:
                    nets = networks(f.read())
            except OSError:
                nets = []
        now, saved, had = None, [], set()
        conns.sort(key=lambda r: (r[2] != DEV, -int(r[3]) if r[3].isdigit() else 0))       # the present one, then the last used
        for uuid, _, dev, _ in conns:
            ssid = self.names.get(uuid)
            if ssid is None or ssid in had:                    # the same network stored twice: the one used last counts
                continue
            had.add(ssid)
            if dev == DEV:
                n = next((n for n in nets if n["now"]), None)
                now = {"uuid": uuid, "ssid": ssid, "id": n["id"] if n else ssid.encode("utf-8", "replace").hex(), "signal": n["signal"] if n else None, "ip": self._ip()}
                if now["ip"]:
                    self._remember(uuid, now["ip"])
            near = next((n for n in nets if n["ssid"] == ssid), None)
            saved.append({"uuid": uuid, "ssid": ssid, "last": self.last.get(uuid, ""), "signal": near["signal"] if near else None})
        with self.lock:
            self.now, self.saved, self.nets, self.hotspot = now, saved, nets, hot
        self.read_t = self.clock()

    def _remember(self, uuid, ip):
        if self.last.get(uuid) == ip:
            return
        self.last = dict({k: v for k, v in self.last.items() if k in self.names}, **{uuid: ip})
        try:
            with open(self.last_file + ".new", "w") as f:
                json.dump(self.last, f)
            os.replace(self.last_file + ".new", self.last_file)
        except OSError:
            pass

    # ------------------------------------------------------------ changing
    def _follow(self, job):
        """Waits for the helper. -> (None or why, its last word)"""
        t0 = self.clock()
        while self.clock() - t0 < HELPER_MAX:
            s = self._state()
            if s is not None and s.get("id") == job and s.get("state") in ("ok", "failed"):
                return (None if s["state"] == "ok" else str(s.get("why") or "failed")), s
            self.sleep(0.3)
        return "lost", {}

    def _go(self, word, ask):
        d = self._sudo(word, ask)
        if d.get("ok") is not True:
            return str(d.get("error") or "failed"), {}
        return self._follow(d.get("id"))

    def _step(self, name):
        with self.lock:
            self.job = dict(self.job, step=name)

    def _take(self, ssid, password):
        """The dispenser first. -> None (it is there, or left for there) or why"""
        self.disp.moved()
        why = "unreachable"
        for _ in range(5):                                     # its name is found a few seconds after he came back
            if not self.disp.wifi_join(ssid, password):
                why = "busy"
            else:
                while (self.disp.wifi().get("job") or {}).get("state") == "trying":
                    self.sleep(0.3)
                j = self.disp.wifi().get("job") or {}
                if j.get("state") in ("ok", "left"):
                    return None
                why = str(j.get("why") or "network")
            if why not in ("unreachable", "busy"):
                break
            self.sleep(4.0)
        return why

    def _change(self, word, ask, old):
        """-> None or one word why not"""
        if old is None:
            why, _ = self._go(word, ask)
            return why
        why, s = self._go(word, ask)                           # does it work for him at all?
        if why:
            return why
        new = s.get("uuid")
        self._step("home")
        if self._go("use", {"uuid": old})[0]:
            return "disp:alone"                                # he is in the new network, and the dispenser is not
        self._step("disp")
        why = self._take(self.job["ssid"], ask["password"])
        if why:
            return "disp:" + why
        self._step("go")
        for _ in range(2):
            why, _ = self._go("use", {"uuid": new})
            if why is None:
                return None
        return "disp:ahead"                                    # the dispenser went, he could not

    def work(self):
        """One change, start to end."""
        with self.lock:
            (word, ask, old), self.todo = self.todo if len(self.todo) == 3 else self.todo + (None,), None
        self.log("Wi-Fi: changing to another network" + (", with the card dispenser" if old else ""))
        try:
            why = self._follow(ask.get("id"))[0] if word == "follow" else self._change(word, ask, old)
        except Exception as e:  # noqa: BLE001
            self.log("Wi-Fi: " + type(e).__name__)
            why = "failed"
        ask = None
        if self.disp is not None:
            self.disp.moved()
        self.names_t = -1e9
        try:
            self.read()
        except Exception as e:  # noqa: BLE001
            self.log("Wi-Fi: " + type(e).__name__)
        ip = (self.now or {}).get("ip") or ""
        if why == "right":
            self.right = False
        with self.lock:
            self.job = dict(self.job, state="failed" if why else "ok", why=why or "", t=self.clock())
        self.log("Wi-Fi: " + ("not changed (%s)" % why if why else "changed") + ", his address is " + (ip or "unknown"))
        if self.done is not None:
            self.done(why is None, ip)

    def _loop(self):
        while True:
            try:
                if self.todo is not None:
                    self.work()
                elif self.want_scan:
                    self.scanning, self.want_scan = True, False
                    self._sudo("scan", wait=30.0)
                    self.read()
                    self.scanning = False
                elif self.clock() - self.look_t < LOOK and self.clock() - self.read_t >= EVERY:
                    self.read()
            except Exception as e:  # noqa: BLE001  only a page: it must never end
                self.scanning = False
                self.read_t = self.clock()
                self.log("Wi-Fi: " + type(e).__name__)
            self.wake.wait(0.5 if self.clock() - self.look_t < LOOK else 5.0)
            self.wake.clear()
