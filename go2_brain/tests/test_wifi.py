"""Changing the Wi-Fi of Neo and of the card dispenser: with a pretended NetworkManager, root helper and dispenser. No network, no robot, no rights."""
import contextlib
import io
import json
import os
import re
import tempfile
import threading
import time
import unittest
from http.server import ThreadingHTTPServer
from types import SimpleNamespace
from unittest.mock import Mock, patch
from urllib.parse import parse_qs

import alerts
import dispenser as D
import wander
import wifi
import wifi_helper as H
from tests.test_dispenser import FakeESP
from tests.test_neo import Base

SECRET = "s3cret pass\"w;ord"
WEIRD = ("Käfé: \"x\" \\ ;=", "<img src=x onerror=alert(1)>", "😀😀", "a:b\\:c", "--help", "$(reboot)")
U = ["%08x-0000-4000-8000-000000000000" % i for i in range(9)]


def esc(t):
    return t.replace("\\", "\\\\").replace(":", "\\:")


class FakeNM:
    """What nmcli, ip and sudo neo-wifi answer. nets: name -> password (None: open), signal, MHz, security."""

    def __init__(self, folder):
        self.state, self.calls, self.right, self.broken = os.path.join(folder, "state.json"), [], True, set()
        self.nets = {"HUAWEI": ("oldpassword", 80, 2412, "WPA2"), "NEO": (SECRET, 60, 2437, "WPA1 WPA2"), "FIVE": ("x" * 8, 50, 5180, "WPA2"),
                     "FIRMA": ("x" * 8, 40, 2412, "WPA2 802.1X"), "NEW3": ("x" * 8, 40, 2412, "WPA3"), "CAFE": (None, 30, 2412, "")}
        self.stored = {U[0]: "HUAWEI", U[1]: "NEO_Motors"}
        self.on, self.t = U[0], 100.0

    def clock(self):
        self.t += 0.01
        return self.t

    def sleep(self, s):
        self.t += s

    def run(self, args, data=None, wait=10.0):
        self.calls.append((list(args), data))
        a = " ".join(args)
        if args[0] == "sudo":
            if not self.right:
                return 1, ""
            return self.helper(args[3], json.loads(data) if data else None)
        if args[0] == "ip":
            return 0, "3: wlan0    inet 10.0.%d.7/24 brd 10.0.0.255 scope global wlan0" % list(self.stored).index(self.on) if self.on else ""
        if "UUID,TYPE,DEVICE,TIMESTAMP" in a:
            return 0, "\n".join(["%s:802-11-wireless:%s:%d" % (u, "wlan0" if u == self.on else "", 5) for u in self.stored] + [U[8] + ":802-3-ethernet:eth0:9"])
        if "802-11-wireless.ssid" in a:
            return 0, "connection.interface-name:\n802-11-wireless.mode:infrastructure\n802-11-wireless.ssid:%s\n" % self.stored[args[-1]]
        if "SSID-HEX" in a:
            return 0, "\n".join("%s:%s:%d:%d MHz:%s" % ("*" if self.stored.get(self.on) == n else " ", n.encode().hex().upper(), q[1], q[2], q[3]) for n, q in self.nets.items()) + "\n :::2412 MHz:WPA2"
        raise AssertionError(a)

    def helper(self, word, ask):
        if word in ("check", "scan"):
            return 0, '{"ok": true}'
        old = self.on
        if word == "use":
            u = ask["uuid"]
            name, why = self.stored[u], None
        else:
            u, name = U[len(self.stored) + 1], bytes.fromhex(ask["ssid"]).decode()
            q = self.nets.get(name)
            why = "not found" if q is None else "password" if (q[0] or "") != ask["password"] else None
        why = "timeout" if name in self.broken else why
        if why is None:
            self.stored[u], self.on = name, u
        with open(self.state, "w") as f:
            json.dump(dict(id=7, state="failed" if why else "ok", ssid=name, uuid=u, why=why or "", prev={"uuid": old, "ssid": self.stored[old]}, t=self.t), f)
        return 0, '{"ok": true, "id": 7}'


class FakeDisp:
    def __init__(self, ends=("ok", "")):
        self.ends, self.asked, self.st, self.nm = ends, [], {"online": True, "old": False, "busy": False, "job": None, "net": {}}, None

    def wifi(self, look=True):
        return dict(self.st)

    def wifi_join(self, ssid, password):
        self.asked.append((ssid, password, self.nm.stored[self.nm.on]))
        self.st["job"] = {"state": self.ends[0], "ssid": ssid, "why": self.ends[1]}
        return True

    def moved(self):
        pass


class NeoTest(unittest.TestCase):
    def setUp(self):
        self.d = tempfile.TemporaryDirectory()
        self.addCleanup(self.d.cleanup)
        self.nm, self.logs, self.done = FakeNM(self.d.name), [], []
        self.disp = FakeDisp()
        self.disp.nm = self.nm
        self.w = self.make()

    def make(self):
        w = wifi.Wifi(self.logs.append, self.disp, lambda *a: self.done.append(a), run=self.nm.run, helper=__file__, state=self.nm.state,
                      last=os.path.join(self.d.name, "last.json"), clock=self.nm.clock, sleep=self.nm.sleep)
        w.read()
        return w

    def go(self, err):
        self.assertIsNone(err)
        self.assertTrue(self.w.busy())
        self.w.work()
        self.assertFalse(self.w.busy())
        return self.w.view()

    def test_looking(self):
        v = self.w.view()
        self.assertEqual((v["now"]["ssid"], v["now"]["signal"], v["now"]["ip"], v["right"]), ("HUAWEI", 80, "10.0.0.7", True))
        self.assertEqual([q["ssid"] for q in v["saved"]], ["HUAWEI", "NEO_Motors"])
        self.assertEqual({q["ssid"]: (q["kind"], q["slow"]) for q in v["networks"]}, {"HUAWEI": ("wpa", True), "NEO": ("wpa", True), "FIVE": ("wpa", False),
                         "FIRMA": ("enterprise", True), "NEW3": ("wpa3", True), "CAFE": ("open", True)})

    def test_new_network(self):
        v = self.go(self.w.join(b"NEO".hex(), SECRET))
        self.assertEqual((v["now"]["ssid"], v["job"]["state"], v["prev"]), ("NEO", "ok", U[0]))
        self.assertEqual(self.done, [(True, "10.0.2.7")])
        v = self.go(self.w.use(v["prev"]))                                   # the way back, and he knows his address there
        self.assertEqual(v["now"]["ssid"], "HUAWEI")
        self.assertEqual(next(q["last"] for q in v["saved"] if q["ssid"] == "NEO"), "10.0.2.7")

    def test_wrong_password_and_nothing_there(self):
        v = self.go(self.w.join(b"NEO".hex(), "wrong password"))
        self.assertEqual((v["now"]["ssid"], v["job"]["state"], v["job"]["why"]), ("HUAWEI", "failed", "password"))
        self.assertNotIn("NEO", self.nm.stored.values())
        self.assertEqual(self.go(self.w.join(b"GONE".hex(), SECRET, hidden=True))["job"]["why"], "not found")
        self.nm.broken.add("NEO")
        self.assertEqual(self.go(self.w.join(b"NEO".hex(), SECRET))["job"]["why"], "timeout")
        self.assertEqual(self.done[-1], (False, "10.0.0.7"))

    def test_what_he_cannot_do_is_said_before(self):
        for net, p, word in (("FIRMA", SECRET, "user name"), ("NEW3", SECRET, "WPA3"), ("NEO", "short", "8 to 63"), ("NEO", "şəbəkəmiz", "8 to 63"), ("NEO", "x" * 64, "8 to 63"), ("NEO", "abcdefgh\n", "8 to 63")):
            self.assertIn(word, self.w.join(net.encode().hex(), p))
        for net in ("", None, "4e4", "zz", "41" * 33, "4E", ["41"]):
            self.assertIn("1 to 32", self.w.join(net, SECRET))
        self.assertIsNotNone(self.w.use(U[8]))                              # the cable is not on the list
        self.assertFalse(self.w.busy())

    def test_without_the_right_he_still_looks(self):
        self.nm.right = False
        self.w = self.make()
        v = self.w.view()
        self.assertEqual((v["right"], v["now"]["ssid"]), (False, "HUAWEI"))
        for err in (self.w.scan(), self.w.use(U[1]), self.w.join(b"NEO".hex(), SECRET)):
            self.assertIn("may not change", err)
        self.w.helper, self.nm.calls = "/nowhere", []
        self.nm.t += 60
        self.w.read()
        self.assertFalse([c for c in self.nm.calls if c[0][0] == "sudo"])                # not set up: sudo is not even asked

    def test_weird_names(self):
        for n in WEIRD:
            self.nm.nets[n] = (SECRET, 70, 2412, "WPA2")
        self.w.read()
        seen = {q["ssid"]: q["id"] for q in self.w.view()["networks"]}
        for n in WEIRD:
            self.assertEqual(seen[n], n.encode().hex())
            self.assertEqual(self.go(self.w.join(seen[n], SECRET))["now"]["ssid"], n)
        for args, _ in self.nm.calls:
            for n in WEIRD:
                self.assertNotIn(n, args)
        self.assertEqual(wifi.cells(" :%s:x\\\\::7" % esc("a:b\\")), [" ", "a:b\\", "x\\", "", "7"])

    def test_one_at_a_time(self):
        self.assertIsNone(self.w.use(U[1]))
        self.assertIn("already", self.w.use(U[1]))
        self.assertIn("already", self.w.join(b"NEO".hex(), SECRET))

    def test_password_nowhere(self):
        for p in (SECRET, "wrong password"):
            self.go(self.w.join(b"NEO".hex(), p, take=self.w.now["ssid"] != "NEO"))
        kept = json.dumps(self.w.view()) + repr(self.logs) + repr(self.done) + repr(vars(self.w))
        for n in os.listdir(self.d.name):
            with open(os.path.join(self.d.name, n)) as f:
                kept += f.read()
        for p in (SECRET, "wrong password", json.dumps(SECRET)[1:-1]):
            self.assertNotIn(p, kept)
            for args, _ in self.nm.calls:
                self.assertNotIn(p, " ".join(args))

    def test_started_again_in_the_middle(self):
        with open(self.nm.state, "w") as f:
            json.dump(dict(id=3, state="trying", ssid="NEO", prev={}, t=self.nm.t), f)
        self.w = self.make()
        self.assertTrue(self.w.busy())
        with open(self.nm.state, "w") as f:
            json.dump(dict(id=3, state="failed", ssid="NEO", why="password", prev={}, t=self.nm.t), f)
        self.w.work()
        self.assertEqual(self.w.view()["job"]["why"], "password")
        with open(self.nm.state, "w") as f:
            json.dump(dict(id=3, state="trying", ssid="NEO", prev={}, t=self.nm.t), f)
        self.w = self.make()
        self.w.work()                                                       # the helper never says how it went: not for ever
        self.assertEqual(self.w.view()["job"]["why"], "lost")

    # -------------------------------------------------- with the dispenser
    def used(self):
        return [json.loads(d).get("uuid") or "new" for a, d in self.nm.calls if a[0] == "sudo" and d]

    def test_dispenser_first_then_neo(self):
        v = self.go(self.w.join(b"NEO".hex(), SECRET, take=True))
        self.assertEqual((v["job"]["state"], v["now"]["ssid"]), ("ok", "NEO"))
        self.assertEqual(self.disp.asked, [("NEO", SECRET, "HUAWEI")])       # told while he was in the old network
        self.assertEqual(self.used(), ["new", U[0], U[3]])

    def test_dispenser_that_left_counts_as_gone_there(self):
        self.disp.ends = ("left", "")
        self.assertEqual(self.go(self.w.join(b"NEO".hex(), SECRET, take=True))["now"]["ssid"], "NEO")

    def test_nobody_is_left_behind(self):
        self.go(self.w.join(b"NEO".hex(), "wrong password", take=True))
        self.assertEqual((self.disp.asked, self.nm.on), ([], U[0]))          # does not work for him: the dispenser never hears of it
        self.disp.ends = ("failed", "network")
        v = self.go(self.w.join(b"NEO".hex(), SECRET, take=True))
        self.assertEqual((v["job"]["why"], v["now"]["ssid"]), ("disp:network", "HUAWEI"))
        self.disp.ends = ("failed", "unreachable")
        self.assertEqual(self.go(self.w.join(b"NEO".hex(), SECRET, take=True))["now"]["ssid"], "HUAWEI")
        self.assertEqual(len(self.disp.asked), 6)

    def test_taking_it_along_is_refused(self):
        self.assertIn("2.4", self.w.join(b"FIVE".hex(), "x" * 8, take=True))
        self.assertIn("already", self.w.join(b"HUAWEI".hex(), "oldpassword", take=True))
        for k, v, word in (("online", False, "answer"), ("old", True, "new program"), ("busy", True, "card")):
            self.disp.st = dict({"online": True, "old": False, "busy": False}, **{k: v})
            self.assertIn(word, self.w.join(b"NEO".hex(), SECRET, take=True))


class HelperTest(unittest.TestCase):
    """The root part, with a pretended nmcli. The real NetworkManager 1.22.10 was tried by hand, without a radio (2026-12-24)."""

    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.d = d.name
        for k, v in (("RUN", self.d), ("STATE", self.d + "/state.json"), ("TRIAL", self.d + "/nm/trial"), ("run", self.nmcli)):
            p = patch.object(H, k, v)
            p.start()
            self.addCleanup(p.stop)
        self.t = 0.0
        p = patch.object(H, "time", SimpleNamespace(monotonic=self.clock, sleep=self.sleep))
        p.start()
        self.addCleanup(p.stop)
        self.on, self.up, self.no_ip, self.args = U[0], {U[0]: 0, U[1]: 0}, set(), []
        self.other = "2: eth0    inet 192.168.123.18/24 scope global eth0"
        self.net = "10.0.0.7/24"
        self.types = {U[0]: ("802-11-wireless", "", ""), U[1]: ("802-11-wireless", "wlan0", "infrastructure"), U[2]: ("802-3-ethernet", "eth0", ""), U[3]: ("802-11-wireless", "", "ap"), U[4]: ("802-11-wireless", "wlan1", "")}

    def clock(self):
        self.t += 0.01
        return self.t

    def sleep(self, s):
        self.t += s

    def nmcli(self, *a, wait=10.0):
        self.args.append(a)
        s = " ".join(a)
        if a[0] == "ip":
            return 0, self.other + ("\n3: wlan0    inet %s scope global wlan0" % self.net if self.on and self.on not in self.no_ip else ""), ""
        if " up " in s:
            u = a[a.index("uuid") + 1]
            self.assertEqual(a[-2:], ("ifname", "wlan0"))
            code = self.up.get(u, 0)
            if not code:
                self.on = u
            return code, "", "Error: Connection activation failed: Secrets were required, but not provided" if code == 4 else ""
        if "--active" in a:
            return 0, "%s:802-11-wireless:wlan0\n%s:802-3-ethernet:eth0" % (self.on, U[2]) if self.on else "", ""
        if "UUID,TYPE,AUTOCONNECT-PRIORITY" in a:
            return 0, "%s:802-11-wireless:0\n%s:802-11-wireless:-10" % (U[0], U[1]), ""
        if "UUID,FILENAME" in a:
            return 0, "%s:%sx" % (U[5], H.DISK), ""
        if "UUID,TYPE,NAME" in a:
            return 0, "", ""
        if "delete" in a and a[-1] == self.on:
            self.on = None
        if "show" in a:
            t = self.types.get(a[-1])
            return (0, "connection.uuid:%s\nconnection.type:%s\nconnection.interface-name:%s\n802-11-wireless.mode:%s\n802-11-wireless.ssid:net" % ((a[-1],) + t), "") if t else (10, "", "")
        return 0, "", ""

    def change(self, u, new=True):
        H.change(u, new, "NEO", 1)
        with open(H.STATE) as f:
            return json.load(f)

    def test_works(self):
        s = self.change(U[5])
        self.assertEqual((s["state"], s["stored"], s["prev"]["uuid"], self.on), ("ok", True, U[0], U[5]))
        self.assertIn(("nmcli", "connection", "modify", "uuid", U[5], "connection.autoconnect", "yes", "connection.autoconnect-priority", "0"), self.args)

    def test_wrong_password_goes_back_and_stores_nothing(self):
        self.up[U[5]] = 4
        os.makedirs(os.path.dirname(H.TRIAL))
        open(H.TRIAL, "w").close()
        s = self.change(U[5])
        self.assertEqual((s["state"], s["why"], s["home"], self.on), ("failed", "password", True, U[0]))
        self.assertFalse(os.path.exists(H.TRIAL))
        self.assertIn(("nmcli", "connection", "delete", "uuid", U[5]), self.args)
        self.assertFalse([a for a in self.args if "modify" in a])

    def test_no_address_in_time(self):
        self.no_ip.add(U[5])
        s = self.change(U[5])
        self.assertEqual((s["why"], s["home"], self.on), ("no address", True, U[0]))
        self.assertLess(self.t, H.LIMIT + 5)
        self.up[U[1]] = 3
        self.assertEqual(self.change(U[1], new=False)["why"], "timeout")
        self.assertNotIn(("nmcli", "connection", "delete", "uuid", U[1]), self.args)         # a stored one stays stored
        self.assertEqual(self.on, U[0])

    def test_the_phone_network_never_gets_a_higher_place(self):
        self.assertTrue(H.keep(H.PHONE, False))
        self.assertFalse([q for q in self.args if "modify" in q])

    def test_tries_to_go_back_more_than_once(self):
        self.up.update({U[5]: 3, U[0]: 3})
        self.on = U[0]
        with patch.object(H, "active", lambda: None if any("delete" in a for a in self.args) else U[0]):
            s = self.change(U[5])
        self.assertEqual((s["state"], s["home"]), ("failed", False))
        self.assertEqual(len([a for a in self.args if "up" in a and a[a.index("uuid") + 1] == U[0]]), H.BACK)

    def test_never_the_numbers_of_the_cable_to_his_legs(self):
        real = self.nmcli

        def two(*a, **k):
            self.net = "192.168.123.40/24" if self.on == U[5] else "10.0.0.7/24"
            return real(*a, **k)
        with patch.object(H, "run", two):
            s = self.change(U[5])
        self.assertEqual((s["why"], self.on), ("same numbers", U[0]))

    def test_a_program_error_goes_back_too(self):
        with patch.object(H, "keep", side_effect=RuntimeError(SECRET)):
            s = self.change(U[5])
        self.assertEqual((s["state"], self.on), ("failed", U[0]))
        self.assertNotIn(SECRET, json.dumps(s))

    def test_only_wifi_on_wlan0(self):
        self.assertTrue(H.profile(U[1]))
        for u in (U[2], U[3], U[4], U[7]):
            self.assertRaises(H.No, H.profile, u)

    def ask(self, words, data):
        out = io.StringIO()
        with patch.object(H.sys, "stdin", SimpleNamespace(buffer=io.BytesIO(data))), contextlib.redirect_stdout(out), patch.object(H.os, "fork", side_effect=AssertionError("fork")):
            code = H.main(["neo-wifi"] + words)
        return code, json.loads(out.getvalue())

    def test_refuses_everything_else(self):
        for words in ([], ["use", "eth0"], ["delete"], ["--help"], ["join", SECRET]):
            self.assertEqual(self.ask(words, b"{}"), (2, {"ok": False, "error": "refused"}))
        self.assertEqual(self.args, [])
        for word, data in (("use", b"[]"), ("use", b"{"), ("use", b'{"uuid": "eth0"}'), ("use", json.dumps({"uuid": U[2]}).encode()), ("join", b'{"ssid": "../x", "password": "12345678"}'),
                           ("join", b'{"ssid": "4e", "password": "a\\nb=c1234"}'), ("join", b'{"ssid": "4e", "password": 12345678}')):
            code, out = self.ask([word], data)
            self.assertEqual((code, out["ok"]), (1, False), data)
        self.assertFalse([a for a in self.args if "up" in a])
        self.assertFalse(os.path.exists(H.TRIAL))

    def test_the_file_for_networkmanager(self):
        for n in WEIRD + ("x\n[ipv4]\nmethod=shared",):
            t = H.keyfile(n.encode()[:32], SECRET, U[5], False)
            self.assertNotIn(SECRET, t)
            self.assertEqual(re.findall(r"^\[.*", t, re.M), ["[connection]", "[wifi]", "[wifi-security]", "[ipv4]", "[ipv6]"])
            self.assertEqual(bytes(int(b) for b in re.search(r"^ssid=(.*);$", t, re.M).group(1).split(";")), n.encode()[:32])
            self.assertIn("autoconnect=false", t)
        self.assertIn("psk=f42c6fc52df0ebef9ebb4b90b38a5f902e83fe1b135a70e23aed762e9710a12e", H.keyfile(b"IEEE", "password", U[5], False))      # the example of IEEE 802.11i
        self.assertNotIn("security", H.keyfile(b"CAFE", "", U[5], False))


class ESP(FakeESP):
    """The dispenser with the program of 2026-12-24. nets: name -> password; reach: names Neo can reach it in."""

    def __init__(self):
        super().__init__()
        self.w = dict(ok=True, connected=True, ip="10.0.0.9", rssi=-50, ssid="HUAWEI", hotspot=False, hotspot_ssid="KartVerici-1", result="none", scanning=False, saved=["HUAWEI"], networks=[])
        self.nets, self.reach, self.old, self.got, self.away = {"HUAWEI": "oldpassword", "NEO": SECRET, WEIRD[0]: SECRET}, {"HUAWEI", "NEO", WEIRD[0]}, False, [], False

    def handler(self):
        fake, base = self, super().handler()

        class H2(base):
            def do_GET(self):
                if fake.away:
                    self.connection.close()
                elif self.path == "/api/wifi" and not fake.old:
                    self._json(fake.w)
                elif self.path == "/api/wifi":
                    self.send_error(404)
                else:
                    super().do_GET()

            def do_POST(self):
                body = self.rfile.read(int(self.headers.get("Content-Length", 0))).decode()
                fake.got.append((self.path, body))
                if self.path == "/api/wifi/scan":
                    fake.w["networks"] = [{"ssid": n, "rssi": -40, "lock": True} for n in fake.nets]
                    self._json({"ok": True})
                elif self.path == "/api/wifi":
                    q = parse_qs(body, keep_blank_values=True)
                    fake.w["result"] = "trying"
                    threading.Timer(0.3, fake.change, (q["ssid"][0], q["pass"][0])).start()
                    self._json({"ok": True, "result": "trying"})
                else:
                    super().do_POST()
        return H2

    def change(self, ssid, password):
        if self.nets.get(ssid) != password:
            self.w["result"] = "failed"
        else:
            self.w.update(result="ok", ssid=ssid)
            self.away = ssid not in self.reach


class DispenserTest(unittest.TestCase):
    def setUp(self):
        self.fake, self.logs = ESP(), []
        srv = ThreadingHTTPServer(("127.0.0.1", 0), self.fake.handler())
        srv.handle_error = lambda *a: None
        threading.Thread(target=srv.serve_forever, daemon=True).start()
        self.addCleanup(srv.server_close)
        self.addCleanup(srv.shutdown)
        self.d = D.Dispenser("127.0.0.1:%d" % srv.server_address[1], log=self.logs.append, poll=0.05, take_timeout=1.0, idle_poll=0.1, join_timeout=1.5).start()

    def until(self, f, secs=5.0):
        t = time.time()
        while not f():
            self.assertLess(time.time() - t, secs)
            time.sleep(0.02)

    def join(self, ssid, password):
        self.assertTrue(self.d.wifi_join(ssid, password))
        self.until(lambda: self.d.wifi()["job"]["state"] != "trying")
        j = self.d.wifi()["job"]
        return j["state"], j["why"]

    def test_looks_only_when_asked(self):
        time.sleep(0.4)
        self.assertIsNone(self.d.wifi(look=False)["net"])
        self.d.wifi()
        self.until(lambda: self.d.wifi()["net"])
        self.assertTrue(self.d.wifi_scan())
        self.until(lambda: self.d.wifi()["net"]["networks"])

    def test_new_network(self):
        self.assertEqual(self.join("NEO", SECRET), ("ok", ""))
        self.assertEqual(self.join(WEIRD[0], SECRET), ("ok", ""))
        self.assertEqual(self.join("NEO", "wrong password"), ("failed", "network"))
        self.assertNotIn("wrong", repr(self.logs) + repr(self.d.wifi()) + repr(self.d.status()) + repr(vars(self.d)))
        self.assertNotIn(SECRET, repr(self.logs) + repr(self.d.wifi()) + repr(self.d.status()) + repr(vars(self.d)))
        self.assertFalse([p for p, _ in self.fake.got if "pass" in p])

    def test_left_for_a_network_neo_is_not_in(self):
        self.fake.reach.remove("NEO")
        self.assertEqual(self.join("NEO", SECRET), ("left", ""))

    def test_old_program(self):
        self.fake.old = True
        self.d.wifi()
        self.until(lambda: self.d.wifi()["old"])
        self.assertEqual(self.join("NEO", SECRET), ("failed", "old"))
        self.assertEqual(self.fake.got, [])

    def test_never_while_a_card_is_given(self):
        self.d.wifi()
        self.assertTrue(self.d.give_card())
        self.assertFalse(self.d.wifi_join("NEO", SECRET))
        self.assertFalse(self.d.wifi_scan())
        self.until(lambda: self.d.status()["phase"] == "waiting_take")
        self.assertFalse(self.d.wifi_join("NEO", SECRET))
        self.fake.take_card()
        self.until(lambda: self.d.status()["phase"] == "idle")
        self.assertTrue(self.d.wifi_join("NEO", SECRET))
        self.assertFalse(self.d.give_card())                                 # and no card while it changes
        self.assertTrue(self.d.status()["wifi"])
        self.until(lambda: self.d.wifi()["job"]["state"] == "ok")
        self.assertTrue(self.d.give_card())


class RobotTest(Base):
    """What the app may ask for, and when."""

    def setUp(self):
        super().setUp()
        self.ctl, self.r = self.world()
        self.ctl.alerts = alerts.Alerts(None, self.ctl.log, background=False)
        self.ctl.args.port = 8080
        self.w = self.ctl.wifi = Mock()
        self.w.busy.return_value = False
        self.w.join.return_value = self.w.use.return_value = self.w.scan.return_value = None
        self.w.view.return_value = {"right": True}
        self.d = self.ctl.disp = Mock()
        self.d.status.return_value = {"phase": "idle"}
        self.d.wifi.return_value = {"job": None}
        self.d.wifi_join.return_value = True

    def ask(self, **body):
        return self.ctl.api("/api/wifi", body)

    def test_goes_to_the_right_worker(self):
        self.assertTrue(self.ask(do="join", net="4e", password=SECRET, take=True)["ok"])
        self.w.join.assert_called_with("4e", SECRET, False, True)
        self.assertTrue(self.ask(do="disp", name="NEO", password=SECRET)["ok"])
        self.d.wifi_join.assert_called_with("NEO", SECRET)
        for bad in (dict(do="x"), dict(), dict(do="disp", name="", password=SECRET), dict(do="disp", name="x" * 33, password=""), dict(do="disp", name="NEO", password="short"), dict(do="disp", name=5)):
            self.assertFalse(self.ask(**bad)["ok"], bad)

    def test_refused_while_anything_is_going_on(self):
        on, off = Mock(), Mock()
        on.active.return_value, off.active.return_value = True, False
        for name, value, word in (("auto", True, "STOP"), ("roam", True, "STOP"), ("track", True, "STOP"), ("home", on, "charger"), ("dockrun", on, "charger"), ("leaving", True, "charger"),
                                  ("moving", True, "moving"), ("come", on, "moving"), ("greet", on, "moving"), ("play", on, "moving"), ("busy_until", 1e12, "moving")):
            was = getattr(self.ctl, name)
            setattr(self.ctl, name, value)
            for body in (dict(do="join", net="4e", password=SECRET), dict(do="use", uuid=U[1]), dict(do="disp", name="NEO", password=SECRET), dict(do="scan"), dict(do="disp_scan")):
                self.assertIn(word, self.ask(**body)["error"], name)
            self.assertIn(word, self.ctl.wifi_json()["no"])
            setattr(self.ctl, name, was)
        self.r.remote_active = lambda: True
        self.assertIn("remote", self.ask(do="use", uuid=U[1])["error"])
        self.r.remote_active = lambda: False
        self.d.status.return_value = {"phase": "dispensing"}
        self.assertIn("card", self.ask(do="use", uuid=U[1])["error"])
        self.w.join.assert_not_called()
        self.w.use.assert_not_called()
        self.d.wifi_join.assert_not_called()

    def test_not_while_the_dispenser_changes(self):
        self.d.wifi.return_value = {"job": {"state": "trying"}}
        self.assertIn("dispenser", self.ask(do="use", uuid=U[1])["error"])

    def test_starts_nothing_while_he_changes_and_stop_works(self):
        self.w.busy.return_value = True
        acted = len(self.r.actions)
        for path, body in (("/api/auto", {"on": True}), ("/api/home", {"on": True}), ("/api/undock", {}), ("/api/party", {}), ("/api/card", {}), ("/api/action", {"name": "hello"}), ("/api/joy", {"vx": 1}), ("/api/play", {"now": True})):
            self.assertIn("Wi-Fi", self.ctl.api(path, body)["error"], path)
        self.assertFalse(self.ctl.auto or self.ctl.roam)
        self.assertEqual(len(self.r.actions), acted)
        for path in ("/api/stop", "/api/joy"):
            self.assertTrue(self.ctl.api(path, {})["ok"])
        self.assertTrue(self.ctl.api("/api/auto", {"on": False})["ok"])

    def test_password_not_in_status_log_or_alerts(self):
        self.w.join.return_value = "no"
        self.ask(do="join", net="4e", password=SECRET)
        self.ctl.wifi_done(True, "10.0.0.7")
        self.ctl.wifi_done(False, "")
        self.go(self.ctl, 1)
        import blackbox
        frame = blackbox.frame(self.ctl, None, None, None, "", None, False)
        kept = repr(self.ctl.status) + repr(self.ctl.log.mock_calls) + repr(self.ctl.alerts.list()) + repr(frame) + json.dumps(self.ctl.wifi_json(), default=str)
        self.assertNotIn(SECRET, kept)
        self.assertIn("http://10.0.0.7:8080", self.ctl.alerts.list()[0]["text"])
        self.assertEqual(len(self.ctl.alerts.list()), 2)


class HotspotTest(unittest.TestCase):
    """His own network: when it opens, when it closes, and that the app works from inside it."""

    def setUp(self):
        d = tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        for k, v in (("RUN", d.name), ("STATE", d.name + "/state.json"), ("TRIAL", d.name + "/nm/trial"), ("SEEN", d.name + "/seen.txt"), ("run", self.nm)):
            p = patch.object(H, k, v)
            p.start()
            self.addCleanup(p.stop)
        self.t, self.on, self.phone, self.log, self.ups = 0.0, None, False, [], []
        self.air, self.fails = {"NEO": 60, "Other": 90}, set()
        self.stored = {U[1]: ("NEO", "yes", "0"), U[2]: ("HUAWEI", "yes", "5"), U[3]: ("OFF", "no", "9"), H.HOT: (H.HOT_NAME, "no", "0")}
        p = patch.object(H, "time", SimpleNamespace(monotonic=lambda: self.t, sleep=self.sleep))
        p.start()
        self.addCleanup(p.stop)
        self.h = H.Hotspot(lambda: self.t, self.sleep, self.log.append)

    def sleep(self, s):
        self.t += s

    def nm(self, *a, wait=10.0):
        s = " ".join(a)
        if a[0] == "iw":
            return 0, "Station aa:bb (on wlan0)" if self.phone else "", ""
        if a[0] == "ip":
            return 0, "2: eth0    inet 192.168.123.18/24 x" + ("\n3: wlan0    inet 10.0.0.7/24 x" if self.on else ""), ""
        if " up " in s:
            u = a[a.index("uuid") + 1]
            self.ups.append(u)
            self.t += 2
            if u in self.fails or u != H.HOT and self.stored[u][0] not in self.air:
                return 4, "", ""
            self.on = u
        elif " down " in s:
            self.on = None
        elif "--active" in a:
            return 0, "%s:802-11-wireless:wlan0" % self.on if self.on else "", ""
        elif "SSID-HEX" in s:
            self.assertIsNone(self.on)                                  # he cannot look around while his own is on
            return 0, "\n".join(" :%s:%d:2412 MHz:WPA2" % (n.encode().hex().upper(), q) for n, q in self.air.items()), ""
        elif "UUID,TYPE,AUTOCONNECT,AUTOCONNECT-PRIORITY" in a:
            return 0, "\n".join("%s:802-11-wireless:%s:%s" % ((u,) + q[1:]) for u, q in self.stored.items()), ""
        elif "show" in a and a[-1] in self.stored:
            return 0, "connection.uuid:%s\nconnection.type:802-11-wireless\nconnection.interface-name:wlan0\n802-11-wireless.mode:%s\n802-11-wireless.ssid:%s" % (
                a[-1], "ap" if a[-1] == H.HOT else "infrastructure", self.stored[a[-1]][0]), ""
        return 0, "", ""

    def wait(self, s):
        end = self.t + s
        while self.t < end:
            self.h.tick()
            self.t += 3

    def test_opens_only_after_a_minute_without_a_network(self):
        self.air = {"Other": 90}
        self.wait(H.ALONE - 10)
        self.assertIsNone(self.on)
        self.wait(25)
        self.assertEqual((self.on, self.ups), (H.HOT, [H.HOT]))
        with open(H.SEEN) as f:
            self.assertEqual([n["ssid"] for n in wifi.networks(f.read())], ["Other"])

    def test_never_while_he_is_in_a_network(self):
        self.on = U[1]
        self.wait(1000)
        self.assertEqual((self.on, self.ups), (U[1], []))

    def test_takes_a_known_network_first(self):
        self.wait(H.ALONE + 20)
        self.assertEqual(self.on, U[1])                                 # never OFF (not by himself), never Other (unknown)
        self.assertNotIn(H.HOT, self.ups)

    def test_goes_back_when_the_network_returns_but_not_under_a_phone(self):
        self.air = {}
        self.wait(H.ALONE + 20)
        self.assertEqual(self.on, H.HOT)
        self.air, self.phone = {"HUAWEI": 50}, True
        self.wait(1000)
        self.assertEqual(self.on, H.HOT)
        self.phone = False
        self.wait(H.AGAIN + 30)
        self.assertEqual(self.on, U[2])

    def test_known_network_that_does_not_work(self):
        self.fails = {U[1]}
        self.wait(H.ALONE + 20)
        self.assertEqual((self.on, self.ups), (H.HOT, [U[1], H.HOT]))

    def test_wrong_password_from_inside_opens_it_again_at_once(self):
        self.air = {}
        self.wait(H.ALONE + 20)
        self.stored[U[5]], self.fails = ("NEW", "no", "0"), {U[5]}
        with patch.object(H, "drop", lambda u: setattr(self, "on", None)):
            H.change(U[5], True, "NEW", 1)
        with open(H.STATE) as f:
            s = json.load(f)
        self.assertEqual((s["state"], s["prev"]["uuid"], self.on), ("failed", None, None))
        self.wait(1)
        self.assertEqual(self.on, H.HOT)

    def test_join_from_inside(self):
        self.air = {}
        self.wait(H.ALONE + 20)
        self.stored[U[5]], self.air = ("NEW", "no", "0"), {"NEW": 70}
        H.change(U[5], True, "NEW", 1)
        with open(H.STATE) as f:
            self.assertEqual(json.load(f)["state"], "ok")
        self.wait(400)
        self.assertEqual(self.on, U[5])

    def test_the_app_cannot_choose_or_change_it(self):
        self.assertRaises(H.No, H.profile, H.HOT)

    def test_the_file(self):
        t = H.hotspot_file(SECRET)
        self.assertNotIn(SECRET, t)
        for q in ("mode=ap", "autoconnect=false", "method=shared", "address1=10.42.0.1/24", "ssid=NEO-ROBOT", "uuid=" + wifi.HOT):
            self.assertIn(q + "\n", t)
        for bad in ("short", "x" * 64, "a\nb=c12345", "şifrəşifrə"):
            self.assertRaises(H.No, H.hotspot_file, bad)

    def test_the_phone_network_is_the_last_choice(self):
        t = H.phone_file(SECRET)
        self.assertNotIn(SECRET, t)
        for q in ("id=neo phone", "uuid=" + H.PHONE, "autoconnect=true", "autoconnect-priority=-50", "mode=infrastructure", "ssid=" + "".join("%d;" % b for b in b"NEO-SETUP"), "method=auto"):
            self.assertIn(q + "\n", t)
        self.assertEqual(re.findall(r"^\[.*", t, re.M), ["[connection]", "[wifi]", "[wifi-security]", "[ipv4]", "[ipv6]"])
        for bad in ("", "short"):
            self.assertRaises(H.No, H.phone_file, bad)

    def test_the_page(self):
        with tempfile.TemporaryDirectory() as d:
            nm = FakeNM(d)
            seen = os.path.join(d, "seen.txt")
            with open(seen, "w") as f:
                f.write(" :%s:70:2412 MHz:WPA2\n" % b"HUAWEI".hex().upper())

            def run(args, data=None, wait=10.0):
                a = " ".join(args)
                if "UUID,TYPE,DEVICE,TIMESTAMP" in a:
                    return 0, "%s:802-11-wireless:wlan0:9\n%s:802-11-wireless::5" % (wifi.HOT, U[0])
                if args[-1] == wifi.HOT:
                    return 0, H.HOT_NAME + "\n" if "-g" in args else "connection.interface-name:wlan0\n802-11-wireless.mode:ap\n802-11-wireless.ssid:NEO-ROBOT\n"
                return nm.run(args, data, wait)
            w = wifi.Wifi(lambda *a: None, run=run, helper=__file__, state=nm.state, last=os.path.join(d, "l"), clock=nm.clock, sleep=nm.sleep, seen=seen)
            w.read()
            v = w.view()
        self.assertEqual((v["hotspot"], v["now"], [q["ssid"] for q in v["saved"]], [q["ssid"] for q in v["networks"]]), ("NEO-ROBOT", None, ["HUAWEI"], ["HUAWEI"]))
        self.assertIsNone(w.join(b"HUAWEI".hex(), "password1"))


class SetupTest(unittest.TestCase):
    def test_the_right_is_four_words_and_nothing_else(self):
        with open(os.path.join(wander.HERE, "wifi_setup.sh")) as f:
            rule = re.search(r'^echo "\$user (.*)" > "\$new"', f.read(), re.M).group(1)
        self.assertEqual(rule, "ALL=(root) NOPASSWD: NOLOG_INPUT: NOLOG_OUTPUT: $tool check, $tool scan, $tool use, $tool join")

    def test_no_hotspot_with_the_adapter_that_freezes_him(self):
        with open(os.path.join(wander.HERE, "wifi_setup.sh")) as f:
            s = f.read()
        self.assertLess(s.index('= mt76x2u ]'), s.index("hotspot-setup"))
        self.assertLess(s.index('= mt76x2u ]'), s.index("systemctl enable"))


if __name__ == "__main__":
    unittest.main()
