#!/usr/bin/python3 -I
"""Changes Neo's Wi-Fi network. Runs as root, installed as /usr/local/sbin/neo-wifi by wifi_setup.sh. Only ever touches wlan0.

    neo-wifi check      says that the right is there
    neo-wifi scan       looks for networks (the list itself needs no rights)
    neo-wifi use        goes to a stored network.  stdin: {"uuid": "..."}
    neo-wifi join       goes to a new network.     stdin: {"ssid": "<hex>", "password": "...", "hidden": false}

Three more words are for root alone, the app cannot use them:
    neo-wifi hotspot         the service neo-hotspot: his own network, whenever he is in no other one (class Hotspot)
    neo-wifi hotspot-setup   stores its password.  stdin: the password
    neo-wifi phone-setup     stores NEO-SETUP, a hotspot somebody opens on a phone to reach him.  stdin: the password

No other words and nothing else on the command line: names and passwords come in through stdin, so nobody sees them in "ps".

use and join answer at once and go on in a process of their own, that nobody but root can stop. It gives the new network LIMIT seconds to
connect with an address; else it goes back to the network he came from. A new network is a file in /run (memory) that does not connect by
itself. It is stored only after it worked, and then not the password but the key made from it, which opens that one network only.
How it went is in STATE, for everybody to read, without the password.
"""
import fcntl
import hashlib
import ipaddress
import json
import os
import re
import signal
import subprocess
import sys
import time
import uuid

DEV = "wlan0"
LIMIT = 25                  # s to connect and get an address
BACK = 3                    # tries to go back, then NetworkManager takes a stored network by itself
RUN = "/run/neo-wifi"
STATE = RUN + "/state.json"
TRIAL = "/run/NetworkManager/system-connections/neo-wifi-trial.nmconnection"
DISK = "/etc/NetworkManager/system-connections/"
MARK = "app "               # names of the networks added here begin with this
WIFI = "802-11-wireless"
HOT = "6e656f00-0000-4000-8000-000000000001"      # his own network: the same name, password and address on every start. wifi.py knows this number too
HOT_NAME, HOT_IP = "NEO-ROBOT", "10.42.0.1"
PHONE, PHONE_NAME, PHONE_FILE = "6e656f00-0000-4000-8000-000000000002", "NEO-SETUP", DISK + "neo-phone.nmconnection"
HOT_FILE = DISK + "neo-hotspot.nmconnection"
SEEN = RUN + "/seen.txt"    # the networks he saw before he opened it: with one radio he cannot look around meanwhile
ALONE = 60.0                # s without a network, then he opens his own. After a start the adapter alone needs 50
AGAIN = 180.0               # s: so often he looks for a network he knows, while no phone is in his own
UUID = re.compile(r"[0-9a-f]{8}(-[0-9a-f]{4}){3}-[0-9a-f]{12}\Z")
ENV = {"PATH": "/usr/sbin:/usr/bin:/sbin:/bin", "LC_ALL": "C"}


class No(Exception):
    """Refused, or it did not work. The text is one word for wifi.py, never what a program said."""


def run(*args, wait=10.0):
    """-> (exit code, output, errors). Never a shell, never a secret in args."""
    try:
        p = subprocess.run(args, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.PIPE, timeout=wait, env=ENV)
        return p.returncode, p.stdout.decode("utf-8", "replace"), p.stderr.decode("utf-8", "replace")
    except (OSError, subprocess.TimeoutExpired):
        return 124, "", ""


def pairs(text):
    """nmcli -t ... show uuid: one name:value a line, values as they are. The first one counts: a name with a line break cannot add settings."""
    d = {}
    for q in text.split("\n"):
        k, _, v = q.partition(":")
        d.setdefault(k, v)
    return d


def rows(fields, *more):
    """nmcli -t as a table: here \\ stands before every : and \\ of a value."""
    code, out, _ = run("nmcli", "-t", "-f", fields, "connection", "show", *more)
    return [[re.sub(r"\\(.)", r"\1", c) for c in re.findall(r"(?:^|:)((?:\\.|[^:\\])*)", q)] for q in out.splitlines()]


def active():
    """uuid of what is on wlan0 now, or None."""
    return next((r[0] for r in rows("UUID,TYPE,DEVICE", "--active") if r[1:] == [WIFI, DEV]), None)


def profile(u):
    """Settings of a stored network that may be used on wlan0. Everything else, eth0 above all, is refused."""
    code, out, _ = run("nmcli", "-t", "-f", "connection,802-11-wireless", "connection", "show", "uuid", u)
    p = pairs(out)
    if code or p.get("connection.uuid") != u:
        raise No("unknown")
    if p.get("connection.type") != WIFI or p.get("connection.interface-name") not in ("", DEV) or p.get("802-11-wireless.mode") not in ("", "infrastructure"):
        raise No("refused")
    return p


def addresses():
    """-> (address on wlan0 or None, networks on the other cables)"""
    mine, others = None, []
    for q in run("ip", "-4", "-o", "addr", "show")[1].splitlines():
        m = re.match(r"\d+: (\S+)\s+inet (\d+\.\d+\.\d+\.\d+)(?:/(\d+))?", q)
        if m:
            i = ipaddress.ip_interface("%s/%s" % (m.group(2), m.group(3) or 32))
            if m.group(1) == DEV:
                mine = i
            else:
                others.append(i.network)
    return mine, others


def keyfile(ssid, password, u, hidden):
    """What NetworkManager reads. The name goes in as numbers and the key as hex digits: nothing in them can mean anything."""
    if not 1 <= len(ssid) <= 32:
        raise No("bad name")
    if re.fullmatch(r"[0-9a-fA-F]{64}", password):
        key = password.lower()
    elif not password:
        key = ""
    elif 8 <= len(password) <= 63 and all(" " <= c <= "~" for c in password):
        key = hashlib.pbkdf2_hmac("sha1", password.encode(), ssid, 4096, 32).hex()
    else:
        raise No("bad password")
    name = MARK + (re.sub(r"[^A-Za-z0-9 _.-]", "", ssid.decode("utf-8", "replace")).strip() or u[:8])
    return ("[connection]\nid=%s\nuuid=%s\ntype=wifi\ninterface-name=%s\nautoconnect=false\n\n[wifi]\nmode=infrastructure\nssid=%s\n%s\n%s"
            "[ipv4]\nmethod=auto\nmay-fail=false\n\n[ipv6]\nmethod=auto\n"
            % (name, u, DEV, "".join("%d;" % b for b in ssid), "hidden=true\n" if hidden else "", "[wifi-security]\nkey-mgmt=wpa-psk\npsk=%s\n\n" % key if key else ""))


def tell(**kw):
    kw["t"] = round(time.monotonic(), 1)                      # since the start of the computer: a new network may set the clock
    with open(STATE + ".new", "w") as f:
        json.dump(kw, f)
    os.chmod(STATE + ".new", 0o644)
    os.replace(STATE + ".new", STATE)


def reason(code, err):
    for part, why in (("ecrets were required", "password"), ("could not be found", "not found"), ("IP config", "no address"), ("imeout", "timeout")):
        if part in err:
            return why
    return "timeout" if code in (3, 124) else "failed"


def connect(u):
    """-> None when wlan0 has an address in that network, else one word."""
    t0 = time.monotonic()
    code, _, err = run("nmcli", "--wait", str(LIMIT), "connection", "up", "uuid", u, "ifname", DEV, wait=LIMIT + 5)
    if code:
        return reason(code, err)
    while True:
        mine, others = addresses()
        if mine is not None and active() == u:
            # 192.168.123.x is the cable to his legs: a Wi-Fi with the same numbers could cut him off from his own body
            return "same numbers" if any(mine.network.overlaps(n) for n in others) else None
        if time.monotonic() - t0 > LIMIT:
            return "no address"
        time.sleep(0.5)


def keep(u, new):
    """It worked: he may take it by himself, and prefers it after a restart. -> is it stored?"""
    if u == PHONE:
        return True                                            # the last choice, also after somebody tapped it in the app
    first = [0]
    for r in rows("UUID,TYPE,AUTOCONNECT-PRIORITY"):
        if r[1] == WIFI and r[0] != u and re.fullmatch(r"-?\d+", r[2]):
            first.append(int(r[2]))
    top = str(max(first))
    if run("nmcli", "connection", "modify", "uuid", u, "connection.autoconnect", "yes", "connection.autoconnect-priority", top)[0]:
        return False
    if not new:
        return True
    return any(r[0] == u and r[1].startswith(DISK) for r in rows("UUID,FILENAME"))


def drop(u):
    run("nmcli", "connection", "delete", "uuid", u)
    if os.path.exists(TRIAL):
        os.remove(TRIAL)


def twins(u, ssid):
    """The same network, added here before with an older password."""
    for r in rows("UUID,TYPE,NAME"):
        if r[1] == WIFI and r[0] != u and r[2].startswith(MARK):
            f = "802-11-wireless.ssid"
            if pairs(run("nmcli", "-t", "-f", f, "connection", "show", "uuid", r[0])[1]).get(f) == ssid:
                run("nmcli", "connection", "delete", "uuid", r[0])


def change(u, new, name, job):
    """In its own process. Whatever goes wrong in here, he ends on the old network."""
    old, why = active(), "failed"
    if old == HOT:
        old = None                                             # nothing to go back to: the service opens it again
    prev = {"uuid": old, "ssid": ""}
    try:
        if old:
            prev["ssid"] = profile(old).get("802-11-wireless.ssid", "")
        tell(id=job, state="trying", ssid=name, uuid=u, prev=prev)
        time.sleep(1.5)                                        # the phone still gets the answer
        why = connect(u) if old != u else None
        if why is None:
            stored = keep(u, new)
            if new:
                twins(u, name)
            tell(id=job, state="ok", ssid=name, uuid=u, prev=prev, stored=stored)
            return
    except Exception:  # noqa: BLE001
        why = "failed"
    tell(id=job, state="back", ssid=name, why=why, prev=prev)
    if new:
        drop(u)
    ok = False
    for _ in range(BACK if old and old != u else 0):
        ok = active() == old and addresses()[0] is not None or connect(old) in (None, "same numbers")
        if ok:
            break
        time.sleep(2.0)
    tell(id=job, state="failed", ssid=name, why=why, prev=prev, home=ok)


def start(word, ask):
    """Checks everything, then goes on in a process that does not end with the one that asked."""
    if not isinstance(ask, dict):
        raise No("refused")
    os.makedirs(RUN, 0o755, exist_ok=True)
    os.chmod(RUN, 0o755)
    lock = os.open(RUN + "/lock", os.O_CREAT | os.O_RDWR, 0o600)
    try:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except OSError:
        raise No("busy")
    if word == "use":
        u = ask.get("uuid")
        if not isinstance(u, str) or not UUID.match(u):
            raise No("refused")
        name = profile(u).get("802-11-wireless.ssid", "")
    else:
        if not isinstance(ask.get("ssid"), str) or not isinstance(ask.get("password"), str) or not re.fullmatch(r"([0-9a-f]{2}){1,32}", ask["ssid"]):
            raise No("bad name")
        u, ssid = str(uuid.uuid4()), bytes.fromhex(ask["ssid"])
        text, name = keyfile(ssid, ask["password"], u, ask.get("hidden") is True), ssid.decode("utf-8", "replace")
        os.makedirs(os.path.dirname(TRIAL), 0o755, exist_ok=True)
        if os.path.exists(TRIAL):
            os.remove(TRIAL)
        with os.fdopen(os.open(TRIAL, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "w") as f:
            f.write(text)
        if run("nmcli", "connection", "load", TRIAL)[0] or pairs(run("nmcli", "-t", "-f", "connection", "connection", "show", "uuid", u)[1]).get("connection.uuid") != u:
            os.remove(TRIAL)
            raise No("failed")
    job = int(time.monotonic() * 1000)
    if os.fork():
        return job
    os.setsid()
    for s in (signal.SIGTERM, signal.SIGHUP, signal.SIGINT, signal.SIGPIPE):
        signal.signal(s, signal.SIG_IGN)
    if os.fork():
        os._exit(0)
    null = os.open(os.devnull, os.O_RDWR)
    for fd in (0, 1, 2):
        os.dup2(null, fd)
    try:
        change(u, word == "join", name, job)
    finally:
        os._exit(0)


def phones():
    """Is a phone in his own network?"""
    code, out, _ = run("iw", "dev", DEV, "station", "dump")
    if code == 0:
        return "Station " in out
    return bool(re.search(r"REACHABLE|DELAY|PROBE", run("ip", "neigh", "show", "dev", DEV)[1]))


def known(text):
    """Stored networks he may join by himself and that are in the air now, best first. text: nmcli's list"""
    air = {}
    for q in text.splitlines():
        c = [re.sub(r"\\(.)", r"\1", x) for x in re.findall(r"(?:^|:)((?:\\.|[^:\\])*)", q)]
        if len(c) == 5 and re.fullmatch(r"([0-9A-Fa-f]{2}){1,32}", c[1]) and c[2].isdigit():
            n = bytes.fromhex(c[1]).decode("utf-8", "replace")
            air[n] = max(air.get(n, 0), int(c[2]))
    l = []
    for u, typ, auto, prio in (r for r in rows("UUID,TYPE,AUTOCONNECT,AUTOCONNECT-PRIORITY") if len(r) == 4):
        if typ == WIFI and auto == "yes" and u != HOT:
            try:
                n = profile(u).get("802-11-wireless.ssid", "")
            except No:
                continue
            if n in air:
                l.append((int(prio) if re.fullmatch(r"-?\d+", prio) else 0, air[n], u))
    return [u for _, _, u in sorted(l, reverse=True)]


class Hotspot:
    """The service. He is in no network for ALONE seconds: he opens his own, so that a phone can reach the app and choose one. Nothing here
    needs Neo's program. While a phone is in it he stays; else he looks every AGAIN seconds whether a network he knows is back."""

    def __init__(self, clock=time.monotonic, sleep=time.sleep, log=print):
        self.clock, self.sleep, self.log = clock, sleep, log
        self.gone, self.looked, self.mine = None, clock(), False      # mine: his own network was on at the last look

    def tick(self):
        t, u = self.clock(), active()
        if u == HOT:
            self.gone, self.mine = None, True
            if phones():
                self.looked = t
            elif t - self.looked >= AGAIN:
                self.look()
            return
        if u:
            self.mine = False
            if addresses()[0] is not None:
                self.gone = None
                return
        if self.gone is None:
            self.gone = t
        if self.mine or t - self.gone >= ALONE:               # mine: the app tried a network and it did not work. Open again at once
            self.look()

    def look(self):
        """A network he knows, else his own."""
        if active() == HOT:
            run("nmcli", "connection", "down", "uuid", HOT)
        run("nmcli", "device", "wifi", "rescan", "ifname", DEV)
        self.sleep(5.0)
        text = run("nmcli", "-t", "-f", "IN-USE,SSID-HEX,SIGNAL,FREQ,SECURITY", "device", "wifi", "list", "ifname", DEV, "--rescan", "no")[1]
        if text.strip():
            with open(SEEN + ".new", "w") as f:
                f.write(text)
            os.chmod(SEEN + ".new", 0o644)
            os.replace(SEEN + ".new", SEEN)
        self.mine, self.gone = False, None
        for u in known(text)[:3]:
            if connect(u) is None:
                self.log("in a network he knows again")
                return
        ok = run("nmcli", "--wait", str(LIMIT), "connection", "up", "uuid", HOT, "ifname", DEV, wait=LIMIT + 5)[0] == 0
        self.log("no network: his own one is " + ("on" if ok else "NOT on"))
        self.mine, self.looked = ok, self.clock()

    def loop(self):
        os.makedirs(RUN, 0o755, exist_ok=True)
        os.chmod(RUN, 0o755)
        while True:
            lock = os.open(RUN + "/lock", os.O_CREAT | os.O_RDWR, 0o600)
            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                self.tick()
            except BlockingIOError:                            # the app is changing his network right now
                self.gone = None
            except Exception as e:  # noqa: BLE001  it must never end
                self.log("error: " + type(e).__name__)
            finally:
                os.close(lock)
            self.sleep(3.0)


def hotspot_file(password):
    if not (8 <= len(password) <= 63 and all(" " <= c <= "~" for c in password)):
        raise No("bad password")
    key = hashlib.pbkdf2_hmac("sha1", password.encode(), HOT_NAME.encode(), 4096, 32).hex()
    return ("[connection]\nid=neo hotspot\nuuid=%s\ntype=wifi\ninterface-name=%s\nautoconnect=false\n\n[wifi]\nmode=ap\nband=bg\nchannel=6\nssid=%s\n\n"
            "[wifi-security]\nkey-mgmt=wpa-psk\nproto=rsn;\npairwise=ccmp;\ngroup=ccmp;\npsk=%s\n\n[ipv4]\nmethod=shared\naddress1=%s/24\n\n[ipv6]\nmethod=ignore\n"
            % (HOT, DEV, HOT_NAME, key, HOT_IP))


def phone_file(password):
    """Joined by himself, but only when no other network he knows is there: the lowest priority."""
    if not password:
        raise No("bad password")
    t = keyfile(PHONE_NAME.encode(), password, PHONE, False)
    return t.replace("id=%s%s\n" % (MARK, PHONE_NAME), "id=neo phone\n").replace("autoconnect=false\n", "autoconnect=true\nautoconnect-priority=-50\nautoconnect-retries=0\n")


def store(path, text):
    if os.path.exists(path):
        os.remove(path)
    with os.fdopen(os.open(path, os.O_WRONLY | os.O_CREAT | os.O_EXCL, 0o600), "w") as f:
        f.write(text)
        f.flush()
        os.fsync(f.fileno())
    if run("nmcli", "connection", "load", path)[0]:
        raise No("failed")


def main(argv):
    os.umask(0o022)
    if argv[1:] == ["hotspot"]:
        return Hotspot(log=lambda t: print(t, flush=True)).loop()
    if argv[1:] in (["hotspot-setup"], ["phone-setup"]):
        path, text = (HOT_FILE, hotspot_file) if argv[1] == "hotspot-setup" else (PHONE_FILE, phone_file)
        try:
            store(path, text(sys.stdin.buffer.read(256).decode("utf-8", "replace").rstrip("\r\n")))
        except No as e:
            print("Not stored: " + str(e))
            return 1
        return 0
    if len(argv) != 2 or argv[1] not in ("check", "scan", "use", "join"):
        print(json.dumps({"ok": False, "error": "refused"}))
        return 2
    try:
        out = {"ok": True}
        if argv[1] == "scan":
            run("nmcli", "device", "wifi", "rescan", "ifname", DEV)
            time.sleep(4.0)                                    # the radio needs a moment for all channels
        elif argv[1] != "check":
            try:
                ask = json.loads(sys.stdin.buffer.read(4096).decode("utf-8"))
            except ValueError:
                raise No("refused")
            out["id"] = start(argv[1], ask)
    except No as e:
        out = {"ok": False, "error": str(e)}
    except Exception:  # noqa: BLE001  a traceback could show what was read
        out = {"ok": False, "error": "failed"}
    print(json.dumps(out), flush=True)
    return 0 if out["ok"] else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
