#!/usr/bin/env python3
"""One password for Neo's app. Whoever is in the same Wi-Fi could else see his cameras and drive him.

Until somebody chose the password (the first phone that opens the app) nothing works but STOP. STOP never needs a login.
Kept in login.json, readable by Neo's user only: the password as a slow hash, and hashes of the phones' keys. Never in git, never in a log.

Forgotten:  python3 login.py reset     (on Neo; then choose a new one in the app)
"""
import base64
import hashlib
import hmac
import json
import os
import secrets
import sys
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
FILE = os.path.join(HERE, "login.json")
COOKIE = "neo_login"
KEEP_S = 180 * 86400            # a phone stays logged in this long
PHONES = 40                     # so many at once, the oldest goes first
FAR = "internet "               # before the address of somebody who came through the tunnel
LEAST, MOST = 8, 128            # letters in a password
TRIES, ALL_TRIES, WAIT_S = 5, 30, 60.0      # wrong ones in WAIT_S: from one address / from all of them


def _hash(password, salt):
    return hashlib.pbkdf2_hmac("sha256", password.encode("utf-8"), salt, 200_000)


def _key(token):
    return hashlib.sha256(token.encode("utf-8", "replace")).hexdigest()


class Login:
    def __init__(self, path=FILE, log=print, clock=time.time):
        self.path, self.log, self.clock = path, log, clock
        self.lock, self.slow = threading.Lock(), threading.Lock()
        self.wrong = []                     # [(time, address)]
        self.d, self.broken = {}, False
        try:
            with open(path) as f:
                self.d = json.load(f)
            base64.b64decode(self.d["salt"]), base64.b64decode(self.d["hash"]), dict(self.d["phones"])
        except FileNotFoundError:
            self.d = {}
        except (OSError, ValueError, KeyError, TypeError):      # not "no password yet": then anybody could choose one
            self.d, self.broken = {}, True
            log("Login: login.json cannot be read. Nobody can log in until: python3 login.py reset")

    def is_set(self):
        return bool(self.d) or self.broken

    def _save(self, d):
        tmp = self.path + ".new"
        with os.fdopen(os.open(tmp, os.O_WRONLY | os.O_CREAT | os.O_TRUNC, 0o600), "w") as f:
            json.dump(d, f)
            f.flush()
            os.fsync(f.fileno())
        os.replace(tmp, self.path)
        self.d = d

    def inside(self, cookie):
        """cookie: the Cookie line of the request. Does it belong to a phone that logged in?"""
        for part in (cookie or "").split(";"):
            name, _, token = part.strip().partition("=")
            if name == COOKIE and token:
                t = self.d.get("phones", {}).get(_key(token))
                if t is not None and 0 <= self.clock() - t + 86400 < KEEP_S + 86400:       # a day of a wrong clock does not matter
                    return True
        return False

    def _phone(self, d):
        token = secrets.token_urlsafe(32)
        phones = sorted(d["phones"].items(), key=lambda p: p[1])[-(PHONES - 1):]
        d["phones"] = dict(phones, **{_key(token): self.clock()})
        return token

    def _right(self, password, who):
        """-> None when it is right, else what to tell. Slow on purpose, one at a time."""
        with self.slow:
            now = self.clock()
            self.wrong = [w for w in self.wrong if 0 <= now - w[0] < WAIT_S]
            mine = [w for w in self.wrong if w[1].startswith(FAR) == who.startswith(FAR)]      # strangers on the internet do not lock out his own Wi-Fi
            if len(mine) >= ALL_TRIES or sum(w[1] == who for w in mine) >= TRIES:
                return "Too many wrong passwords. Wait a minute"
            if hmac.compare_digest(_hash(password, base64.b64decode(self.d["salt"])), base64.b64decode(self.d["hash"])):
                return None
            self.wrong.append((now, who))
        self.log("Login: wrong password from %s" % who)
        return "That password is not right"

    def _new(self, password):
        salt = secrets.token_bytes(16)
        d = {"salt": base64.b64encode(salt).decode(), "hash": base64.b64encode(_hash(password, salt)).decode(), "phones": {}}
        token = self._phone(d)
        self._save(d)
        return token

    def ask(self, body, who, cookie=None, far=False):
        """POST /api/login. {"password"}: log in, or choose it when there is none. {"password", "new"}: change it, all other phones are out.
        {"out": true}: this phone logs out. far: over the internet. -> (answer, new key of this phone / "" to forget it / None)"""
        def no(text):
            return {"ok": False, "error": text}, None
        if body.get("out"):
            with self.lock:
                if self.inside(cookie):
                    mine = {_key(p.strip().partition("=")[2]) for p in cookie.split(";")}
                    self._save(dict(self.d, phones={k: t for k, t in self.d["phones"].items() if k not in mine}))
            return {"ok": True}, ""
        if self.broken:
            return no("The password file on Neo is damaged. Run on Neo: python3 login.py reset")
        password, new = body.get("password"), body.get("new")
        if not isinstance(password, str) or new is not None and not isinstance(new, str) or len(password) > MOST:
            return no("Type the password")
        try:
            password.encode("utf-8"), (new or "").encode("utf-8")
        except UnicodeEncodeError:              # half a sign
            return no("Type the password")
        if far and not self.is_set():           # else the first stranger who finds the address owns him
            return no("Choose the password in his own Wi-Fi first")
        fresh = password if not self.is_set() else new
        if fresh is not None and not LEAST <= len(fresh) <= MOST:
            return no("Take at least %d letters or numbers" % LEAST)
        try:
            with self.lock:
                if not self.is_set():
                    token = self._new(password)
                    self.log("Login: the password was chosen")
                    return {"ok": True}, token
            why = self._right(password, who)
            if why:
                return no(why)
            with self.lock:
                if new is not None:
                    token = self._new(new)
                    self.log("Login: the password was changed, all other phones are logged out")
                else:
                    d = dict(self.d, phones=dict(self.d["phones"]))
                    token = self._phone(d)
                    self._save(d)
            return {"ok": True}, token
        except OSError as e:
            self.log("Login: cannot be stored: {}".format(e))
            return no("Neo could not store it. Is his disk full?")


def cookie(token, secure=False):
    return "%s=%s; Path=/; HttpOnly; SameSite=Lax; Max-Age=%d%s" % (COOKIE, token, KEEP_S if token else 0, "; Secure" if secure else "")


if __name__ == "__main__":
    if sys.argv[1:] != ["reset"]:
        sys.exit("python3 login.py reset      forgets the password and all phones. Restart Neo's program, then choose a new one in the app")
    if os.path.exists(FILE):
        os.remove(FILE)
    print("Forgotten. Restart Neo's program (./run_showroom.sh) and open the app at once to choose a new password.")
