#!/usr/bin/env python3
"""
Scheduled office announcements for Go2 Brain (NEO-T-37). Audio only: nothing here moves the robot.

Schedule file (JSON list), for example announcements.example.json:
  [{"time": "13:00", "days": "mon-fri", "text": "Lunch time", "file": "audio/lunch.mp3"},
   {"time": "17:45", "days": "daily",   "text": "Office closes in 15 minutes"}]

  time  local HH:MM
  days  "daily", "mon-fri", "sat,sun", "mon,wed,fri" (default daily)
  file  audio file played with the player command (relative paths are relative to the schedule file)
  text  shown in the log; spoken with --announce-tts-cmd when there is no file

Rules:
  - An announcement plays only when the robot is idle (app decides: MANUAL and not moving).
  - If the robot is busy at the scheduled time it waits up to the grace window (default 10 min),
    then it is skipped and logged as missed.
  - An optional "blocked" check (for example quiet hours from PR #2) skips it the same way.
  - Each entry plays at most once per day.

Players (no shell, arguments are passed as a list):
  log                    - default, only writes to the log
  "mpg123 -q {file}"     - any command; {file} and {text} are replaced
"""
import datetime as dt
import json
import os
import shlex
import subprocess
import threading

DAYS = ["mon", "tue", "wed", "thu", "fri", "sat", "sun"]


def parse_days(spec):
    spec = (spec or "daily").strip().lower()
    if spec in ("daily", "all", "*"):
        return set(range(7))
    out = set()
    for part in spec.split(","):
        part = part.strip()
        if "-" in part:
            a, b = (p.strip()[:3] for p in part.split("-", 1))
            i, j = DAYS.index(a), DAYS.index(b)
            k = i
            while True:
                out.add(k)
                if k == j:
                    break
                k = (k + 1) % 7
        elif part:
            out.add(DAYS.index(part[:3]))
    return out


def parse_hhmm(s):
    h, m = s.strip().split(":")
    h, m = int(h), int(m)
    if not (0 <= h < 24 and 0 <= m < 60):
        raise ValueError(f"bad time: {s}")
    return dt.time(h, m)


class Entry:
    def __init__(self, time, days="daily", text="", file=None, base_dir=""):
        self.time = parse_hhmm(time)
        self.days = parse_days(days)
        self.text = text or ""
        self.file = os.path.join(base_dir, file) if file and not os.path.isabs(file) else file
        if not self.text and not self.file:
            raise ValueError("entry needs text or file")

    def label(self):
        return f"{self.time.strftime('%H:%M')} {self.text or os.path.basename(self.file)}"


def load_schedule(path):
    with open(path, encoding="utf-8") as f:
        items = json.load(f)
    base = os.path.dirname(os.path.abspath(path))
    return [Entry(base_dir=base, **it) for it in items]


class LogPlayer:
    name = "log"

    def __init__(self, log=print):
        self.log = log

    def play(self, entry):
        self.log(f"[announce] {entry.label()}")
        return True


class CommandPlayer:
    """Runs an audio command without a shell. Non-blocking; a new announcement waits for the last one."""
    name = "command"

    def __init__(self, file_cmd, tts_cmd=None, log=print, popen=subprocess.Popen):
        self.file_cmd = shlex.split(file_cmd) if file_cmd else None
        self.tts_cmd = shlex.split(tts_cmd) if tts_cmd else None
        self.log = log
        self.popen = popen
        self.proc = None

    def busy(self):
        return self.proc is not None and self.proc.poll() is None

    def _argv(self, tmpl, entry):
        return [a.replace("{file}", entry.file or "").replace("{text}", entry.text) for a in tmpl]

    def play(self, entry):
        if self.busy():
            return False
        if entry.file and self.file_cmd:
            if not os.path.exists(entry.file):
                self.log(f"[announce] file missing: {entry.file}")
                return True   # counts as handled, do not retry every loop
            argv = self._argv(self.file_cmd, entry)
        elif entry.text and self.tts_cmd:
            argv = self._argv(self.tts_cmd, entry)
        else:
            self.log(f"[announce] no player for: {entry.label()}")
            return True
        try:
            self.proc = self.popen(argv, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            self.log(f"[announce] playing {entry.label()}")
        except OSError as e:
            self.log(f"[announce] player failed: {e}")
        return True


class Announcer:
    def __init__(self, entries, player, grace_min=10.0, log=print):
        self.entries = list(entries)
        self.player = player
        self.grace = dt.timedelta(minutes=grace_min)
        self.log = log
        self.done = {}          # index -> date handled (played or missed)
        self.last = ""
        self.lock = threading.Lock()

    def _due_at(self, e, day):
        return dt.datetime.combine(day, e.time)

    def tick(self, now, idle, blocked=None):
        """Call every loop with local naive datetime. idle: bool. blocked: optional reason string."""
        played = []
        for i, e in enumerate(self.entries):
            today = now.date()
            if now.weekday() not in e.days or self.done.get(i) == today:
                continue
            due = self._due_at(e, today)
            if now < due:
                continue
            if now - due > self.grace:
                self.done[i] = today
                why = blocked or ("robot busy" if not idle else "late start")
                self._note(f"missed {e.label()} ({why})")
                continue
            if blocked or not idle:
                continue        # wait inside the grace window
            if self.player.play(e):
                self.done[i] = today
                self._note(f"played {e.label()}")
                played.append(e)
        return played

    def play_now(self, i):
        e = self.entries[i]
        ok = self.player.play(e)
        if ok:
            self._note(f"played {e.label()} (manual)")
        return ok

    def _note(self, msg):
        with self.lock:
            self.last = msg
        self.log(f"Announcement: {msg}")

    def next_entry(self, now):
        best = None
        for d in range(8):
            day = now.date() + dt.timedelta(days=d)
            for i, e in enumerate(self.entries):
                if day.weekday() not in e.days:
                    continue
                t = self._due_at(e, day)
                if t < now or (d == 0 and self.done.get(i) == day):
                    continue
                if best is None or t < best[0]:
                    best = (t, e)
            if best:
                break
        return best

    def status(self, now):
        nxt = self.next_entry(now)
        with self.lock:
            last = self.last
        return {"count": len(self.entries), "player": self.player.name, "last": last,
                "next": (nxt[0].strftime("%a %H:%M") + " " + (nxt[1].text or os.path.basename(nxt[1].file or "")))
                if nxt else None}
