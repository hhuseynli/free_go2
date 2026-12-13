#!/usr/bin/env python3
"""
Read-only listener for the Go2 navigation and autocharge service (NEO-T-36).

The Unitree app drives mapping, navigation and autocharge by publishing plain text commands
on the DDS topic rt/uslam/client_command and reading text results on rt/uslam/server_log
(both std_msgs String_). This module only LISTENS to rt/uslam/server_log, so we can confirm
the topic, the message type and the state names on Go2 B before any code of ours commands
docking. It never sends a motion command.

What it gives the rest of the code:
    parse_line(text)    -> Event(kind, state, text) for one server_log message
    UslamTracker        latched navigation / autocharge / localization state, with
                        clear_navigation() and clear_autocharge() so a REACHED or SUCCESS
                        from a previous attempt cannot trigger the next one. The future
                        DDS backend for dock_retry.py (PR #5) can read approach_state()
                        and autocharge_state() from it.
    QUERY_COMMANDS      the only commands this module will ever publish (queries, no motion).
                        Anything else is refused by check_query().

CLI (on the Jetson, robot side network):
    # listen and log to CSV while someone docks from the Unitree app, remote in hand
    python3 uslam.py --iface eth0 --csv logs/uslam.csv
    # same, and also ask once for the autocharge status (query only, no motion)
    python3 uslam.py --iface eth0 --query-status
    # offline: replay a saved text log, no DDS, no robot
    python3 uslam.py --replay saved_server_log.txt
    # --dry-run: never touch DDS; with --replay it is the same as --replay, without it just
    # prints what would be subscribed and published
    python3 uslam.py --dry-run --query-status
"""
import argparse
import csv
import os
import re
import sys
import threading
import time

CMD_TOPIC = "rt/uslam/client_command"
LOG_TOPIC = "rt/uslam/server_log"

# Navigation states seen in the Unitree app client.
NAV_STATES = ("WAITING", "TRACKING", "REACHED", "NO_PATH", "TIMEOUT", "GOAL_OCCUPIED",
              "GOAL_CHANGED", "GOAL_CANCELLED", "FAILURE", "TIMEOUT_POINTCLOUD", "ABNORMAL")
# Autocharge states seen in the Unitree app client.
AC_STATES = ("GO_TO_CHARGE_BOARD", "CONNECTING", "TIMEOUT_DETECT", "TIMEOUT_CONNECT_POWER",
             "EXIT", "SUCCESS", "FAILURE")

# The only commands this module may publish. Queries only: none of them moves the robot.
QUERY_COMMANDS = ("autocharge/get_status",)

_TRANSITION = re.compile(r"\b(navigation|autocharge)/state_transition/([A-Za-z_]+)")
_LOC_OK = re.compile(r"\[Localization\].*initiali[sz]ation succeed", re.IGNORECASE)
_LOC_FAIL = re.compile(r"\[Localization\].*(fail|lost)", re.IGNORECASE)


class Event:
    __slots__ = ("kind", "state", "text")

    def __init__(self, kind, state, text):
        self.kind = kind      # "navigation", "autocharge", "localization" or "other"
        self.state = state    # upper case state name, or None for "other"
        self.text = text

    def __repr__(self):
        return f"Event({self.kind!r}, {self.state!r})"

    def known(self):
        if self.kind == "navigation":
            return self.state in NAV_STATES
        if self.kind == "autocharge":
            return self.state in AC_STATES
        return True


def parse_line(text):
    """Parse one server_log message. Never raises."""
    text = (text or "").strip()
    m = _TRANSITION.search(text)
    if m:
        return Event(m.group(1), m.group(2).upper(), text)
    if _LOC_OK.search(text):
        return Event("localization", "OK", text)
    if _LOC_FAIL.search(text):
        return Event("localization", "FAILED", text)
    return Event("other", None, text)


def check_query(cmd):
    """Return cmd if it is an allowed query, else raise ValueError. Motion commands are refused."""
    if cmd not in QUERY_COMMANDS:
        raise ValueError(f"refused: '{cmd}' is not a read-only query (allowed: {', '.join(QUERY_COMMANDS)})")
    return cmd


class UslamTracker:
    """Latched state from server_log. Thread safe: feed() is called from the DDS thread."""

    def __init__(self, clock=time.time, keep=200):
        self.clock = clock
        self.keep = keep
        self.lock = threading.Lock()
        self.nav_state = None
        self.nav_t = 0.0
        self.ac_state = None
        self.ac_t = 0.0
        self.localized = None      # None unknown, True ok, False failed
        self.last_t = 0.0
        self.history = []          # [(t, Event)]
        self.unknown_states = set()

    def feed(self, text):
        ev = parse_line(text)
        now = self.clock()
        with self.lock:
            self.last_t = now
            if ev.kind == "navigation":
                self.nav_state, self.nav_t = ev.state, now
            elif ev.kind == "autocharge":
                self.ac_state, self.ac_t = ev.state, now
            elif ev.kind == "localization":
                self.localized = ev.state == "OK"
            if not ev.known():
                self.unknown_states.add(f"{ev.kind}/{ev.state}")
            self.history.append((now, ev))
            del self.history[:-self.keep]
        return ev

    # Clear before each new attempt; server_log is event based and states stay latched.
    def clear_navigation(self):
        with self.lock:
            self.nav_state, self.nav_t = None, 0.0

    def clear_autocharge(self):
        with self.lock:
            self.ac_state, self.ac_t = None, 0.0

    def approach_state(self):
        with self.lock:
            return self.nav_state or "WAITING"

    def autocharge_state(self):
        with self.lock:
            return self.ac_state or "WAITING"

    def silent_for(self):
        """Seconds since the last server_log message (large if none yet)."""
        with self.lock:
            return self.clock() - self.last_t if self.last_t else 1e9

    def summary(self):
        with self.lock:
            counts = {}
            for _, ev in self.history:
                if ev.state:
                    k = f"{ev.kind}/{ev.state}"
                    counts[k] = counts.get(k, 0) + 1
            return {"navigation": self.nav_state, "autocharge": self.ac_state,
                    "localized": self.localized, "messages": len(self.history),
                    "counts": counts, "unknown_states": sorted(self.unknown_states)}


class CsvLog:
    FIELDS = ["time", "kind", "state", "text"]

    def __init__(self, path):
        self.path = path
        d = os.path.dirname(path)
        if d:
            os.makedirs(d, exist_ok=True)
        new = not os.path.exists(path) or os.path.getsize(path) == 0
        self.f = open(path, "a", newline="", encoding="utf-8")
        self.w = csv.writer(self.f)
        if new:
            self.w.writerow(self.FIELDS)
            self.f.flush()
        self.lock = threading.Lock()

    def write(self, t, ev):
        with self.lock:
            self.w.writerow([time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(t)) + f".{int(t * 1000) % 1000:03d}",
                             ev.kind, ev.state or "", ev.text])
            self.f.flush()

    def close(self):
        self.f.close()


def replay(lines, tracker, out=print, csv_log=None):
    for line in lines:
        line = line.rstrip("\n")
        if not line.strip():
            continue
        ev = tracker.feed(line)
        if csv_log:
            csv_log.write(tracker.last_t, ev)
        if ev.kind != "other":
            out(f"[uslam] {ev.kind}: {ev.state}")
    return tracker.summary()


def _dds_listen(args, tracker, csv_log):
    """Real DDS. Imported lazily so tests and --replay work without unitree_sdk2py."""
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelPublisher, ChannelSubscriber
    from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_

    ChannelFactoryInitialize(0, args.iface)

    def on_msg(m):
        ev = tracker.feed(m.data)
        if csv_log:
            csv_log.write(tracker.last_t, ev)
        tag = f"{ev.kind}: {ev.state}" if ev.kind != "other" else ev.text[:120]
        print(f"[uslam] {tag}", flush=True)

    sub = ChannelSubscriber(LOG_TOPIC, String_)
    sub.Init(on_msg, 10)
    print(f"[uslam] listening on {LOG_TOPIC} via {args.iface} (Ctrl+C to stop)", flush=True)

    if args.query_status:
        pub = ChannelPublisher(CMD_TOPIC, String_)
        pub.Init()
        time.sleep(1.0)   # let discovery finish before the one query
        cmd = check_query("autocharge/get_status")
        pub.Write(String_(data=cmd))
        print(f"[uslam] sent query '{cmd}' on {CMD_TOPIC}", flush=True)

    t0 = time.time()
    try:
        while args.seconds <= 0 or time.time() - t0 < args.seconds:
            time.sleep(0.5)
    except KeyboardInterrupt:
        pass
    return sub


def main(argv=None):
    ap = argparse.ArgumentParser(description="Read-only Go2 uslam server_log listener (no motion)")
    ap.add_argument("--iface", default="eth0", help="network interface facing the robot")
    ap.add_argument("--csv", default="", help="append every message to this CSV file")
    ap.add_argument("--seconds", type=float, default=0, help="stop after N seconds (0 = until Ctrl+C)")
    ap.add_argument("--query-status", action="store_true",
                    help="publish 'autocharge/get_status' once (query only, no motion)")
    ap.add_argument("--replay", default="", help="offline: parse a saved text log, one message per line")
    ap.add_argument("--dry-run", action="store_true", help="never open DDS")
    args = ap.parse_args(argv)

    tracker = UslamTracker()
    csv_log = CsvLog(args.csv) if args.csv else None
    try:
        if args.replay:
            with open(args.replay, encoding="utf-8") as f:
                summ = replay(f, tracker, csv_log=csv_log)
        elif args.dry_run:
            print(f"[uslam] dry run: would subscribe to {LOG_TOPIC} on {args.iface}")
            if args.query_status:
                print(f"[uslam] dry run: would publish '{check_query('autocharge/get_status')}' on {CMD_TOPIC}")
            return 0
        else:
            _dds_listen(args, tracker, csv_log)
            summ = tracker.summary()
    finally:
        if csv_log:
            csv_log.close()
    print("[uslam] summary:", summ)
    return 0


if __name__ == "__main__":
    sys.exit(main())
