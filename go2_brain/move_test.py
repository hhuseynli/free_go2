#!/usr/bin/env python3
"""Finds the slowest speeds this Go2 really moves at. MOVES THE ROBOT: stand it ~1.2 m from the dock tag, facing
it, nothing around it, remote in hand. Drives through wander.py's joystick endpoint (obstacle guard and remote
override stay active) and measures with the dock tag. Each pulse is followed by the opposite one.
Usage (on the robot): python3 move_test.py [--secs 1.0]"""
import argparse, json, time, urllib.request

URL = "http://localhost:8080"


def call(path, body=None):
    data = None if body is None else json.dumps(body).encode()
    req = urllib.request.Request(URL + path, data, {"Content-Type": "application/json"})
    return json.load(urllib.request.urlopen(req, timeout=3))


def look():
    """(distance m, bearing deg) of the tag once the robot stands still."""
    time.sleep(1.8)
    for _ in range(15):
        s = call("/api/status")["status"]
        if s["remote"]:
            raise SystemExit("remote touched - test stopped")
        p = (s.get("dock") or {}).get("plan") or {}
        if p.get("ok"):
            return p["dist"], p["e_b"]
        time.sleep(0.2)
    raise SystemExit("tag not visible - test stopped")


def pulse(vx, wz, secs, man):
    joy = {"vx": vx / man, "vy": 0.0, "wz": wz / (0.8 + man)}      # wander.py multiplies these back
    t0 = time.time()
    while time.time() - t0 < secs:
        if call("/api/joy", joy)["status"]["remote"]:
            break
        time.sleep(0.05)
    call("/api/joy", {"vx": 0.0, "vy": 0.0, "wz": 0.0})


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--secs", type=float, default=1.0)
    a = ap.parse_args()
    s = call("/api/status")["status"]
    if s["dry_run"] or s["auto"] or ((s["dock"].get("run") or {}).get("active")):
        raise SystemExit("needs a real run, with wandering and docking off")
    man = s["manual_speed"]
    call("/api/dock_shadow", {"on": True})
    try:
        d, b = look()
        print("start: tag %.2f m, %+.1f deg" % (d, b))
        if d < 0.8:
            raise SystemExit("too close: start about 1.2 m from the tag")
        for vx, wz in [(v, 0.0) for v in (0.10, 0.14, 0.18, 0.22, 0.25)] + [(0.0, w) for w in (0.2, 0.3, 0.4, 0.5, 0.6)]:
            for sign in (1, -1):
                pulse(sign * vx, sign * wz, a.secs, man)
                d2, b2 = look()
                print("vx %+.2f wz %+.2f for %.1f s -> %+5.1f cm, %+5.1f deg" % (sign * vx, sign * wz, a.secs, (d - d2) * 100, b - b2), flush=True)
                d, b = d2, b2
    finally:
        call("/api/joy", {"vx": 0.0, "vy": 0.0, "wz": 0.0})
        call("/api/dock_shadow", {"on": False})
