"""Does the simulator behave like the robot? Sends the commands recorded on the real robot to the simulated one.

For every stretch of a real dock (dock_*.csv) where the robot moved with the tag in view: put the simulated robot where
the real one was, send the same commands, read the tag the same way, compare where both end up. Many simulated robots
(world_params) per stretch: the real one should fall inside their spread, not beside it.

  python3 sim_replay.py ~/projects/office_go2/real_runs/dock_212602.csv ... [--n 40]
"""
import argparse
import csv
import math
import os
import time

os.environ.setdefault("OMP_NUM_THREADS", "1")
import cv2
import numpy as np

import dock_vision
import sim_office as so

MOVES = ("straight", "approach", "sidestep", "square", "align", "turn", "back", "move")


def view(tag):
    """Tag reading as the robot logged it on 2026-12-22 (dock.tag_view at bedc134: focal length 1100, no lens
    correction). -> (D body centre to tag, l tag line to the left, yaw to turn left, deg)"""
    h = dock_vision.TAG_SIZE_M / 2
    ob = np.array([[-h, h, 0], [h, h, 0], [h, -h, 0], [-h, -h, 0]], np.float64)
    lb, rb, rt, lt = tag["corners"]
    k = np.array([[1100., 0, 960.], [0, 1100., 540.], [0, 0, 1]])
    ok, rv, tv = cv2.solvePnP(ob, np.array([lt, rt, rb, lb], np.float64), k, None, flags=cv2.SOLVEPNP_ITERATIVE)
    nc, tv = -cv2.Rodrigues(rv)[0][:, 2], tv.ravel()
    n = np.array([nc[2], -nc[0]]) / math.hypot(nc[2], nc[0])
    p = np.array([so.CAM + tv[2], -tv[0]])
    return float(n @ p), float(-n[1] * p[0] + n[0] * p[1]), math.degrees(math.atan2(n[1], n[0]))


def num(s):
    return float(s) if s not in ("", None) else None


def stretches(path):
    """[(name, readings before, [(t, vx, vy, wz)], readings after)]"""
    rows = [dict(t=num(r["t"]), ph=r.get("phase") or "", c=tuple(num(r[k]) or 0. for k in ("sent_vx", "sent_vy", "sent_wz")),
                 p=tuple(num(r[k]) for k in ("pose_D", "pose_l", "pose_yaw")) if r["pose_D"] else None, remote=r["remote"] == "1")
            for r in csv.DictReader(open(path)) if "sent_vx" in r]
    out, i = [], 0
    while i < len(rows):
        if rows[i]["ph"] not in MOVES or not any(rows[i]["c"]) or rows[i]["remote"]:
            i += 1
            continue
        j = i
        while j + 1 < len(rows) and rows[j + 1]["ph"] == rows[i]["ph"] and rows[j + 1]["t"] - rows[j]["t"] < .6 and not rows[j + 1]["remote"]:
            j += 1
        # standing still before and after: while it steps, the swaying camera moves the reading by up to 20 cm
        a, b, k = rows[i]["t"], rows[j]["t"], j + 1
        while k < len(rows) and rows[k]["t"] < b + 3 and not any(rows[k]["c"]) and not rows[k]["remote"]:
            k += 1
        before = [r["p"] for r in rows if r["p"] and a - 1.5 < r["t"] <= a + .2 and (not any(r["c"]) or r["t"] >= a)]
        end = [r for r in rows[j + 1:k] if r["p"] and r["t"] > b + .8]
        if b - a > .8 and len(before) >= 3 and len(end) >= 3:
            out.append(("%s@%.0f" % (rows[i]["ph"], a), before, [(r["t"],) + r["c"] for r in rows if a <= r["t"] <= end[-1]["t"]], end))
        i = j + 1
    return out


def place(r, front, want):
    """Truth that gives this reading (the reading is biased by the lens, so search for it)."""
    q = np.array([want[0] - r.tag, want[1], want[2]], float)       # rough: behind the pad, line to the left, turn to make
    x, y, a = r.pad
    c, s = math.cos(a), math.sin(a)
    for _ in range(8):
        back, left, turn = q[0], q[1], math.radians(q[2])
        r.x, r.y, r.yaw_ = x - back * c + left * s, y - back * s - left * c, a - turn
        t = clean(front)
        if t is None:
            return False
        v = view(t)
        q += .8 * (np.array(want) - v)
    return bool(abs(v[0] - want[0]) < .05 and abs(v[1] - want[1]) < .03 and abs(v[2] - want[2]) < 2)


def clean(front):
    """A reading without noise."""
    p = front.r.p
    keep, rng, e = dict(p), front.r.rng, front.e
    p.update(miss=0., blur=0., px=0.)
    front.r.rng, front.e = Quiet(), np.zeros((4, 2))
    try:
        return front.tag()
    finally:
        front.r.p.update(keep)
        front.r.rng, front.e = rng, e


class Quiet:
    def random(self, *a):
        return 1.

    def normal(self, m, s, size=None):
        return np.zeros(size) if size else 0.


def simulate(seed, before, cmds, after, over=None):
    p = so.world_params(seed, "dock")
    p.update(people=0, chairs=0, near_pad=False, cam_gap=0.)
    p.update(over or {})
    clock, real = so.Clock(), time.monotonic
    time.monotonic = clock
    try:
        r = so.Office(so.Plan(), p)
        r.pos, front = "up", so.Front(r)
        r._free = lambda *a: True                                           # the real one walked there, so there was room
        front.on = True
        if not place(r, front, np.median(np.array(before), 0)):
            return None
        t0, t1, got = clock.t, cmds[0][0], []
        k = 0
        while clock.t - t0 < cmds[-1][0] - t1:
            clock.t += .1
            while k + 1 < len(cmds) and cmds[k + 1][0] - t1 <= clock.t - t0:
                k += 1
            r.move(*cmds[k][1:]) if any(cmds[k][1:]) else r.stop()
            r._update()
            t = clock.t - t0 + t1
            if t >= after[0]["t"] - .05:
                v = clean(front)
                if v:
                    got.append(view(v))
        return np.median(np.array(got), 0) if got else None
    finally:
        time.monotonic = real


def compare(paths, n, over=None, quiet=False, part=(0, 1)):
    res = []
    for f in paths:
        for name, before, cmds, after in stretches(f)[part[0]::part[1]]:
            b, a = np.median(np.array(before), 0), np.median(np.array([r["p"] for r in after]), 0)
            s = [q for q in (simulate(k, before, cmds, after, over) for k in range(n)) if q is not None]
            if len(s) < n * .5:
                continue
            s = np.array(s)
            pc = [(s[:, i] < a[i]).mean() for i in range(3)]
            res.append(dict(name=name, file=os.path.basename(f), real=a - b, sim=np.median(s, 0) - b, sd=s.std(0), pc=pc, cmd=np.abs(np.array([c[1:] for c in cmds])).max(0)))
            if not quiet:
                q = res[-1]
                print("%-14s %-13s cmd %s | closer: real %+.2f sim %+.2f ±%.2f | line: %+.2f %+.2f ±%.2f | turn: %+5.1f %+5.1f ±%.1f | place in spread %s" % (
                    q["file"][5:11], name, q["cmd"].round(2), -q["real"][0], -q["sim"][0], q["sd"][0], q["real"][1], q["sim"][1], q["sd"][1], q["real"][2], q["sim"][2], q["sd"][2],
                    " ".join("%3.0f%%" % (100 * v) for v in pc)), flush=True)
    return res


def summary(res):
    if not res:
        return print("no usable stretches")
    P = np.array([r["pc"] for r in res])
    print("%d stretches. Real result inside the middle 90%% of the simulated ones: closer %d, line %d, turn %d" % ((len(res),) + tuple(((P >= .05) & (P <= .95)).sum(0))))


if __name__ == "__main__":
    a = argparse.ArgumentParser()
    a.add_argument("files", nargs="+")
    a.add_argument("--n", type=int, default=40)
    a = a.parse_args()
    summary(compare(a.files, a.n))
