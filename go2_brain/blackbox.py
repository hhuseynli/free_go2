"""Black box: what the robot saw, believed and was told, 10 times a second. Read-only, writes in its own thread.
One gzip file of JSON lines per start, the newest KEEP files stay (about 5 MB an hour each)."""
import gzip
import json
import os
import queue
import threading
import time


def r(v, n=3):
    return None if v is None else [round(float(q), n) for q in v]


def unused(path):
    """This name, or with _2, _3... when a file has it. After a power cut the clock can start in the past, and then names made from the time come again."""
    head, name = os.path.split(path)
    base, dot, ext = name.partition(".")
    n = 1
    while os.path.exists(path):
        n += 1
        path = os.path.join(head, "%s_%d%s%s" % (base, n, dot, ext))
    return path


class BlackBox:
    KEEP = 40

    def __init__(self, folder, clock=time.time):
        self.clock, self.q, self.lost = clock, queue.Queue(600), 0
        os.makedirs(folder, exist_ok=True)
        old = sorted(f for f in os.listdir(folder) if f.startswith("run_") and f.endswith(".jsonl.gz"))
        for f in old[:max(0, len(old) - self.KEEP + 1)]:
            os.remove(os.path.join(folder, f))
        self.path = unused(os.path.join(folder, time.strftime("run_%Y%m%d_%H%M%S.jsonl.gz")))
        threading.Thread(target=self._write, daemon=True).start()

    def put(self, d):
        try:
            self.q.put_nowait(dict(d, t=round(self.clock(), 2)))
        except queue.Full:                       # a slow disk must never hold up the robot
            self.lost += 1

    def _write(self):
        try:
            with gzip.open(self.path, "at", compresslevel=4) as f:
                n = 0
                while True:
                    f.write(json.dumps(self.q.get()) + "\n")
                    n += 1
                    if n % 100 == 0:
                        f.flush()
        except (OSError, TypeError, ValueError) as e:
            print("black box stopped:", e, flush=True)


def frame(ctl, raw, pose, cmd, state, charging, remote):
    """One line. raw: the robot's own odometry, pose: on the map."""
    rb, dr, h, m = ctl.robot, ctl.dockrun, ctl.home, ctl.measure
    st, v, s = rb.state, rb.velocity(), ctl.dock_sens
    d = dict(state=state, cmd=r(cmd), raw=r(raw and raw[:3]), map=r(pose and pose[:3]), vel=r(v),
             high=None if st is None else round(float(st.body_height), 3), soc=rb.battery, charging=charging, remote=bool(remote))
    d["fix"] = r(ctl.lock_map.fix, 4)                    # drift taken out of the odometry so far
    t = ctl.robot.temps() if hasattr(ctl.robot, "temps") else None
    if isinstance(t, list):
        d["temp"] = t                                    # leg motors, order as in heat.NAMES
    f = rb.faults() if hasattr(rb, "faults") else None
    if isinstance(f, tuple) and (any(f[0] or ()) or f[1] or f[2] and f[2][0]):
        d["faults"] = f
    sport = getattr(st, "error_code", None)
    if isinstance(sport, int):
        d["sport"] = sport                               # looks like a state, not an error: always 100 so far
    snap = getattr(ctl, "people_now", None)
    if snap:
        d["people"] = snap                               # who he sees: [direction, distance, "greet" or "not" (a robot, or not clear yet)]. No pictures, no names
    disp = ctl.disp.status() if getattr(ctl, "disp", None) is not None else None
    if isinstance(disp, dict):
        d["disp"] = [disp.get("online"), disp.get("phase"), (disp.get("device") or {}).get("uptime_s")]
    trick = getattr(ctl, "trick", None)
    if trick is not None and trick.active() and st is not None:
        d["trick"] = [trick.name, trick.phase, r(getattr(getattr(st, "imu_state", None), "rpy", None))]
    gait = getattr(getattr(ctl, "gait", None), "now", None)
    if gait is not None:
        d["gait"] = gait
    if ctl.trust.fit is not None:
        d["fit"] = round(ctl.trust.fit, 2)
    if dr is not None:
        d["dock"] = dr.phase
    if h is not None:
        d["home"] = h.phase
    if m is not None and m.active():
        d["measure"] = m.name()
    if s is not None:
        tags, err = s.latest()
        if tags and tags[-1].get("corners") is not None:
            d["tag"] = [r(c, 1) for c in tags[-1]["corners"]]
        elif err:
            d["cam"] = err
    return d
