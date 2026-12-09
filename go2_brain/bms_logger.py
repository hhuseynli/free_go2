#!/usr/bin/env python3
"""
Battery (BMS) logger for the charging calibration test. Read-only: subscribes to rt/lf/lowstate
and writes a CSV. It never sends a motion command.

Example (on the Jetson, app.py stopped or running, either is fine):
    python3 bms_logger.py --iface eth0 --label on_dock --seconds 120
    python3 bms_logger.py --iface eth0 --label off_dock --seconds 120
Then compare current_ma and status between the two files to learn the charging sign.
"""
import argparse
import csv
import os
import time


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--iface", default="eth0")
    ap.add_argument("--label", default="run", help="written in every row, e.g. on_dock / off_dock")
    ap.add_argument("--seconds", type=float, default=120)
    ap.add_argument("--period", type=float, default=0.5)
    ap.add_argument("--out", default=None, help="CSV path (default logs/bms_<label>_<time>.csv)")
    args = ap.parse_args()

    from robot_io import RobotIO  # imported here so --help works without the SDK
    robot = RobotIO(args.iface)

    out = args.out or os.path.join("logs", f"bms_{args.label}_{time.strftime('%Y%m%d_%H%M%S')}.csv")
    os.makedirs(os.path.dirname(out) or ".", exist_ok=True)
    fields = ["t", "label", "soc", "current_ma", "status", "power_v", "power_a"]
    t_end = time.time() + args.seconds
    n = 0
    with open(out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=fields)
        w.writeheader()
        while time.time() < t_end:
            sample, t = robot.bms_sample()
            if sample is not None and time.time() - t < 2.0:
                w.writerow({"t": round(t, 2), "label": args.label, **sample})
                n += 1
                if n % 10 == 1:
                    print(sample, flush=True)
            time.sleep(args.period)
    print(f"wrote {n} rows to {out}")


if __name__ == "__main__":
    main()
