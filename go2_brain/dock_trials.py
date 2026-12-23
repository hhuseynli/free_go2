"""Docking trial log for the NEO-T-36 10-test protocol (no robot motion).

Records one row per docking trial in a CSV file and prints a summary
against the target (9 of 10 trials charging within 90 s, max 3 attempts).

This tool never talks to the robot. The operator (or later the dock retry
state machine) fills in the result of each trial.

Examples:
    python3 dock_trials.py add --start "2m straight" --attempts 1 --seconds 42 --result charging
    python3 dock_trials.py add --start "2m +30deg" --attempts 3 --result failed --reason TIMEOUT_DETECT
    python3 dock_trials.py summary
    python3 dock_trials.py plan
"""
import argparse
import csv
import os
import sys
import time
from dataclasses import dataclass, asdict, field

HERE = os.path.dirname(os.path.abspath(__file__))
DEFAULT_CSV = os.path.join(HERE, "logs", "dock_trials.csv")

TARGET_SUCCESSES = 9
TARGET_TRIALS = 10
MAX_SECONDS = 90.0
MAX_ATTEMPTS = 3
RESULTS = ("charging", "failed", "aborted")

# Start positions from the Dec 9 research protocol, repeated to reach 10.
PLAN = [
    "1m straight",
    "2m straight",
    "3m straight",
    "2m +30deg",
    "2m -30deg",
    "2m straight, person walking past",
    "2m straight, dim light",
    "1m straight",
    "2m +30deg",
    "2m -30deg",
]

FIELDS = ["trial", "time", "start", "attempts", "seconds", "result", "reason", "dry_run", "note"]


@dataclass
class Trial:
    trial: int
    start: str
    attempts: int
    result: str
    seconds: float = None
    reason: str = ""
    dry_run: bool = False
    note: str = ""
    time: str = field(default_factory=lambda: time.strftime("%Y-%m-%d %H:%M:%S"))

    def success(self):
        """A trial counts only if live, charging, within 90 s and 3 attempts."""
        return (
            self.result == "charging"
            and not self.dry_run
            and self.seconds is not None
            and self.seconds <= MAX_SECONDS
            and 1 <= self.attempts <= MAX_ATTEMPTS
        )


def validate(t):
    if t.result not in RESULTS:
        raise ValueError("result must be one of %s" % ", ".join(RESULTS))
    if t.attempts < 0:
        raise ValueError("attempts must be 0 or more")
    if t.attempts > MAX_ATTEMPTS:
        raise ValueError("attempts above %d break the protocol" % MAX_ATTEMPTS)
    if t.result == "charging" and t.seconds is None:
        raise ValueError("a charging trial needs --seconds (time to charging confirmed)")
    if t.result != "charging" and not t.reason:
        raise ValueError("a failed or aborted trial needs --reason")
    if t.seconds is not None and t.seconds < 0:
        raise ValueError("seconds must be 0 or more")


def load(path):
    if not os.path.exists(path):
        return []
    out = []
    with open(path, newline="") as f:
        for row in csv.DictReader(f):
            out.append(Trial(
                trial=int(row["trial"]),
                start=row["start"],
                attempts=int(row["attempts"]),
                result=row["result"],
                seconds=float(row["seconds"]) if row["seconds"] else None,
                reason=row.get("reason", ""),
                dry_run=row.get("dry_run", "") in ("1", "True", "true"),
                note=row.get("note", ""),
                time=row.get("time", ""),
            ))
    return out


def append(path, trial):
    validate(trial)
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    new = not os.path.exists(path)
    with open(path, "a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=FIELDS)
        if new:
            w.writeheader()
        row = asdict(trial)
        row["dry_run"] = "1" if trial.dry_run else "0"
        row["seconds"] = "" if trial.seconds is None else "%.1f" % trial.seconds
        w.writerow({k: row[k] for k in FIELDS})


def next_trial_number(trials):
    return max((t.trial for t in trials), default=0) + 1


def summarize(trials):
    live = [t for t in trials if not t.dry_run]
    ok = [t for t in live if t.success()]
    reasons = {}
    for t in live:
        if not t.success():
            key = t.reason or ("slow (>%ds)" % MAX_SECONDS if t.result == "charging" else t.result)
            reasons[key] = reasons.get(key, 0) + 1
    secs = sorted(t.seconds for t in ok)
    median = None
    if secs:
        m = len(secs) // 2
        median = secs[m] if len(secs) % 2 else (secs[m - 1] + secs[m]) / 2
    last10 = live[-TARGET_TRIALS:]
    last10_ok = sum(1 for t in last10 if t.success())
    return {
        "live_trials": len(live),
        "dry_run_trials": len(trials) - len(live),
        "successes": len(ok),
        "median_seconds": median,
        "failure_reasons": reasons,
        "last10_trials": len(last10),
        "last10_successes": last10_ok,
        "target_met": len(last10) >= TARGET_TRIALS and last10_ok >= TARGET_SUCCESSES,
    }


def format_summary(s):
    lines = [
        "Live trials: %d (dry-run rows ignored: %d)" % (s["live_trials"], s["dry_run_trials"]),
        "Successes: %d" % s["successes"],
        "Last %d live: %d/%d, target %d/%d: %s" % (
            TARGET_TRIALS, s["last10_successes"], s["last10_trials"],
            TARGET_SUCCESSES, TARGET_TRIALS, "MET" if s["target_met"] else "not met"),
    ]
    if s["median_seconds"] is not None:
        lines.append("Median time to charging: %.1f s" % s["median_seconds"])
    for reason, n in sorted(s["failure_reasons"].items(), key=lambda kv: -kv[1]):
        lines.append("  failure %s: %d" % (reason, n))
    return "\n".join(lines)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--csv", default=DEFAULT_CSV)
    sub = ap.add_subparsers(dest="cmd", required=True)
    a = sub.add_parser("add", help="record one trial")
    a.add_argument("--start", help="start position; default is the next one in the plan")
    a.add_argument("--attempts", type=int, required=True)
    a.add_argument("--seconds", type=float, help="seconds from start to charging confirmed")
    a.add_argument("--result", choices=RESULTS, required=True)
    a.add_argument("--reason", default="", help="for failures, e.g. TIMEOUT_DETECT")
    a.add_argument("--dry-run", action="store_true", help="dry-run row, not counted toward the target")
    a.add_argument("--note", default="")
    sub.add_parser("summary", help="print progress against the 9/10 target")
    sub.add_parser("plan", help="print the 10 start positions and which are done")
    args = ap.parse_args(argv)

    trials = load(args.csv)
    if args.cmd == "add":
        n = next_trial_number(trials)
        live_done = sum(1 for t in trials if not t.dry_run)
        start = args.start or PLAN[live_done % len(PLAN)]
        t = Trial(trial=n, start=start, attempts=args.attempts, result=args.result,
                  seconds=args.seconds, reason=args.reason, dry_run=args.dry_run, note=args.note)
        try:
            append(args.csv, t)
        except ValueError as e:
            print("error: %s" % e, file=sys.stderr)
            return 2
        print("trial %d saved (%s): %s" % (n, start, "success" if t.success() else "not counted"))
        print(format_summary(summarize(load(args.csv))))
    elif args.cmd == "summary":
        print(format_summary(summarize(trials)))
    elif args.cmd == "plan":
        live = [t for t in trials if not t.dry_run]
        for i, start in enumerate(PLAN):
            mark = "x" if i < len(live) else " "
            print("[%s] %2d. %s" % (mark, i + 1, start))
    return 0


if __name__ == "__main__":
    sys.exit(main())
