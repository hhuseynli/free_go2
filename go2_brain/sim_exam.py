"""The permanent check: run it before any change goes on the robot.

  python3 sim_exam.py            about 10 minutes: unit tests, all known failures, fresh random runs of every kind
  python3 sim_exam.py --quick    about 3 minutes, a third of the runs
  python3 sim_exam.py --add 123 nasty "what happened"     a failure seen on the robot, made into a simulated case

Fresh seeds every time (never the ones used while fixing things): sim_cases.json remembers how far they are used up.
A run that fails is added to the known failures by itself and is run every time from then on. Exit code 0 = passed.
"""
import argparse
import json
import os
import subprocess
import sys
import time

os.environ.setdefault("OMP_NUM_THREADS", "1")
HERE = os.path.dirname(os.path.abspath(__file__))
CASES, HISTORY = os.path.join(HERE, "sim_cases.json"), os.path.join(HERE, "logs", "exam.jsonl")
# kind: (runs, at least this share must end up charging)
PLAN = {"mission": (100, .98), "dock": (60, .98), "nasty": (80, .93), "restart": (30, .97), "restart_wrong": (20, .90),
        "restart_other": (10, .97), "guard": (15, .97), "cars": (40, .90),
        "turns": (30, .93),                                    # somebody drives him through fast turns, the LiDAR lags 0.2 to 0.6 s: he must not lose his place, then home
        "goto": (30, .95),                                     # three places tapped on the map, then home
        "map_off": (24, .93)}                                  # the map has the charger 0.3-0.8 m and 10-35 deg wrong, and the LiDAR lags up to 0.35 s
# cars: that he gets where he should. Besides, one touch of a car in any run fails the whole exam


def main():
    import sim_office
    a = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    a.add_argument("--quick", action="store_true")
    a.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 4) - 6))
    a.add_argument("--add", nargs=3, metavar=("SEED", "KIND", "NOTE"))
    a = a.parse_args()
    book = json.load(open(CASES))
    if a.add:
        book["cases"].append(dict(seed=int(a.add[0]), kind=a.add[1], note=a.add[2]))
        return write(book)
    t0, part = time.time(), 3 if a.quick else 1
    tests = sorted(f[:-3] for f in os.listdir(os.path.join(HERE, "tests")) if f.startswith("test_") and f.endswith(".py"))
    procs = [(t, subprocess.Popen([sys.executable, "-m", "unittest", "tests." + t], cwd=HERE, stdout=subprocess.PIPE,
                                  stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL)) for t in tests]
    broken = []
    for t, p in procs:
        out = p.communicate()[0].decode(errors="replace")
        if p.returncode:
            broken.append(t)
            print(out[-1500:])
    print("unit tests: %d files, %s" % (len(tests), "all passed" if not broken else "FAILED: " + ", ".join(broken)), flush=True)
    start = book["next_seed"]
    todo = [(c["seed"], c["kind"]) for c in book["cases"]]
    known = set(todo)
    todo += [(start + i, k) for k, (n, _) in PLAN.items() for i in range(max(5, n // part))]
    book["next_seed"] = start + max(n for n, _ in PLAN.values())
    write(book)
    from multiprocessing import Pool
    res = []
    with Pool(a.jobs, maxtasksperchild=20) as pool:
        for d in pool.imap_unordered(sim_office._job, todo):
            res.append(d)
            if not d["ok"]:
                print("  failed: %s %d: %s" % (d["kind"], d["seed"], d["why"][:90]), flush=True)
    passed, rows = not broken, {}
    for k, (_, need) in list(PLAN.items()) + [("known failures", (0, .85))]:
        q = [d for d in res if ((d["seed"], d["kind"]) in known) == (k == "known failures") and k in (d["kind"], "known failures")]
        if not q:
            continue
        good, touch = sum(d["ok"] for d in q), sum(d["collisions"] > 0 for d in q)
        fine = good >= need * len(q)
        passed = passed and fine
        rows[k] = [good, len(q), touch]
        secs = sorted(d["secs"] for d in q if d["ok"]) or [0]
        print("%-15s %3d of %3d ok, touched something in %d, usually %d s   %s" % (k, good, len(q), touch, secs[len(secs) // 2], "" if fine else "<- BELOW %.0f%%" % (100 * need)))
    scratched = [d for d in res if d.get("car_touches")]
    if scratched:
        passed = False
        print("TOUCHED A CAR in %d runs: %s   <- NEVER ALLOWED" % (len(scratched), [d["seed"] for d in scratched][:10]))
    for d in res:
        if not d["ok"] and (d["seed"], d["kind"]) not in known:
            book["cases"].append(dict(seed=d["seed"], kind=d["kind"], note=d["why"][:80]))
    write(book)
    os.makedirs(os.path.dirname(HISTORY), exist_ok=True)
    with open(HISTORY, "a") as f:
        f.write(json.dumps(dict(when=time.strftime("%Y-%m-%d %H:%M"), passed=passed, seeds=start, rows=rows, broken=broken)) + "\n")
    print("%s in %.0f min" % ("PASSED" if passed else "NOT PASSED", (time.time() - t0) / 60))
    sys.exit(0 if passed else 1)


def write(book):
    with open(CASES + ".tmp", "w") as f:
        json.dump(book, f, indent=1)
    os.replace(CASES + ".tmp", CASES)


if __name__ == "__main__":
    main()
