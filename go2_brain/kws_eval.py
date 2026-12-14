"""Keyword spotter tuning tools for NEO-T-37 voice commands (no robot motion).

Two jobs, both offline:

1. Build the sherpa-onnx keywords file with per-command boost and threshold.
   "robot stop" is made the easiest to trigger (a missed stop is the risk,
   a false stop is harmless); every other command is stricter.

       python3 kws_eval.py keywords > keywords_raw.txt
       sherpa-onnx-cli text2token --tokens tokens.txt --tokens-type bpe \\
           --bpe-model bpe.model keywords_raw.txt keywords.txt

2. Score a recorded session: compare what the spotter heard with what was
   actually said, and report recall per command and false accepts per hour.

       python3 kws_eval.py score --truth said.tsv --hits heard.tsv --hours 0.25

   said.tsv:  start_s<TAB>end_s<TAB>phrase   (one line per spoken take)
   heard.tsv: seconds<TAB>heard text         (same format as voice_commands.py --file)

   A hit counts as correct when its phrase matches a take and its time falls
   inside the take, widened by --tolerance seconds. Extra hits on the same
   take are duplicates, not false accepts. Any other hit is a false accept.

   Exit code 0 when the session passes the gate (stop recall at least
   --min-stop-recall and false accepts per hour for other commands at most
   --max-fa-per-hour), 1 when it fails, 2 on bad input.

This module never imports the Unitree SDK and sends nothing to the robot.
"""
import argparse
import sys
from dataclasses import dataclass, field

STOP_PHRASE = "robot stop"

# phrase -> (boost, threshold). Higher boost and lower threshold trigger more easily.
# Kept in line with COMMANDS in voice_commands.py (PR #8).
KEYWORDS = {
    "robot stop": (2.0, 0.20),
    "robot follow me": (1.0, 0.40),
    "robot go charge": (1.0, 0.40),
    "robot sit": (1.0, 0.45),
    "robot stand up": (1.0, 0.40),
    "robot say hello": (1.0, 0.40),
}


def normalize(text):
    keep = "".join(c if c.isalnum() or c.isspace() else " " for c in text.lower())
    return " ".join(keep.split())


def keyword_lines(keywords=KEYWORDS):
    """Raw keyword lines for sherpa-onnx text2token: 'PHRASE :boost #threshold'."""
    return ["%s :%.1f #%.2f" % (p.upper(), b, t) for p, (b, t) in keywords.items()]


@dataclass
class Take:
    start: float
    end: float
    phrase: str
    hits: int = 0


@dataclass
class PhraseStats:
    takes: int = 0
    detected: int = 0
    false_accepts: int = 0
    duplicates: int = 0

    @property
    def recall(self):
        return self.detected / self.takes if self.takes else None


@dataclass
class Report:
    per_phrase: dict = field(default_factory=dict)
    unknown_hits: int = 0
    hours: float = 0.0

    def stats(self, phrase):
        return self.per_phrase.setdefault(phrase, PhraseStats())

    @property
    def other_false_accepts(self):
        return sum(s.false_accepts for p, s in self.per_phrase.items() if p != STOP_PHRASE)

    @property
    def other_fa_per_hour(self):
        return self.other_false_accepts / self.hours if self.hours > 0 else None


def parse_truth(lines):
    takes = []
    for n, line in enumerate(lines, 1):
        line = line.rstrip("\n")
        if not line.strip() or line.lstrip().startswith("#"):
            continue
        parts = line.split("\t")
        if len(parts) != 3:
            raise ValueError("truth line %d: expected start<TAB>end<TAB>phrase" % n)
        start, end = float(parts[0]), float(parts[1])
        if end < start:
            raise ValueError("truth line %d: end before start" % n)
        takes.append(Take(start, end, normalize(parts[2])))
    return takes


def parse_hits(lines):
    hits = []
    for n, line in enumerate(lines, 1):
        line = line.rstrip("\n")
        if not line.strip() or line.lstrip().startswith("#"):
            continue
        parts = line.split("\t", 1)
        if len(parts) != 2:
            raise ValueError("hits line %d: expected seconds<TAB>text" % n)
        hits.append((float(parts[0]), normalize(parts[1])))
    return sorted(hits)


def score(takes, hits, hours=None, tolerance=1.0, known=KEYWORDS):
    rep = Report()
    for p in known:
        rep.stats(p)
    for t in takes:
        rep.stats(t.phrase).takes += 1
    for t_s, phrase in hits:
        if phrase not in known:
            rep.unknown_hits += 1
            continue
        match = next((tk for tk in takes if tk.phrase == phrase
                      and tk.start - tolerance <= t_s <= tk.end + tolerance), None)
        st = rep.stats(phrase)
        if match is None:
            st.false_accepts += 1
        elif match.hits == 0:
            match.hits = 1
            st.detected += 1
        else:
            match.hits += 1
            st.duplicates += 1
    if hours is None:
        last = max([tk.end for tk in takes] + [h[0] for h in hits] + [0.0])
        hours = last / 3600.0
    rep.hours = hours
    return rep


def gate(rep, min_stop_recall=0.95, max_fa_per_hour=1.0):
    """Returns a list of failure reasons; empty means pass."""
    fails = []
    stop = rep.per_phrase.get(STOP_PHRASE, PhraseStats())
    if stop.takes == 0:
        fails.append("no 'robot stop' takes recorded")
    elif stop.recall < min_stop_recall:
        fails.append("stop recall %.0f%% below %.0f%%" % (100 * stop.recall, 100 * min_stop_recall))
    fa = rep.other_fa_per_hour
    if fa is None:
        fails.append("session length unknown, cannot compute false accepts per hour")
    elif fa > max_fa_per_hour:
        fails.append("%.1f false accepts per hour for other commands, limit %.1f"
                     % (fa, max_fa_per_hour))
    return fails


def format_report(rep):
    rows = ["%-18s %5s %8s %7s %4s %4s" % ("phrase", "takes", "detected", "recall", "FA", "dup")]
    for p, s in rep.per_phrase.items():
        r = "-" if s.recall is None else "%.0f%%" % (100 * s.recall)
        rows.append("%-18s %5d %8d %7s %4d %4d" % (p, s.takes, s.detected, r,
                                                 s.false_accepts, s.duplicates))
    fa = rep.other_fa_per_hour
    rows.append("session %.2f h, other-command false accepts per hour: %s, unknown hits: %d"
                % (rep.hours, "-" if fa is None else "%.1f" % fa, rep.unknown_hits))
    return "\n".join(rows)


def main(argv=None):
    ap = argparse.ArgumentParser(description="Offline keyword spotter tuning (no robot)")
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("keywords", help="print raw keywords file for sherpa-onnx text2token")
    sc = sub.add_parser("score", help="score a recorded session")
    sc.add_argument("--truth", required=True)
    sc.add_argument("--hits", required=True)
    sc.add_argument("--hours", type=float, help="session length; default: last timestamp")
    sc.add_argument("--tolerance", type=float, default=1.0)
    sc.add_argument("--min-stop-recall", type=float, default=0.95)
    sc.add_argument("--max-fa-per-hour", type=float, default=1.0)
    a = ap.parse_args(argv)

    if a.cmd == "keywords":
        print("\n".join(keyword_lines()))
        return 0
    try:
        with open(a.truth) as f:
            takes = parse_truth(f)
        with open(a.hits) as f:
            hits = parse_hits(f)
    except (OSError, ValueError) as e:
        print("bad input: %s" % e, file=sys.stderr)
        return 2
    rep = score(takes, hits, a.hours, a.tolerance)
    print(format_report(rep))
    fails = gate(rep, a.min_stop_recall, a.max_fa_per_hour)
    print("GATE: " + ("PASS" if not fails else "FAIL: " + "; ".join(fails)))
    return 0 if not fails else 1


if __name__ == "__main__":
    sys.exit(main())
