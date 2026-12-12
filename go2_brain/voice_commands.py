"""Offline voice command mapper for NEO-T-37 (no robot motion).

Turns keyword-spotter hits into command intents with the safety rules from
the Dec 12 research:

- Fixed two-word commands with a "robot" prefix, English only for now.
- "robot stop" always wins: it is accepted on the first hit, even in quiet
  hours, and maps to MANUAL plus StopMove.
- Every other command needs 2 hits within 3 consecutive detection windows
  before it is accepted, and is refused during quiet hours.
- A cooldown stops one utterance from firing the same command twice.

This module only produces intents. It does not call RobotIO and is not
wired into app.py. Wiring it to mode changes or actions is a separate PR
that needs operator approval.

The spotter backend sits behind a small interface so sherpa-onnx keyword
spotting, Vosk with a grammar, or a text file can feed the same mapper.

Dry run on a text file (one "seconds<TAB>heard text" per line):
    python3 voice_commands.py --file heard.tsv
    python3 voice_commands.py --file heard.tsv --quiet-from 3 --quiet-to 10
"""
import argparse
import sys
from dataclasses import dataclass

STOP = "stop"

# phrase -> (intent, what the app would do once wired)
COMMANDS = {
    "robot stop": (STOP, "MANUAL + StopMove"),
    "robot follow me": ("follow", "mode TRACK"),
    "robot go charge": ("charge", "start docking"),
    "robot sit": ("sit", "action sit"),
    "robot stand up": ("standup", "action standup"),
    "robot say hello": ("hello", "action hello"),
}

WINDOW_S = 0.5          # one detection window
CONFIRM_HITS = 2        # hits needed ...
CONFIRM_WINDOWS = 3     # ... within this many consecutive windows
COOLDOWN_S = 3.0        # same intent is not accepted again within this time


def normalize(text):
    keep = "".join(c if c.isalnum() or c.isspace() else " " for c in text.lower())
    return " ".join(keep.split())


def phrase_to_intent(text):
    """Exact phrase match after normalization. Returns intent or None."""
    hit = COMMANDS.get(normalize(text))
    return hit[0] if hit else None


@dataclass
class Decision:
    t: float
    intent: str
    accepted: bool
    reason: str = ""

    def __str__(self):
        state = "ACCEPT" if self.accepted else "refuse"
        extra = " (%s)" % self.reason if self.reason else ""
        return "%7.2f s  %-6s %-8s%s" % (self.t, state, self.intent, extra)


class CommandMapper:
    """Feed it spotter hits with timestamps; it returns accepted or refused intents.

    quiet(t) -> str or None: return a reason string while commands other than
    stop must be refused (for example quiet hours from PR #2).
    """

    def __init__(self, quiet=None, window_s=WINDOW_S, confirm_hits=CONFIRM_HITS,
                 confirm_windows=CONFIRM_WINDOWS, cooldown_s=COOLDOWN_S):
        self.quiet = quiet or (lambda t: None)
        self.window_s = window_s
        self.confirm_hits = confirm_hits
        self.confirm_windows = confirm_windows
        self.cooldown_s = cooldown_s
        self._hits = {}          # intent -> list of window indexes with a hit
        self._last_accept = {}   # intent -> time

    def _window(self, t):
        return int(t // self.window_s)

    def hit(self, t, intent):
        """Register one spotter hit. Returns a Decision, or None while waiting for confirmation."""
        if intent is None:
            return None
        last = self._last_accept.get(intent)
        if last is not None and t - last < self.cooldown_s:
            return None
        if intent == STOP:
            return self._accept(t, intent)
        w = self._window(t)
        wins = [x for x in self._hits.get(intent, []) if w - x < self.confirm_windows]
        if w not in wins:
            wins.append(w)
        self._hits[intent] = wins
        if len(wins) < self.confirm_hits:
            return None
        self._hits[intent] = []
        reason = self.quiet(t)
        if reason:
            self._last_accept[intent] = t  # do not spam refusals for the same utterance
            return Decision(t, intent, False, reason)
        return self._accept(t, intent)

    def heard(self, t, text):
        return self.hit(t, phrase_to_intent(text))

    def _accept(self, t, intent):
        self._last_accept[intent] = t
        # a stop cancels any half-confirmed command
        if intent == STOP:
            self._hits.clear()
        return Decision(t, intent, True)


class Spotter:
    """Interface for keyword spotter backends. Yields (seconds, text) pairs."""

    def hits(self):
        raise NotImplementedError


class TextFileSpotter(Spotter):
    """Reads "seconds<TAB>text" lines; lets us test the mapper on transcripts."""

    def __init__(self, path):
        self.path = path

    def hits(self):
        with open(self.path) as f:
            for n, line in enumerate(f, 1):
                line = line.strip()
                if not line or line.startswith("#"):
                    continue
                parts = line.split("\t", 1) if "\t" in line else line.split(None, 1)
                if len(parts) != 2:
                    raise ValueError("%s:%d: expected 'seconds<TAB>text'" % (self.path, n))
                yield float(parts[0]), parts[1]


def keywords_file():
    """Keyword list in the sherpa-onnx style: one phrase per line, upper case.

    sherpa-onnx needs the phrases tokenized for its model; run its
    text2token tool on this output on the Jetson.
    """
    return "\n".join(p.upper() for p in COMMANDS) + "\n"


def run(spotter, mapper, out=sys.stdout):
    decisions = []
    for t, text in spotter.hits():
        d = mapper.heard(t, text)
        if d:
            decisions.append(d)
            out.write(str(d) + "\n")
    return decisions


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--file", help="spotter hits, one 'seconds<TAB>text' per line")
    ap.add_argument("--quiet-from", type=float, help="seconds: start of a simulated quiet window")
    ap.add_argument("--quiet-to", type=float, help="seconds: end of a simulated quiet window")
    ap.add_argument("--print-keywords", action="store_true", help="print the keyword list and exit")
    args = ap.parse_args(argv)

    if args.print_keywords:
        sys.stdout.write(keywords_file())
        return 0
    if not args.file:
        ap.error("--file is required unless --print-keywords")

    quiet = None
    if args.quiet_from is not None and args.quiet_to is not None:
        qf, qt = args.quiet_from, args.quiet_to
        quiet = lambda t: "quiet hours" if qf <= t < qt else None  # noqa: E731
    print("[dry-run] intents only, nothing is sent to the robot")
    decisions = run(TextFileSpotter(args.file), CommandMapper(quiet=quiet))
    acc = sum(1 for d in decisions if d.accepted)
    print("accepted %d, refused %d" % (acc, len(decisions) - acc))
    return 0


if __name__ == "__main__":
    sys.exit(main())
