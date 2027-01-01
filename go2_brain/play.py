"""Games with a visitor. Neo stays on the spot, only his body moves. Computes only; wander.py sends the poses and sounds.

Copy me: he does what the arms of the person do, as in a mirror. A hand up: he leans to that side. Both: nose up.
Waving: he waves back with his paw, once in a while; the next time he wiggles.
Neo says: after a few of those he turns it round. He shows one, then two, then three poses, the person repeats them with the hands.

For his legs (the front right thigh gets hot first): every pose is short, there is a pause between two, a game has an end and then a rest.
To the right he leans less, and with the nose up, so that the rear legs carry more."""
import json
import math
import os
import random

import gestures
import greet

HERE = os.path.dirname(os.path.abspath(__file__))
PATH = os.path.join(HERE, "play.json")

NEAR_M, FAR_M, ASIDE = .7, 2.3, math.radians(32)     # where somebody has to stand: closer than that he keeps still
START_ROOM, ROOM = .20, .15                          # m free around his body, not his middle: to begin, and to go on. His feet stay and he leans 8 cm to the side at most;
                                                     # the paw wants more, as the other tricks. 0.65 m around his middle refused 13 of 16 games (2026-12-24 and 25): often the visitor himself was in it
CHARGER_M, MIN_SOC, COOLER = 1.2, 30, 3.0            # not beside the charger, not with an empty battery, only this far (deg) below "hot"

WAVE_REST_S = 10.0                                   # he answers a wave this often at most
PAW_M, PAW_FAR_M, PAW_REST_S = 1.0, 4.0, 30.0        # nobody closer than this in front of his paw; he sees waving up to 4 m; a rest between two
REST_S = 90.0                                        # after a game: walking about, or meeting people as usual
ASKED_REST_S = 30.0                                  # somebody asks him to play: so much is enough
TILTS = ((-.22, -.12, 0.), (.18, -.12, 0.))          # his head to one side: he was called
TILT_S = 2.5
INSTEAD = {"play_good": "happy", "play_win": "happy"}                     # as long as that sound is not made. The others are left out

# (roll, pitch, yaw) in rad. Roll + is the right side down. Pitch - is nose up. Pitch and yaw come on top of how he looks at the person
POSES = {"left": ((-.24, 0., 0.), (-.20, -.05, .10)),
         "right": ((.18, -.10, 0.), (.15, -.10, -.10)),
         "up": ((0., greet.LOOK_UP, 0.), (0., greet.LOOK_UP, 0.))}


class Switch:
    """On or off, set in the app, kept in play.json. Off until somebody switches it on."""

    def __init__(self, path=PATH):
        self.path, self.on = path, False
        try:
            with open(path) as f:
                self.on = json.load(f).get("on") is True
        except (OSError, ValueError, TypeError, AttributeError):
            pass

    def set(self, on):
        self.on = bool(on)
        if self.path is not None:
            tmp = self.path + ".tmp"
            with open(tmp, "w") as f:
                json.dump({"on": self.on}, f)
            os.replace(tmp, self.path)


class Play:
    """step() -> list of ("body", pose), ("say", kind) and ("do", trick of the Go2)."""
    MAX_S = 75.0                     # the whole of it, both games
    HOLD_S, PAUSE_S = 2.5, .7        # a pose at most, and level again before the next one
    IDLE_S, GONE_S = 9.0, 3.0        # nobody does anything / nobody is there
    CLOSE_S = 1.0
    COPIED = 3                       # so many poses copied, not all the same: then it is the other way round
    ROUNDS, SHOW_S, TALK_S = 3, 1.0, 3.5      # TALK_S: play_turn_1 lasts 2.6 s and his speaker starts 0.9 s late
    ANSWER_S, SURE_S = 7.0, .8       # for each pose / a wrong one counts when it is held this long
    TURN, TURN_EVERY = .18, 1.2      # rad his body turns after the person at most (more is work for the thighs), s between two such turns

    def __init__(self, now, camera_up=0.0, rnd=random, wave=None, paw=True):
        """wave: somebody waved, that is how it began. "only": he waves back and that is all, "play": he goes on playing. paw: he may lift it now."""
        self.rnd, self.camera_up = rnd, camera_up
        self.began = self.seen_t = self.act_t = now
        self.signs = gestures.Signs()
        self.phase, self.info, self.why = "copy", "Copying a visitor", ""
        self.person, self.close_t = None, None
        self.yaw, self.yaw_t = 0.0, now
        self.pose, self.pose_t = None, -1e9            # the sign he shows now, and since when
        self.done_sign = None                          # shown already: that hand has to come down first
        self.copied, self.last = [], {}
        self.seq, self.hits, self.length, self.rounds, self.misses, self.ready = [], 0, 1, 0, 0, False
        self.q, self.until, self.trick = [], now, False      # steps to come: (kind, what, seconds). trick: the Go2 does one now
        self.wave, self.paw, self.pawed, self.short = gestures.Wave(), paw, False, wave == "only"
        self.pics, self.shoulders, self.ups, self.pic_t = 0, 0, 0, None      # pictures with this person / his shoulders in sight / a hand up: for the log
        self.met = False                               # waved at by somebody he greeted a moment ago
        if wave is None:
            self.q = [("say", "play_start", 0.)] + self.invite()
        else:
            self.info = "Waving back"
            self.q = self.hello()
            if self.short:
                self.finish("waved back", now, self.q)

    def active(self):
        return self.phase != "over"

    def saw(self):
        """What the camera gave him, in words: a game that ends with "nobody plays" may also be a camera that sees no arms."""
        n = max(self.pics, 1)
        return "arms could be read in %d %% of the pictures, a hand was up in %d %%" % (100 * self.shoulders // n, 100 * self.ups // n)

    def invite(self):
        """Without words: left, right."""
        return [("body", self.at("left", 0), .7), ("body", self.at("right", 0), .7), ("body", self.base(), .5)]

    # ---- poses
    def base(self):
        """How he stands and looks at the person: nose down only a little, that would be weight on the front legs."""
        d = self.person[1] if self.person is not None else None
        return 0., min(.05, greet.lean(self.camera_up, d)) if d else 0., self.yaw

    def hello(self):
        d = self.person[1] if self.person is not None else None
        if not self.paw or d is not None and d < PAW_M:
            return self.cheer() + [("body", self.base(), .4)]
        self.paw, self.pawed = False, True
        return [("body", (0., 0., 0.), .5), ("do", "hello", 5.0), ("body", self.base(), .6)]

    def skip(self, now):
        """The robot did not accept the trick."""
        self.until = now

    # ---- Neo says
    def _show(self, now, steps=()):
        """The next round: he shows it."""
        self.seq = []
        while len(self.seq) < self.length:
            s = self.rnd.choice([q for q in POSES if self.seq[-1:] != [q]])       # never twice the same: that would look like one
            self.seq.append(s)
        self.hits, self.ready, self.act_t = 0, False, None
        self.q = list(steps) + [("body", self.base(), .6)] + [q for s in self.seq for q in (("body", self.at(s, 0), self.SHOW_S), ("body", self.base(), .5))]

    def _says(self, now, sign):
        if self.act_t is None:                                       # he has shown it: now the person
            self.act_t = now
        if sign is None or not self.ready:
            self.ready = self.ready or sign is None and self.signs.seen      # the hands have to come down between two
            if now - self.act_t > self.ANSWER_S:
                self.finish("no answer", now, self.bye())
            return
        want = self.seq[self.hits]
        if sign != want and now - self.signs.since < self.SURE_S:    # the second hand may be on its way
            return
        self.ready, self.act_t = False, now
        if sign != want:
            self.misses += 1
            if self.misses > 1:
                self.finish("two mistakes", now, self.bye())
            else:
                r, p, y = self.base()
                self._show(now, [("say", "play_again", 0.)] + [("body", (r, p, max(-.13, min(.13, y)) + s * .22), .4) for s in (-1, 1, -1, 1)])      # shakes his head
            return
        self.hits += 1
        r, p, y = self.at(sign, 0)
        b = self.base()
        self.q = [("body", tuple((u + v) / 2 for u, v in zip((r, p, y), b)), .35), ("body", b, .3)]       # a small nod to that side: right
        if self.hits < len(self.seq):
            return
        self.rounds, self.length = self.rounds + 1, self.length + 1
        if self.rounds >= self.ROUNDS:
            self.finish("the visitor won", now, [("say", "play_win", 0.)] + self.cheer() + self.cheer())
        else:
            self._show(now, [("say", "play_good", 0.)] + self.cheer())

    def at(self, sign, n=None):
        """The pose for a sign. n: which one of them; else another one than last time."""
        k = POSES[sign]
        if n is None:
            n = self.last[sign] = (self.last.get(sign, self.rnd.randrange(len(k)) - 1) + 1) % len(k)
        r, p, y = k[n]
        b = self.base()
        return r, max(greet.LOOK_UP, p if sign == "up" else b[1] + p), b[2] + y

    # ---- time
    def _run(self, now):
        out = []
        while self.q and now >= self.until:
            kind, what, secs = self.q.pop(0)
            out.append((kind, what))
            self.until, self.trick = now + secs, kind == "do"
        return out

    def finish(self, why, now, steps=()):
        """Friendly end: these steps, then level."""
        self.phase, self.why, self.pose = "end", why, None
        self.q, self.until = list(steps) + [("body", (0., 0., 0.), .8)], now

    def step(self, now, person, hands):
        """person: (angle, distance) or None. hands: gestures.read of that person or None."""
        sign, waved = self.signs.look(now, hands), self.wave.look(now, hands)
        if person is not None:
            self.seen_t = now
            if hands is None or hands["t"] != self.pic_t:
                self.pics, self.shoulders, self.ups = self.pics + 1, self.shoulders + (hands is not None), self.ups + (gestures.sign(hands) is not None)
                self.pic_t = hands["t"] if hands is not None else None
            if person[1] is not None:
                self.person = person
        if self.trick and now < self.until:                          # his paw is up: let him finish, the camera shakes anyway
            self.seen_t = now
            return []
        close = person is not None and person[1] is not None and person[1] < NEAR_M - .1
        self.close_t = (now if self.close_t is None else self.close_t) if close else None
        if self.phase != "end":
            if self.close_t is not None and now - self.close_t >= self.CLOSE_S:
                self.finish("somebody is close: he stands still", now)
            elif now - self.seen_t > self.GONE_S + (self.HOLD_S if self.pose == "up" else 0.):      # nose up, the camera looks over people
                self.finish("nobody there", now)
            elif now - self.began > self.MAX_S:
                self.finish("time is up", now, self.bye())
        if self.q or now < self.until:
            return self._run(now)
        if self.phase == "end":
            self.phase = "over"
            return []
        if waved and self.phase == "copy":
            self.pose, self.done_sign, self.act_t = None, sign, now
            self.q = self.hello()
            return self._run(now)
        (self._copy if self.phase == "copy" else self._says)(now, sign)
        return self._run(now)

    def bye(self):
        return [("say", "play_good", 0.)] + self.cheer()

    def cheer(self):
        r, p, y = self.base()
        return [("body", (s * .15, p, y), .4) for s in (-1, 1, -1, 1)]

    # ---- copy me
    def _copy(self, now, sign):
        if self.pose is not None:
            if sign == self.pose and now - self.pose_t < self.HOLD_S or now - self.pose_t < .8:
                return
            self.done_sign, self.pose, self.act_t = self.pose, None, now
            self.q = [("body", self.base(), self.PAUSE_S)]
            return
        if sign != self.done_sign and self.signs.seen:              # nose up he does not see the hands: that is not "down"
            self.done_sign = None
        if sign is not None and self.done_sign is None:
            self.pose, self.pose_t = sign, now
            self.q = [("body", self.at(sign), 0.)] + ([] if self.copied else [("say", "play_copy", 0.)])
            self.copied = self.copied + [sign]
            return
        if len(self.copied) >= self.COPIED and len(set(self.copied)) > 1 and sign is None:
            self.phase, self.info = "says", "Neo says"
            self._show(now, [("say", "play_turn", self.TALK_S)])
            return
        if now - self.act_t > self.IDLE_S:
            self.finish("nobody plays", now, self.bye() if self.copied else ())
            return
        self._look_at(now)

    def _look_at(self, now):
        """Turns his body, not his feet, after the person."""
        if self.person is None or now - self.seen_t > .5 or now - self.yaw_t < self.TURN_EVERY:
            return
        want = max(-self.TURN, min(self.TURN, self.yaw + self.person[0]))      # the camera turns with him
        if abs(want - self.yaw) > .10:
            self.yaw, self.yaw_t = want, now
            self.q = [("body", self.base(), .3)]
