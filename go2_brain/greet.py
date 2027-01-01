"""Meeting people while wandering: stop, turn to them, look up, make a sound, give a card or wiggle. Computes only."""
import math

LOOK_UP = -0.30              # rad body pitch, nose up (about 17 deg): as far as it leans back
SEE_M, SEE_DEG = 3.2, 60     # somebody this close and roughly in front is greeted: he turns to them first. 2.5 m and 35 deg made him walk past people (2026-12-24)
HAND_M = 4.0                 # a raised hand counts from further away


def lean(camera_up, dist, face=1.15):
    """Body pitch that brings the face into the middle of the depth camera. camera_up: rad it looks up while he stands level.
    face: m above the camera. A camera that already looks up needs no leaning back: that would show the ceiling."""
    return max(LOOK_UP, min(0.12, camera_up - (math.atan2(face, dist) if dist else 0.70)))


class Spot:
    """Decides when to greet: a person in front for a moment, or one raised hand. Who was greeted already (Met) is left in peace."""
    SEEN_S, HAND_S = 0.8, 0.7
    AGAIN_S, HAND_AGAIN_S = 30.0, 10.0       # after one meeting: nobody is greeted / a raised hand counts again

    NEW_S, SURE_S = 15.0, 1.5    # somebody who was certainly not greeted yet: so soon after the last meeting (at 0.3 m/s he is 4.5 m further, out of SEE_M: 3.2), seen this long

    def __init__(self):
        self.near_t = self.new_t = self.hand_t = None
        self.last = -1e9

    def met(self, now):
        self.last, self.near_t, self.new_t, self.hand_t = now, None, None, None

    def look(self, now, persons, known=None):
        """persons: [(angle, distance or None, hands up 0/1/2)] -> None, "near" or "hand".
        known: for each of them True (greeted a while ago), False (not greeted) or None (cannot tell); without it nobody can be told apart."""
        known = [None] * len(persons) if known is None else known
        front = [k for (a, d, _), k in zip(persons, known) if d is not None and d < SEE_M and abs(a) < math.radians(SEE_DEG) and k is not True]
        near, new = bool(front), False in front
        hand = any(up == 1 and (d is None or d < HAND_M) for _, d, up in persons)
        self.near_t = (now if self.near_t is None else self.near_t) if near else None
        self.new_t = (now if self.new_t is None else self.new_t) if new else None
        self.hand_t = (now if self.hand_t is None else self.hand_t) if hand else None
        if self.hand_t is not None and now - self.hand_t >= self.HAND_S and now - self.last > self.HAND_AGAIN_S:
            return "hand"
        if self.near_t is not None and now - self.near_t >= self.SEEN_S and now - self.last > self.AGAIN_S:
            return "near"
        if self.new_t is not None and now - self.new_t >= self.SURE_S and now - self.last > self.NEW_S:
            return "near"
        return None


class Met:
    """Who was greeted a while ago: told apart by the colours they wear, and by standing where they stood a moment ago (somebody who turns
    round or steps into other light looks different: that look is learned too). In memory only, no face, forgotten after KEEP_S."""
    KEEP_S, BESIDE_S = 240.0, 60.0     # greeted / only stood beside somebody who was
    HEARD_M = 4.0
    GONE_S, ASIDE, STEP_M, LOOKS = 1.0, math.radians(15), 0.7, 6

    def __init__(self, like):
        self.like, self.people = like, []          # like(a, b) -> 0..1; [{"until", "looks": [colours], "at": {camera: (time, angle, distance)}}]
        self.wears, self.who = None, []            # the last picture and who was in it

    def _same_place(self, now, i, wears, who):
        """Who stood here a moment ago, or is seen here by the other camera. One camera never sees one person twice."""
        a, d, _, cam = wears[i]
        best = None
        for p in self.people:
            if any(q is p and w[3] == cam for q, w in zip(who, wears)):
                continue
            for t, b, e in p["at"].values():
                off = abs(a - b)
                if now - t < self.GONE_S and off < self.ASIDE and (d is None or e is None or abs(d - e) < self.STEP_M) and (best is None or off < best[0]):
                    best = off, p
        return best[1] if best is not None else None

    def _is(self, now, i, p, wears, who):
        a, d, colours, cam = wears[i]
        who[i] = p
        p["at"][cam] = now, a, d
        if colours is not None and len(p["looks"]) < self.LOOKS and not any(self.like(c, colours) > Cards.SAME for c in p["looks"]):
            p["looks"].append(colours)

    def look(self, now, wears):
        """wears: [(angle, distance or None, colours or None, camera)] -> for each of them who it is, or None."""
        if wears is self.wears:                    # the same picture again
            return self.who
        self.people = [p for p in self.people if now < p["until"]]
        who = [None] * len(wears)
        alike = [(max([self.like(c, w[2]) for c in p["looks"]] or [0.0]), i, k)
                 for i, w in enumerate(wears) if w[2] is not None for k, p in enumerate(self.people)]
        for s, i, k in sorted(alike, reverse=True):
            p = self.people[k]
            if s > Cards.SAME and who[i] is None and not any(q is p and w[3] == wears[i][3] for q, w in zip(who, wears)):
                self._is(now, i, p, wears, who)
        for i in range(len(wears)):
            p = self._same_place(now, i, wears, who) if who[i] is None else None
            if p is not None:
                self._is(now, i, p, wears, who)
        self.wears, self.who = wears, who
        return who

    def greeted(self, now, wears, near):
        """He greets who is at near (angle, distance). Who stands beside them heard it too. -> the one he greets, or None."""
        who, main = self.look(now, wears), None
        for i, (a, d, colours, cam) in enumerate(wears):
            if d is not None and d > self.HEARD_M:
                continue
            if who[i] is None:
                p = self._same_place(now, i, wears, who)
                if p is None:
                    p = {"until": now, "looks": [], "at": {}}
                    self.people.append(p)
                self._is(now, i, p, wears, who)
            who[i]["until"] = max(who[i]["until"], now + self.BESIDE_S)
        main = self.at(near)
        if main is not None:
            main["until"] = max(main["until"], now + self.KEEP_S)
        return main

    def knows(self, a, d):
        """Who stands there in the last picture: greeted a while ago (True), not (False), or cannot tell (None). The place need not be exactly the same:
        the distances of two cameras may have been joined."""
        there = [(abs(w[0] - a), i) for i, w in enumerate(self.wears or []) if abs(w[0] - a) < self.ASIDE and (d is None or w[1] is None or abs(w[1] - d) < self.STEP_M)]
        if not there:
            return None
        i = min(there)[1]
        return True if self.who[i] is not None else False if self.wears[i][2] is not None else None

    def at(self, near):
        """Who of the last picture is there."""
        there = [(abs(w[0] - near[0]), i) for i, w in enumerate(self.wears or []) if self.who[i] is not None] if near is not None else []
        return self.who[min(there)[1]] if there and min(there)[0] < self.ASIDE else None

    def forget(self, near):
        """That person called him: greeted again like somebody new."""
        p = self.at(near)
        self.people = [q for q in self.people if q is not p]
        self.who = [None if q is p else q for q in self.who]


class Cards:
    """Who had a card already: only strangers get one. They are told apart by the colours they wear, in memory, for a while: no face is kept."""
    STRANGER_S, SAME = 1200.0, 0.85

    def __init__(self, like):
        self.like, self.given = like, []        # like(a, b) -> 0..1; [(time, colours or None)]

    def had(self, now, colours=None):
        self.given = [g for g in self.given if now - g[0] < self.STRANGER_S]
        return colours is not None and any(g[1] is not None and self.like(g[1], colours) > self.SAME for g in self.given)

    def gave(self, now, colours=None):
        self.given.append((now, colours))


class Greet:
    """turn (-> check) (-> level off -> paw) -> look (-> card (-> intro)) -> wiggle -> level -> done.
    step() returns (command, body pose or None, event or None). Events: "hi", "hello", "paw", "decide", "card", "intro", "happy", "sorry", "again", "no face".
    first: he knows people, so it looks who it is before it says anything: "hello" is the greeting by name, "hi" the usual one.
    recent: names greeted a short while ago. They are left in peace ("again").
    paw: he lifts his front paw while he says it ("paw"). The caller sets it all along; the body is made level first, for the Go2's own wave.
    After "decide" the caller sets want_card and want_intro: by then it knows who it is."""
    TURN_S, LOOK_S, WHO_S, CARD_S, INTRO_S, WIGGLE_S = 8.0, 4.2, 3.5, 40.0, 25.0, 2.0      # LOOK_S: the longest greeting (3.0 s) is over 3.9 s after the command
    FIRST_S = 9.5            # silent while looking for the face and who it is, at most: two looks (faces.py TIME_S). No face, no greeting
    OFF_S, PAW_S = 0.6, 5.0  # body level again before the wave; the wave itself: 4.7 s on 2026-12-23
    PAW_WAIT, PAW_SEEN = 0.6, 2      # room for the paw is judged right before he lifts it: this many looks in a row say so, this much longer at most
    PAW_M = 0.7              # from the camera: nobody closer than this in front of the paw
    RECENT_S = 600.0         # somebody he knows is greeted again after this long; a raised hand always counts
    PET_S, PET_M = 8.0, 1.5  # he asked to be stroked: stands still while somebody is this close, this long at most
    PAT_S = 7.0              # he asked to be stroked: he stands still this much longer before the card, so that they can come and do it
    TURN = 0.5

    def __init__(self, now, why, want_card=False, camera_up=0.0, recent=(), first=False):
        self.recent, self.first, self.quiet = recent, first, False
        self.camera_up, self.lean = camera_up, LOOK_UP
        self.why, self.want_card, self.want_intro, self.name = why, want_card, False, None
        self.phase, self.since, self.began = "turn", now, now
        self.info = "Hello there"
        self.asked, self.close_t = False, -1e9
        self.paw, self.room = False, 0
        self.person = None       # of Met: who he greets
        self.seen = not first    # his face was seen, or nobody asks for it
        self.sat = False         # he sat down for this person already
        self.pat = False         # set by the caller: the sentence he said asks to be stroked

    def active(self):
        return self.phase != "done"

    def _go(self, phase, now):
        self.phase, self.since = phase, now

    def _greets(self, now, say):
        """The greeting begins. Paw or not is decided in "off"."""
        self._go("off", now)
        return "stop", (0.0, 0.0, 0.0), say

    def no_paw(self, now):
        """The Go2 did not take the wave."""
        if self.phase == "paw":
            self.since = now - self.PAW_S

    def step(self, now, person, who=None, card=None, talking=False, face=True):
        """person: (angle, distance) or None. who: "wait" while the face is being recognised, else None.
        card: None while the dispenser works, then True (given) or False. talking: a sound is playing.
        face: False while no face was seen well."""
        t = now - self.since
        if person is not None and person[1] is not None and person[1] < self.PET_M:
            self.close_t = now
        if self.phase == "turn":
            if person is None or abs(person[0]) < math.radians(12) or t > self.TURN_S:
                self.lean = lean(self.camera_up, person[1] if person is not None else None)
                if not self.first:
                    return self._greets(now, "hi")
                self._go("check", now)
                return "stop", (0.0, self.lean, 0.0), None
            return (0.0, 0.0, math.copysign(self.TURN, person[0])), None, None
        if self.phase == "check":
            if who == "wait" and t < self.FIRST_S:
                return "stop", None, None
            if not face:
                self.quiet = True
                self._go("level", now)
                return "stop", (0.0, 0.0, 0.0), "no face"
            self.seen = True
            self.name = who[1] if isinstance(who, tuple) else None
            if self.name is not None and self.name in self.recent:
                self.quiet = True
                self._go("level", now)
                return "stop", (0.0, 0.0, 0.0), "again"
            return self._greets(now, "hi" if self.name is None else "hello")
        if self.phase == "off":
            self.room = self.room + 1 if self.paw else 0
            if t >= self.OFF_S and self.room >= self.PAW_SEEN:
                self._go("paw", now)
                return "stop", None, "paw"
            if t < self.OFF_S + self.PAW_WAIT:
                return "stop", None, None
            self._go("look", now)                                  # without the paw
            self.since -= t                                       # the sentence began back then
            return "stop", (0.0, self.lean, 0.0), None
        if self.phase == "paw":
            if t < self.PAW_S:
                return "stop", None, None
            self._go("look", now)
            self.since -= self.LOOK_S - 1.0                       # he has said it already: up to the face, then on
            return "stop", (0.0, self.lean, 0.0), None
        if self.phase == "look":
            if t < self.LOOK_S + (self.PAT_S if self.pat else 0.0) or who == "wait" and t < self.WHO_S:
                return "stop", None, None
            if not self.asked:
                self.asked = True
                return "stop", None, "decide"
            if self.want_card:
                self._go("card", now)
                self.info = "Giving a card"
                return "stop", None, "card"
            self._go("wiggle", now)
            return "stop", None, "happy"
        if self.phase == "card":
            if card is None and t < self.CARD_S:
                return "stop", None, None
            if card and self.want_intro:
                self._go("intro", now)
                self.info = "Telling about the company"
                return "stop", None, "intro"
            if card:
                self._go("wiggle", now)
                return "stop", None, "happy"
            self._go("level", now)
            return "stop", (0.0, 0.0, 0.0), "sorry"
        if self.phase == "intro":
            if t < 1.5 or talking and t < self.INTRO_S:
                return "stop", None, None
            self._go("wiggle", now)
            return "stop", None, "happy"
        if self.phase == "wiggle":
            if t < self.WIGGLE_S:
                return "stop", (0.18 * math.copysign(1.0, math.sin(2 * math.pi * 1.5 * t + 0.01)), self.lean / 2, 0.0), None
            self._go("level", now)
            return "stop", (0.0, 0.0, 0.0), None
        if self.phase == "level" and t > 0.8 and (self.quiet or t > self.PET_S or now - self.close_t > 1.0):
            self.phase = "done"
        return "stop", None, None


class Sit:
    """He sits down in front of one person to see the face: down -> look -> up -> balance -> over. step() -> "situp", "balancestand", "ask" (look for the face again) or None."""
    NEAR_M, FAR_M, CLOSE_M = 0.8, 1.8, 0.5           # who stands there / closer than that: up again at once
    DOWN_S, LOOK_S, ASK_S, RISE_S, SURE_S = 2.0, 8.0, 2.0, 2.6, 1.2       # LOOK_S: from the command on, all in all

    def __init__(self, now):
        self.phase, self.since, self.ask_t = "down", now, now

    @staticmethod
    def out_of_sight(camera_up, dist):
        """The face is higher than leaning back brings the camera."""
        return camera_up - math.atan2(1.15, dist) < LOOK_UP - 0.05

    def step(self, now, close, seen, unclear):
        t = now - self.since
        if self.phase in ("down", "look"):
            if close or t >= self.LOOK_S or seen and t >= self.DOWN_S:
                self.phase, self.since = "up", now
                return "situp"
            if t >= self.DOWN_S and (self.phase == "down" or unclear and now - self.ask_t >= self.ASK_S):
                self.phase, self.ask_t = "look", now
                return "ask"
            return None
        if self.phase == "up" and t >= self.RISE_S:
            self.phase, self.since = "balance", now
            return "balancestand"
        if self.phase == "balance" and t >= self.SURE_S:
            self.phase = "over"
        return None
