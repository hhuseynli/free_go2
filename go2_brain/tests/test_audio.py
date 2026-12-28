"""audio_player.py with a pretended robot: its own sounds are streamed, in full, and stop() ends them."""
import base64
import io
import json
import os
import tempfile
import time
import unittest
import unittest.mock
import wave
from unittest.mock import Mock

import audio_player as ap


class Hub:
    STORED = ("theirs",)

    def __init__(self):
        self.calls, self.late, self.slow = [], 0, None

    def call(self, api, param, wait=None):
        self.calls.append((time.monotonic(), api, json.loads(param)))
        if api == self.slow and self.late:
            self.late -= 1
            return 3104, ""
        return 0, json.dumps({"audio_list": [{"CUSTOM_NAME": n, "UNIQUE_ID": "id_" + n} for n in self.STORED]}) if api == ap.API_LIST else ""

    def get_volume(self):
        return 0, 10


class StreamTest(unittest.TestCase):
    def player(self, secs):
        d = tempfile.mkdtemp()
        w = wave.open(os.path.join(d, "hi_pat_1.wav"), "wb")
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(16000)
        w.writeframes(b"\1\2" * int(16000 * secs))
        w.close()
        p = ap.AudioPlayer(bank_dir=d, log=Mock(), tail=.1)
        p.hub = self.hub = Hub()
        p.start()
        self.assertTrue(p.ready.wait(5))
        return p

    def apis(self):
        return [c[1] for c in self.hub.calls if c[1] not in (ap.API_LIST, ap.API_SET_MODE)]

    def test_a_sound_asked_for_when_the_sentence_is_over_is_not_dropped(self):
        """The card sentence, as long as it may be, and "thank you" LOOK_S later (greet.py): neither is lost."""
        from greet import Greet
        p = self.player(Greet.LOOK_S - 1.0)
        p.tail = 1.5                                                   # as on the robot
        p.play("hi_pat_1")
        time.sleep(Greet.LOOK_S)
        p.play("hi_pat_1")
        time.sleep(p.max_age)
        self.assertEqual(p.status()["dropped"], 0)
        self.assertEqual(self.apis().count(ap.API_MEGA_ENTER), 2)

    def done(self, p, limit=5.):
        t = time.monotonic() + limit
        time.sleep(.05)
        while time.monotonic() < t and (p.status()["busy"] or p.status()["queued"]):
            time.sleep(.01)

    def test_announcement(self):
        """In place of the music, at full volume, louder than it was recorded; the volume is as before afterwards. Kept nowhere."""
        p = self.player(3.)
        vol = [4]
        self.hub.get_volume = lambda: (0, vol[-1])
        self.hub.set_volume = vol.append
        p.play("hi_pat_1")
        time.sleep(.3)
        b = io.BytesIO()
        w = wave.open(b, "wb")
        w.setnchannels(1), w.setsampwidth(2), w.setframerate(16000)
        t = ap.__dict__.get("np") or __import__("numpy")
        quiet = (600 * t.sin(t.arange(8000) / 5.)).astype(t.int16)
        w.writeframes(quiet.tobytes())
        w.close()
        self.assertAlmostEqual(p.announce(b.getvalue()), .5, 1)
        self.done(p)
        self.assertEqual(vol, [4, 10, 4])
        sent = [c[2]["block_content"] for c in self.hub.calls if c[1] == ap.API_MEGA_CHUNK][-1]
        x = t.frombuffer(wave.open(io.BytesIO(base64.b64decode(sent))).readframes(10 ** 6), t.int16)
        self.assertGreater(abs(x).max(), 15000)
        self.assertEqual((p.status()["failed"], p.status()["last"]), (0, "announcement"))

    def test_own_sounds_are_streamed_to_the_end(self):
        p = self.player(.6)
        self.assertTrue(p.play("hi_pat_1"))                              # the robot itself has never heard of it
        time.sleep(.2)
        self.assertTrue(p.status()["playing"])                        # the ears are shut meanwhile
        self.done(p)
        self.assertEqual((self.apis()[0], self.apis()[-1]), (ap.API_MEGA_ENTER, ap.API_MEGA_EXIT))
        self.assertGreater(self.hub.calls[-1][0] - [c[0] for c in self.hub.calls if c[1] == ap.API_MEGA_ENTER][0], .6)
        self.assertNotIn(ap.API_PLAY, self.apis())
        self.assertFalse(p.status()["playing"])

    def test_an_old_error_is_over_when_it_speaks_again(self):
        p = self.player(.1)
        self.hub.slow, self.hub.late = ap.API_MEGA_ENTER, 9
        p.play("hi_pat_1")
        self.done(p)
        self.assertIn("3104", p.status()["error"])
        self.hub.late = 0
        p.play("hi_pat_1")
        self.done(p)
        self.assertEqual(p.status()["error"], "")

    def test_stop_ends_it_and_the_next_one_plays(self):
        p = self.player(4.)
        p.play("hi_pat_1")
        time.sleep(.3)
        p.play("hi_pat_1")                                               # waiting: goes too
        t = time.monotonic()
        p.stop()
        self.done(p)
        self.assertLess(time.monotonic() - t, 1.)
        self.assertEqual(self.apis().count(ap.API_MEGA_ENTER), 1)
        p.play("hi_pat_1")
        time.sleep(.3)
        self.assertEqual(self.apis().count(ap.API_MEGA_ENTER), 2)
        p.stop()

    def test_start_and_end_get_a_second_try(self):
        for api in (ap.API_MEGA_ENTER, ap.API_MEGA_EXIT):
            p = self.player(.2)
            self.hub.late, self.hub.slow = 1, api
            p.play("hi_pat_1")
            self.done(p)
            self.assertEqual((p.status()["failed"], self.apis().count(api)), (0, 2))
            self.assertIn(ap.API_MEGA_CHUNK, self.apis())

    def heard(self):
        """What the robot plays: a block, when all of its pieces are there. -> seconds of every block"""
        out, got = [], {}
        for _, api, q in self.hub.calls:
            if api == ap.API_MEGA_ENTER:
                got = {}
            elif api == ap.API_MEGA_CHUNK:
                got[q["current_block_index"]] = q["block_content"]
                if len(got) == q["total_block_number"]:
                    w = wave.open(io.BytesIO(base64.b64decode("".join(got[k] for k in sorted(got)))))
                    out.append(round(w.getnframes() / w.getframerate(), 1))
                    got = {}
        return out

    def test_music_is_one_piece_as_long_as_the_dance(self):
        """2026-12-28: it announced 52 pieces, sent the last one after a minute, and it plays only when all are there: a silent party."""
        p = self.player(.4)
        self.hub.late, self.hub.slow = 1, ap.API_MEGA_CHUNK               # one gets no answer
        p.music("hi_pat_1", 60.)
        time.sleep(1.)                                                   # longer than the clip
        self.assertTrue(p.status()["playing"])
        self.assertEqual(self.heard()[:1], [60.])
        self.assertLess(max(c[2]["total_block_number"] for c in self.hub.calls if c[1] == ap.API_MEGA_CHUNK), 8)      # 0.1-0.2 s each
        t = time.monotonic()
        p.stop()
        p.play("hi_pat_1")                                               # the happy sound after it
        self.done(p)
        self.assertLess(time.monotonic() - t, 2.)
        self.assertEqual((self.apis().count(ap.API_MEGA_ENTER), p.status()["last"], p.status()["error"]), (2, "hi_pat_1", ""))

    def test_the_second_dance_has_its_own_music(self):
        p = self.player(.4)
        p.music("hi_pat_1", 60.)
        time.sleep(.3)
        p.stop()
        p.music("hi_pat_1", 30.)
        time.sleep(.5)
        self.assertEqual(self.heard(), [60., 30.])
        p.stop()
        self.done(p)

    def test_stop_while_the_robot_does_not_answer(self):
        p = self.player(.4)
        self.hub.late, self.hub.slow = 1, ap.API_MEGA_CHUNK
        with unittest.mock.patch.object(self.hub, "call", side_effect=lambda api, q, wait=None, f=self.hub.call: (time.sleep(.3) if api == ap.API_MEGA_CHUNK else None, f(api, q))[1]):
            p.music("hi_pat_1", 60.)
            time.sleep(.1)
            p.stop()
            self.done(p)
        self.assertEqual((self.apis().count(ap.API_MEGA_CHUNK), self.apis()[-2:], p.status()["error"]), (1, [ap.API_MEGA_EXIT, ap.API_PAUSE], ""))

    def test_a_replaced_sound_is_gone(self):
        old = next(iter(ap.RETIRED))
        with unittest.mock.patch.object(Hub, "STORED", ("theirs", old)), unittest.mock.patch.object(ap, "RETIRED", {old, "hi_pat_1"}):      # a file of it and a copy on the robot
            p = self.player(.2)
        self.assertEqual(p.status()["names"], ["theirs"])
        self.assertNotIn(ap.API_UPLOAD, self.apis())

    def test_ours_need_no_place_on_the_robot(self):
        p = self.player(.2)
        self.assertEqual(p.status()["names"], ["hi_pat_1", "theirs"])
        self.assertNotIn(ap.API_UPLOAD, self.apis())

    def test_a_sound_only_the_robot_has(self):
        p = self.player(.2)
        self.assertFalse(p.play("nobody_has_this"))
        p.play("theirs")
        self.done(p)
        self.assertEqual(self.apis(), [ap.API_PLAY])


if __name__ == "__main__":
    unittest.main()
