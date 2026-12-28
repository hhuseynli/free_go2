"""audio_player.py with a pretended robot: its own sounds are streamed, in full, and stop() ends them."""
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

    def call(self, api, param):
        self.calls.append((time.time(), api, json.loads(param)))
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
        t = time.time() + limit
        time.sleep(.05)
        while time.time() < t and (p.status()["busy"] or p.status()["queued"]):
            time.sleep(.01)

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
        t = time.time()
        p.stop()
        self.done(p)
        self.assertLess(time.time() - t, 1.)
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

    def test_music_goes_on_until_the_end_of_the_dance(self):
        """2026-12-28: one part without an answer and the party was silent. And the tune was over before the dance."""
        p = self.player(.4)
        self.hub.late, self.hub.slow = 1, ap.API_MEGA_CHUNK
        p.music("hi_pat_1", 60.)
        time.sleep(1.5)                                                  # longer than the clip
        self.assertTrue(p.status()["playing"])
        n = [c[2]["current_block_index"] for c in self.hub.calls if c[1] == ap.API_MEGA_CHUNK]
        self.assertEqual(n, list(range(1, len(n) + 1)))                  # one after the other, without a new beginning
        self.assertTrue(p.AHEAD_S / .4 - 1 <= len(n) <= (p.AHEAD_S + 2.) / .4 + 1, len(n))      # not all at once
        t = time.time()
        p.stop()
        p.play("hi_pat_1")                                               # the happy sound after it
        self.done(p)
        self.assertLess(time.time() - t, 2.)
        self.assertEqual((self.apis().count(ap.API_MEGA_ENTER), p.status()["last"], p.status()["error"]), (2, "hi_pat_1", ""))

    def test_music_begins_again_when_the_robot_does_not_answer(self):
        p = self.player(.4)
        self.hub.late, self.hub.slow = p.MISSED, ap.API_MEGA_CHUNK
        p.music("hi_pat_1", 3.)
        self.done(p, 8.)
        self.assertEqual((self.apis().count(ap.API_MEGA_ENTER), self.apis()[-1], p.status()["failed"]), (2, ap.API_MEGA_EXIT, 0))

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
