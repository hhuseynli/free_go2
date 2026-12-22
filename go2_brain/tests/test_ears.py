"""Neo's ears: cutting sentences out of the sound, asking the speech-to-text, passing the words on. No microphone, no network."""
import unittest
from unittest.mock import patch

import numpy as np

import ears


def sound(*parts):
    """(seconds, loudness) -> 30 ms pieces."""
    g = np.random.default_rng(1)
    x = np.concatenate([g.normal(0, v, int(s * ears.RATE)) for s, v in parts]).astype(np.int16)
    return [x[i:i + ears.FRAME] for i in range(0, len(x) - ears.FRAME, ears.FRAME)]


class CutterTest(unittest.TestCase):
    def cut(self, *parts):
        c = ears.Cutter()
        c.vad = None                                       # by loudness, the same everywhere
        return [p for p in (c.feed(x) for x in sound(*parts)) if p is not None]

    def test_two_sentences(self):
        got = self.cut((1, 50), (1, 3000), (1, 50), (.5, 3000), (1, 50))
        self.assertEqual(len(got), 2)
        self.assertTrue(1.2 < len(got[0]) / ears.RATE < 2.4)               # with a bit from before and after

    def test_steady_noise_and_clicks_are_not_speech(self):
        self.assertEqual(self.cut((1, 50), (.09, 9000), (1, 50)), [])
        self.assertEqual(len(self.cut((6, 900))), 0)                       # a fan

    def test_speech_over_a_fan(self):
        self.assertEqual(len(self.cut((3, 900), (1, 5000), (1, 900))), 1)

    def test_never_longer_than_nine_seconds(self):
        self.assertTrue(all(len(p) <= ears.Cutter.MAX * ears.FRAME for p in self.cut((1, 50), (1, 3000), *[(.2, 200), (.4, 3000)] * 25)))


class EarsTest(unittest.TestCase):
    def ears(self, answers, reply=None):
        self.asked, self.sent = [], []

        def post(url, body, timeout):
            if url.endswith("/stt"):
                self.asked.append(body["language"])
                return {"text": answers.get(body["language"], "")}
            self.sent.append(body["texts"])
            return reply or {"ok": True}
        self.log = []
        return ears.Ears("stt", "wander", log=self.log.append, post=post)

    def test_a_clear_command_needs_one_pass(self):
        e = self.ears({None: "Neo, bura gəl."})
        self.assertEqual(e.said(np.zeros(16000, np.int16)), "come")
        self.assertEqual((self.asked, self.sent), ([None], [["Neo, bura gəl."]]))

    def test_unclear_all_languages(self):
        e = self.ears({"az": "Neo idisuda.", "ru": "Нео, иди сюда."})
        self.assertEqual(e.said(np.zeros(16000, np.int16)), "come")
        self.assertEqual(self.asked, [None, "az", "ru"])

    def test_talk_in_the_room_stays_there(self):
        e = self.ears({None: "The new model costs thirty thousand and it is really very fast."})
        self.assertIsNone(e.said(np.zeros(16000, np.int16)))
        self.assertEqual((self.asked, self.sent, self.log), ([None], [], []))          # not sent, not even in the log

    def test_name_first_then_the_command(self):
        with patch("time.monotonic", lambda: self.t):
            self.t, texts = 100., {None: "Neo."}
            e = self.ears(texts)
            self.assertEqual(e.said(np.zeros(16000, np.int16)), "call")
            self.t, texts[None] = 104., "bura gəl"
            self.assertEqual(e.said(np.zeros(16000, np.int16)), "come")
            self.t = 105.
            self.assertIsNone(e.said(np.zeros(16000, np.int16)))                       # once only


if __name__ == "__main__":
    unittest.main()
