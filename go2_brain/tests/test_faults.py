"""Error codes reach the app. No network, no robot."""
import unittest
from unittest.mock import Mock

import faults
import nowait
from tests.test_neo import Base


class TextTest(unittest.TestCase):
    def test_words_and_unknown_numbers(self):
        self.assertEqual(faults.go2(300, 0x10, "front right thigh"), ["Motor malfunction 300-10: Winding overheating (front right thigh)"])
        self.assertEqual(len(faults.go2(300, 0x14)), 2)
        self.assertIn("300-200: unknown code", faults.go2(300, 0x200)[0])
        self.assertIn("code 9999", faults.refused("hello", 9999))
        self.assertEqual(faults.active([0] * 12, 0, (0, "Diff:13mV")), {})
        self.assertEqual(faults.active(None, None, None), {})

    def test_a_late_refusal_is_not_lost(self):
        import time
        got = []

        def late():
            time.sleep(.1)
            return 3203
        self.assertEqual(nowait.call(late, wait=.02, log=lambda m: None, refused=got.append), 0)
        time.sleep(.3)
        self.assertEqual(got, [3203])


class AppTest(Base):
    def test_everything_shows_up_once(self):
        ctl, r = self.world()
        self.f, self.no = ([0] * 12, None, (0, "")), []
        r.faults = lambda: self.f

        def take():
            out, self.no = self.no, []
            return out
        r.take_refused = take
        texts = lambda: [a["text"] for a in ctl.alerts.list()]
        self.go(ctl, 5)
        self.assertEqual(texts(), [])
        self.f, self.no = ([0, 0x10] + [0] * 10, 2, (3, "Cell low")), [("stretch", 3203)]
        ctl.disp = Mock()
        ctl.disp.status.return_value = {"online": True, "device": {}, "failed": 1, "last": {"result": "exit_blocked"}}
        ctl.audio.status.return_value = {"names": [], "error": "no speaker"}
        self.go(ctl, 30)
        t = "\n".join(texts())
        for part in ("300-10: Winding overheating (front right thigh)", "400-2: Point cloud", "Battery alarm 3: Cell low", "'stretch': this robot does not know",
                     "exit_blocked", "Speaker: no speaker"):
            self.assertEqual(t.count(part), 1, part + "\n" + t)
        self.f = ([0] * 12, 0, (0, ""))
        self.go(ctl, 3)
        self.f = ([0, 0x10] + [0] * 10, 0, (0, ""))
        self.go(ctl, 3)
        self.assertEqual("\n".join(texts()).count("Winding overheating"), 2)          # came back: news again

    def test_stop_refused_while_lying_is_no_news(self):
        for stands, v, n in ((False, (0., 0., 0.), 0), (True, (0., 0., 0.), 0), (True, (.3, 0., 0.), 1), (True, None, 1)):
            ctl, r = self.world()
            ctl._stands, r.velocity = lambda: stands, lambda: v
            r.take_refused = Mock(side_effect=[[("stop", -1)]] + [[]] * 999)
            self.go(ctl, 3)
            self.assertEqual(sum("did not do 'stop'" in a["text"] for a in ctl.alerts.list()), n)

    def test_a_mistake_in_here_does_not_stop_the_robot(self):
        ctl, r = self.world()
        r.faults = lambda: (["x"] * 12, None, None)
        self.go(ctl, 5)
        self.assertIn("cannot be read", ctl.alerts.list()[0]["text"])


if __name__ == "__main__":
    unittest.main()
