import threading
import time
import unittest

import nowait


class NoWaitTest(unittest.TestCase):
    def test_a_trick_does_not_hold_up_the_loop(self):
        sent, over, said = [], threading.Event(), []

        def hello():
            sent.append("hello")
            over.wait(3)
            return nowait.TIMEOUT

        def stop():
            sent.append("stop")
            over.wait(3)
            return 0
        t = time.monotonic()
        self.assertEqual(nowait.call(hello, wait=.05, log=said.append), 0)
        self.assertEqual(nowait.call(stop, wait=.05, log=said.append), 0)          # goes out while the trick is still on
        self.assertEqual(sent, ["hello", "stop"])
        self.assertLess(time.monotonic() - t, 1.)
        over.set()
        time.sleep(.1)
        self.assertEqual(said, [])                                                 # no answer in time is not a refusal

    def test_refusals(self):
        self.assertEqual(nowait.call(lambda: 0), 0)
        self.assertEqual(nowait.call(lambda: 3203), 3203)
        self.assertEqual(nowait.call(lambda: nowait.TIMEOUT), 0)
        self.assertEqual(nowait.call(lambda: 1 / 0), -1)
        said = []

        def late():
            time.sleep(.1)
            return 3203
        self.assertEqual(nowait.call(late, wait=.02, log=said.append), 0)
        time.sleep(.25)
        self.assertEqual(len(said), 1)


if __name__ == "__main__":
    unittest.main()
