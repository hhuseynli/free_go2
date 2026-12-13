import json
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
import audiohub as ah  # noqa: E402


class FakeTransport:
    def __init__(self, replies=None):
        self.calls = []
        self.replies = replies or {}

    def call(self, api_id, param_json):
        self.calls.append((api_id, json.loads(param_json)))
        return self.replies.get(api_id, (0, "{}"))


class Entry:
    def __init__(self, text="", file=None):
        self.text, self.file = text, file

    def label(self):
        return self.text or os.path.basename(self.file)


class ParseListTest(unittest.TestCase):
    def test_upper_case_keys(self):
        data = json.dumps({"audio_list": [{"UNIQUE_ID": "a1", "CUSTOM_NAME": "lunch"}]})
        self.assertEqual(ah.parse_audio_list(data), [{"unique_id": "a1", "name": "lunch"}])

    def test_wrapped_and_lower_case(self):
        inner = json.dumps({"audio_list": [{"unique_id": "b2", "custom_name": "close"}, {"x": 1}]})
        self.assertEqual(ah.parse_audio_list({"data": inner}), [{"unique_id": "b2", "name": "close"}])

    def test_empty(self):
        self.assertEqual(ah.parse_audio_list(""), [])
        self.assertEqual(ah.parse_audio_list("{}"), [])


class AudioHubTest(unittest.TestCase):
    def test_list_and_play_send_right_api(self):
        t = FakeTransport({ah.API_LIST: (0, json.dumps({"audio_list": [{"UNIQUE_ID": "u", "CUSTOM_NAME": "n"}]}))})
        hub = ah.AudioHub(t)
        self.assertEqual(hub.list_audio()[0]["unique_id"], "u")
        hub.play("u")
        self.assertEqual(t.calls, [(1001, {}), (1002, {"unique_id": "u"})])

    def test_error_code_raises(self):
        hub = ah.AudioHub(FakeTransport({ah.API_PLAY: (3102, "")}))
        with self.assertRaises(ah.AudioHubError) as cm:
            hub.play("u")
        self.assertEqual(cm.exception.code, 3102)

    def test_disallowed_api_refused(self):
        hub = ah.AudioHub(FakeTransport())
        for api in (2001, 4001, 4002, 1005):
            with self.assertRaises(ValueError):
                hub._call(api)

    def test_empty_id_refused(self):
        with self.assertRaises(ValueError):
            ah.AudioHub(FakeTransport()).play("")


class RobotSpeakerPlayerTest(unittest.TestCase):
    def setUp(self):
        self.t = FakeTransport()
        self.logs = []
        self.p = ah.RobotSpeakerPlayer(ah.AudioHub(self.t), {"lunch.mp3": "id-lunch", "Closing soon": "id-close"},
                                       log=self.logs.append)

    def test_maps_by_file_basename(self):
        self.assertTrue(self.p.play(Entry("Lunch", "/x/audio/lunch.mp3")))
        self.assertEqual(self.t.calls, [(1002, {"unique_id": "id-lunch"})])

    def test_maps_by_text(self):
        self.p.play(Entry("Closing soon"))
        self.assertEqual(self.t.calls[-1], (1002, {"unique_id": "id-close"}))

    def test_unmapped_is_handled_without_call(self):
        self.assertTrue(self.p.play(Entry("Unknown")))
        self.assertEqual(self.t.calls, [])
        self.assertIn("no robot clip", self.logs[-1])

    def test_failure_is_logged_not_raised(self):
        p = ah.RobotSpeakerPlayer(ah.AudioHub(FakeTransport({ah.API_PLAY: (3104, "")})), {"A": "x"},
                                  log=self.logs.append)
        self.assertTrue(p.play(Entry("A")))
        self.assertIn("failed", self.logs[-1])


class MapAndCliTest(unittest.TestCase):
    def test_load_audio_map(self):
        with tempfile.TemporaryDirectory() as d:
            path = os.path.join(d, "m.json")
            with open(path, "w") as f:
                json.dump({"lunch.mp3": "abc"}, f)
            self.assertEqual(ah.load_audio_map(path), {"lunch.mp3": "abc"})
            with open(path, "w") as f:
                json.dump(["bad"], f)
            with self.assertRaises(ValueError):
                ah.load_audio_map(path)

    def test_dry_run_cli_no_sdk(self):
        self.assertEqual(ah.main(["--dry-run", "--list"]), 0)
        self.assertEqual(ah.main(["--dry-run", "--play", "dry-1"]), 0)
        self.assertEqual(ah.main(["--dry-run", "--volume"]), 0)
        self.assertNotIn("unitree_sdk2py", sys.modules)

    def test_no_motion_imports(self):
        src = open(ah.__file__, encoding="utf-8").read()
        for bad in ("SportClient", "MotionSwitcher", "Move(", "rt/api/sport"):
            self.assertNotIn(bad, src)


if __name__ == "__main__":
    unittest.main()
