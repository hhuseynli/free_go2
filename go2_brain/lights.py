"""The coloured light on Neo's head, for the party. Light only, never motion. Own thread: a slow answer must not hold up the control loop.

The Go2 takes it as call 1007 of its "vui" service: {"color", "time" in s, "flash_cycle" in ms, 499 up to the time}. It is not in Unitree's Python SDK;
found in github.com/legion1581/unitree_webrtc_connect. Our Go2 accepts it (2026-12-25). When the time is over it shows its own colour again."""
import json
import threading

COLOURS = ("white", "red", "yellow", "blue", "green", "cyan", "purple")
API = 1007


def message(colour, secs, flash=None):
    if colour not in COLOURS:
        raise ValueError("Unknown colour: %s" % colour)
    d = {"color": colour, "time": max(1, int(round(secs)))}
    if flash:
        d["flash_cycle"] = int(min(max(flash, 499), d["time"] * 1000))
    return d


class Lights:
    def __init__(self, call=None, log=print):
        """call(api, text) -> code. None: the real robot."""
        self.call, self.log = call, log
        self.next, self.wake, self.failed = None, threading.Event(), 0
        threading.Thread(target=self._run, daemon=True).start()

    def show(self, colour, secs, flash=None):
        """Returns at once. Only the newest colour counts."""
        self.next = message(colour, secs, flash)
        self.wake.set()

    def _connect(self):
        from unitree_sdk2py.go2.vui.vui_client import VuiClient
        c = VuiClient()
        c.SetTimeout(1.0)
        c.Init()
        c._RegistApi(API, 0)
        return lambda api, text: c._Call(api, text)[0]

    def _run(self):
        while True:
            self.wake.wait()
            self.wake.clear()
            d, self.next = self.next, None
            if d is None:
                continue
            try:
                self.call = self.call or self._connect()
                code = self.call(API, json.dumps(d))
            except Exception as e:  # noqa: BLE001
                code = str(e)
            self.failed = 0 if code == 0 else self.failed + 1
            if self.failed == 1:
                self.log("The robot did not accept the light (code %s)" % code)
