"""Greets the people he knows by name: "Salam, ... bey!". The sentence is spoken once by the speech program on the robot
(~/neo_tts, the male Azerbaijani voice), made to sound like his other sounds, and kept beside the faces. No network, no motion."""
import hashlib
import json
import os
import subprocess
import sys
import threading
import time
import urllib.request

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
TTS = os.path.expanduser("~/neo_tts")
PORT = 8768


def key(call):
    """Name of the sound: no name in it, because the names of sounds are in the status."""
    return "hello_" + hashlib.sha256(" ".join(call.split()).encode()).hexdigest()[:12]


def speak(texts, folder=TTS, port=PORT):
    """The speech program runs only for these sentences: it would keep 50 MB otherwise. -> [samples -1..1 at 16 kHz]"""
    p = subprocess.Popen(["nice", "-n", "15", os.path.join(folder, "inflect_tts"), "--model-dir", os.path.join(folder, "model"), "--decoder",
                          os.path.join(folder, "model", "onnx", "decode.int8.onnx"), "--threads", "2", "--speed", "0.85", "--host", "127.0.0.1", "--port", str(port)],
                         cwd=folder, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
    url, out = "http://127.0.0.1:%d" % port, []
    try:
        for _ in range(60):
            try:
                urllib.request.urlopen(url + "/health", timeout=1).read()
                break
            except OSError:
                if p.poll() is not None:
                    raise RuntimeError("the speech program does not start")
                time.sleep(.25)
        for t in texts:
            q = urllib.request.Request(url + "/tts", json.dumps({"text": t, "lang": "az"}).encode(), {"Content-Type": "application/json"})
            out.append(np.frombuffer(urllib.request.urlopen(q, timeout=30).read(), np.int16) / 32768.0)
    finally:
        p.terminate()
        p.wait(5)
    return out


class Hellos:
    def __init__(self, folder, audio, log=print, speak=speak):
        self.folder, self.audio, self.log, self.speak = folder, audio, log, speak
        self.calls, self.wake, self.failed = [], threading.Event(), ""
        threading.Thread(target=self._run, name="hellos", daemon=True).start()

    def path(self, call):
        return os.path.join(self.folder, key(call) + ".wav")

    def want(self, calls):
        """The people he knows now, as he should call them. Makes what is missing, deletes what nobody needs any more."""
        self.calls = [" ".join(c.split()) for c in calls]
        self.wake.set()

    def ready(self, call):
        return os.path.exists(self.path(call))

    def once(self):
        calls = list(self.calls)
        os.makedirs(self.folder, mode=0o700, exist_ok=True)
        keep = {key(c) + ".wav" for c in calls}
        for f in os.listdir(self.folder):
            if f not in keep:
                os.remove(os.path.join(self.folder, f))
                self.audio.files.pop(f[:-4], None)
        todo = [c for c in calls if not self.ready(c)]
        if todo:
            sys.path.insert(0, os.path.join(HERE, "sounds"))
            import robot_voice
            sys.path.pop(0)
            for c, x in zip(todo, self.speak(["Salam, %s!" % c for c in todo])):
                if len(x) < 4000:
                    raise RuntimeError("nothing was spoken")
                tmp = self.path(c) + ".tmp"
                robot_voice.save(tmp, robot_voice.robot(x))
                os.chmod(tmp, 0o600)
                os.replace(tmp, self.path(c))
            self.log("Greetings by name: %d new" % len(todo))
        for c in calls:
            self.audio.files[key(c)] = self.path(c)
        self.failed = ""

    def _run(self):
        while True:
            self.wake.wait()
            self.wake.clear()
            try:
                self.once()
            except Exception as e:  # noqa: BLE001  without it: the usual greeting
                self.failed = str(e)
                self.log("Greetings by name: %r" % e)
