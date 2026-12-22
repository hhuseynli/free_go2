#!/usr/bin/env python3
"""
A microphone on the robot -> text -> Neo. Own process on the Jetson; it can stop or fail without touching the robot.

    arecord -l                                                    # find the microphone
    python3 ears.py --stt http://<pc>:9000 --device plughw:2,0
    python3 ears.py --stt http://<pc>:9000 --wav test.wav         # from a file, for trying it out

Every piece of speech goes to stt_server.py, the words to wander.py (/api/voice). Nothing is recorded to disk.
While Neo itself makes a sound it does not listen.
"""
import argparse
import io
import json
import subprocess
import time
import urllib.request
import wave

import numpy as np

RATE, FRAME = 16000, 480          # 30 ms


def post(url, data, ctype="application/json", timeout=6.0):
    with urllib.request.urlopen(urllib.request.Request(url, data=data, headers={"Content-Type": ctype}), timeout=timeout) as r:
        return json.loads(r.read())


def to_wav(pcm):
    b = io.BytesIO()
    with wave.open(b, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(RATE)
        w.writeframes(np.asarray(pcm, np.int16).tobytes())
    return b.getvalue()


class Cutter:
    """Cuts the stream into pieces of speech by loudness over the background, which it follows by itself."""
    START, STOP = 4, 20           # frames: 0.12 s loud begins, 0.6 s quiet ends
    MAX, BEFORE = 200, 10         # at most 6 s; 0.3 s from before the beginning are kept
    OVER_DB = 9.0

    def __init__(self):
        self.floor = None
        self.reset()

    def reset(self):
        self.buf, self.on, self.loud, self.quiet = [], False, 0, 0

    def push(self, frame):
        """-> a finished piece (int16) or None"""
        db = 20 * np.log10(np.sqrt(np.mean(frame.astype(np.float32) ** 2)) + 1.0)
        if self.floor is None:
            self.floor = db
        self.floor += (db - self.floor) * (0.1 if db < self.floor else 0.002)
        loud = db > self.floor + self.OVER_DB
        self.buf.append(frame)
        if not self.on:
            self.buf = self.buf[-(self.BEFORE + self.START):]
            self.loud = self.loud + 1 if loud else 0
            if self.loud >= self.START:
                self.on, self.quiet = True, 0
            return None
        self.quiet = 0 if loud else self.quiet + 1
        if self.quiet >= self.STOP or len(self.buf) >= self.MAX:
            out = np.concatenate(self.buf)
            self.reset()
            return out
        return None


def frames(a):
    if a.wav:
        with wave.open(a.wav) as w:
            if (w.getframerate(), w.getnchannels(), w.getsampwidth()) != (RATE, 1, 2):
                raise SystemExit("needs 16 kHz, mono, 16 bit")
            pcm = np.frombuffer(w.readframes(w.getnframes()), np.int16)
        pcm = np.concatenate([pcm, np.zeros(RATE, np.int16)])
        for i in range(0, len(pcm) - FRAME + 1, FRAME):
            yield pcm[i:i + FRAME]
        return
    p = subprocess.Popen(["arecord", "-q", "-D", a.device, "-f", "S16_LE", "-r", str(RATE), "-c", "1", "-t", "raw"], stdout=subprocess.PIPE)
    try:
        while True:
            d = p.stdout.read(FRAME * 2)
            if len(d) < FRAME * 2:
                raise OSError("the microphone stopped")
            yield np.frombuffer(d, np.int16)
    finally:
        p.kill()


def listen(a, log=print):
    cut, mute_until, asked = Cutter(), 0.0, 0.0
    for f in frames(a):
        now = time.monotonic()
        if not a.wav and now - asked > 0.5:                 # does Neo bark itself?
            asked = now
            try:
                st = post(a.neo + "/api/status_short", b"{}", timeout=0.5)
                if st.get("playing"):
                    mute_until = now + 0.8
            except (OSError, ValueError):
                pass
        if now < mute_until:
            cut.reset()
            continue
        piece = cut.push(f)
        if piece is None:
            continue
        try:
            text = post(a.stt + "/stt", to_wav(piece), "audio/wav").get("text", "")
            if text:
                log(text, post(a.neo + "/api/voice", json.dumps({"text": text}).encode()).get("command"))
        except (OSError, ValueError) as e:                   # no network: go on listening
            log("not understood:", e)


def main():
    ap = argparse.ArgumentParser(description="Microphone -> speech server -> Neo")
    ap.add_argument("--stt", required=True)
    ap.add_argument("--neo", default="http://127.0.0.1:8080")
    ap.add_argument("--device", default="default")
    ap.add_argument("--wav")
    a = ap.parse_args()
    while True:
        try:
            listen(a, lambda *q: print(time.strftime("%H:%M:%S"), *q, flush=True))
        except OSError as e:
            print("microphone:", e, "- again in 5 s", flush=True)
        if a.wav:
            return
        time.sleep(5.0)


if __name__ == "__main__":
    main()
