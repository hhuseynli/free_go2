#!/usr/bin/env python3
"""Neo's ears: microphone -> somebody speaks -> speech-to-text -> what was said goes to wander.py (POST /api/voice).

Its own process, and it never moves the robot: wander.py decides what to do with the words.
Speech-to-text is GigaAM from the neptun-voice-assistant project (stt_server.py, on this computer, no cloud). Every
sentence is heard as "any language", Azerbaijani, Russian and English; neo.py picks the command from all four, so mixed
sentences work too. The sound is not saved and never leaves the robot; only sentences meant for Neo go to the log.

  python3 ears.py --list                 the microphones
  python3 ears.py --mic plughw:1,0       listen
  python3 ears.py --wav a.wav b.wav      try recordings (16 kHz mono); prints, sends nothing
"""
import argparse
import base64
import collections
import ctypes
import json
import os
import queue
import subprocess
import sys
import threading
import time
import urllib.request
import wave

import numpy as np

import neo

RATE, FRAME = 16000, 480                      # 30 ms
HERE = os.path.dirname(os.path.abspath(__file__))
BAND = slice(int(300 * FRAME / RATE), int(3400 * FRAME / RATE))
LANGS = (None, "az", "ru", "en")
KEYTERMS = ["Neo", "Нео"]


class Silero:
    """Tells voices from noises (Silero VAD, MIT licence): the dog's fans set off everything that goes by loudness, 71 times in
    30 minutes, and every time the speech-to-text was busy for seconds. models/silero_vad.onnx; onnxruntime comes with the speech-to-text."""
    SURE = .5

    def __init__(self, path=os.path.join(HERE, "models", "silero_vad.onnx"), run=None):
        self.run, self.p = run or self._load(path), 0.0
        self.rest, self.last = np.zeros(0, np.float32), np.zeros(64, np.float32)

    @staticmethod
    def _load(path):
        try:
            import onnxruntime
        except ImportError:
            sys.path.append(os.path.join(os.environ.get("STT_DIR") or os.path.expanduser("~/neptun/stt"), "pylib"))
            import onnxruntime
        o = onnxruntime.SessionOptions()
        o.intra_op_num_threads = o.inter_op_num_threads = 1
        net, state = onnxruntime.InferenceSession(path, providers=["CPUExecutionProvider"], sess_options=o), [np.zeros((2, 1, 128), np.float32)]

        def run(x):
            p, state[0] = net.run(None, {"input": x[None], "state": state[0], "sr": np.array(RATE, np.int64)})
            return float(np.squeeze(p))
        return run

    def is_speech(self, pcm, rate):
        self.rest = np.concatenate([self.rest, np.frombuffer(pcm, "<i2").astype(np.float32) / 32768])
        while len(self.rest) >= 512:                       # the net takes 32 ms at a time
            x, self.rest = self.rest[:512], self.rest[512:]
            self.p = self.run(np.concatenate([self.last, x]))
            self.last = x[-64:]
        return self.p > self.SURE


class Cutter:
    """Cuts the sound into sentences. feed(480 samples) -> a sentence (int16) or None."""
    START, WINDOW, END, BEFORE = 5, 10, 17, 14    # frames: spoken of the last ones to begin, silent to end, kept from before
    MIN, MAX = 6, 300                             # frames with voice at least; the longest sentence, 9 s

    def __init__(self, min_rms=250.0, times=2.5, voice_band=False, vad=None):
        """voice_band: loudness only where voices are. The dog's own microphone sits next to his fans."""
        self.min_rms, self.times, self.voice_band = min_rms, times, voice_band
        self.levels = collections.deque(maxlen=100)      # 3 s: the quietest part of it is the room, the fans
        self.before = collections.deque(maxlen=self.BEFORE + self.WINDOW)
        self.voiced = collections.deque(maxlen=self.WINDOW)
        self.now, self.n, self.quiet = None, 0, 0
        self.sure = vad is not None                       # a detector that can do without loudness
        self.vad = vad
        if self.sure:
            return
        try:
            import webrtcvad
            self.vad = webrtcvad.Vad(2)
        except ImportError:                               # works without it, but wakes up for more noises
            self.vad = None

    def _speech(self, x):
        if self.sure:
            return self.vad.is_speech(x.tobytes(), RATE)
        if self.voice_band:
            f = np.abs(np.fft.rfft(x * np.hanning(len(x))))[BAND]
            level = float(np.sqrt(np.sum(f ** 2) * 2 / (len(x) ** 2 * .375)))
        else:
            level = float(np.sqrt(np.mean(x.astype(np.float32) ** 2)))
        self.levels.append(level)
        floor = float(np.percentile(self.levels, 15))
        return level > max(self.min_rms, self.times * floor) and (self.vad is None or self.vad.is_speech(x.tobytes(), RATE))

    def feed(self, x):
        yes = self._speech(x)
        if self.now is None:
            self.before.append(x)
            self.voiced.append(yes)
            if sum(self.voiced) >= self.START:
                self.now, self.n, self.quiet = list(self.before), sum(self.voiced), 0
                self.before.clear()
                self.voiced.clear()
            return None
        self.now.append(x)
        self.n += yes
        self.quiet = 0 if yes else self.quiet + 1
        if self.quiet < self.END and len(self.now) < self.MAX:
            return None
        out, n, self.now = self.now, self.n, None
        return np.concatenate(out) if n >= self.MIN else None


def post(url, body, timeout):
    req = urllib.request.Request(url, json.dumps(body).encode(), {"Content-Type": "application/json"})
    with urllib.request.urlopen(req, timeout=timeout) as r:
        return json.loads(r.read())


class Ears:
    def __init__(self, stt, wander, log=print, post=post, timeout=20.0):
        self.stt, self.wander, self.log, self.post, self.timeout = stt, wander, log, post, timeout
        self.called_until = 0.0

    def hear(self, pcm, called=None):
        """One sentence (int16) -> what it may be, the best guess first. called: it is meant for Neo, with or without the name."""
        called = time.monotonic() < self.called_until if called is None else called
        pcm = np.concatenate([np.zeros(RATE // 5, np.int16), pcm, np.zeros(RATE // 4, np.int16)])      # very short words get lost without
        body = {"pcm": base64.b64encode(pcm.astype("<i2").tobytes()).decode(), "keyterms": KEYTERMS, "keyterm_score": 4, "keyterm_first_score": 1}
        texts = []
        for i, lang in enumerate(LANGS):
            text = (self.post(self.stt + "/stt", dict(body, language=lang), self.timeout).get("text") or "").strip()
            if text:
                texts.append(text)
                if neo.certain(text, called):
                    return [text]                         # word for word a command: no need to listen again
                if len(text.split()) > 9 and not neo.parse(text)[1]:
                    break                                 # people talking to each other
            elif i and not texts:
                break                                     # twice nothing: a noise, no words
        return texts

    def said(self, pcm):
        t = time.monotonic()
        texts = self.hear(pcm)
        called = t < self.called_until
        cmd, to_me = neo.parse(texts, called) if texts else (None, False)
        if not to_me:
            return None
        # only commands are written down, never what else people say
        self.log("[ears] %s (%.1f s speech, %.1f s to understand)" % (" / ".join(texts) + " -> " + cmd if cmd else "his name, listening", len(pcm) / RATE, time.monotonic() - t))
        self.called_until = 0.0 if cmd else time.monotonic() + neo.LISTEN_S
        if self.wander:
            res = self.post(self.wander + "/api/voice", {"texts": texts}, 5.0)
            if res.get("error"):
                self.log("[ears] cannot: " + res["error"])
        return cmd or "call"


def microphone(dev):
    """Endless 30 ms pieces; None after a break. Comes back by itself when the microphone was unplugged."""
    while True:
        p = subprocess.Popen(["arecord", "-q", "-D", dev, "-f", "S16_LE", "-r", str(RATE), "-c", "1", "-t", "raw"], stdout=subprocess.PIPE)
        try:
            while True:
                b = p.stdout.read(FRAME * 2)
                if len(b) < FRAME * 2:
                    break
                yield np.frombuffer(b, "<i2")
        finally:
            p.kill()
            p.wait()
        print("[ears] no sound from %s - trying again in 3 s" % dev, flush=True)
        yield None
        time.sleep(3.0)


class Opus:
    """Packets of the dog's microphone (Opus, 48 kHz stereo, 20 ms) -> 16 kHz mono. The library is part of Ubuntu."""

    def __init__(self):
        self.lib = ctypes.CDLL("libopus.so.0")
        self.lib.opus_decoder_create.restype = ctypes.c_void_p
        self.lib.opus_decode.argtypes = [ctypes.c_void_p, ctypes.c_char_p, ctypes.c_int32, ctypes.c_void_p, ctypes.c_int, ctypes.c_int]
        err = ctypes.c_int()
        self.dec, self.buf = self.lib.opus_decoder_create(RATE, 1, ctypes.byref(err)), (ctypes.c_int16 * 1920)()
        if err.value:
            raise OSError("opus: error %d" % err.value)

    def __call__(self, packet):
        n = self.lib.opus_decode(self.dec, packet, len(packet), self.buf, 1920, 0)
        return np.array(self.buf[:n], np.int16) if n > 0 else None


def dog_microphone(iface, packets=None):
    """The microphone in the Go2's head, topic rt/audiosender. Only listens. Same form as microphone()."""
    if packets is None:
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize, ChannelSubscriber
        from unitree_sdk2py.idl.unitree_go.msg.dds_ import AudioData_
        packets = queue.Queue(100)

        def got(m):
            try:
                packets.put_nowait(bytes(m.data))
            except queue.Full:
                pass
        ChannelFactoryInitialize(0, iface)
        sub = ChannelSubscriber("rt/audiosender", AudioData_)
        sub.Init(got, 50)
    opus, rest = Opus(), np.zeros(0, np.int16)
    while True:
        try:
            x = opus(packets.get(timeout=3.0))
        except queue.Empty:
            print("[ears] no sound from the dog's microphone", flush=True)
            yield None
            continue
        if x is None:
            continue
        rest = np.concatenate([rest, x])
        while len(rest) >= FRAME:
            yield rest[:FRAME]
            rest = rest[FRAME:]


def read_wav(path):
    with wave.open(path) as w:
        if (w.getframerate(), w.getsampwidth(), w.getnchannels()) != (RATE, 2, 1):
            raise ValueError("%s: need 16 kHz, 16 bit, mono" % path)
        return np.frombuffer(w.readframes(w.getnframes()), "<i2")


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mic", default="default", help="dog: the one in the Go2's head; else an ALSA name, see --list")
    ap.add_argument("--iface", default="eth0")
    ap.add_argument("--stt", default="http://127.0.0.1:8769")
    ap.add_argument("--wander", default="http://127.0.0.1:8080")
    ap.add_argument("--min-rms", type=float, default=250.0, help="quieter than this is never speech (0-32767)")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--wav", nargs="+")
    a = ap.parse_args()
    if a.list:
        return subprocess.call(["arecord", "-l"])
    if a.wav:
        ears = Ears(a.stt, None)
        for f in a.wav:
            ears.called_until = 0.0
            print(f, "->", ears.said(read_wav(f)))
        return 0
    ears, todo = Ears(a.stt, a.wander, log=lambda m: print(time.strftime("%H:%M:%S"), m, flush=True)), queue.Queue(2)

    def work():
        while True:
            pcm = todo.get()
            try:
                ears.said(pcm)
            except (OSError, ValueError) as e:            # speech-to-text or wander.py is not running (yet)
                ears.log("[ears] %s" % e)
    threading.Thread(target=work, daemon=True).start()
    own = [0.0]                                           # Neo makes a sound itself: until then it does not listen

    def noise():
        while True:
            try:
                if post(a.wander + "/api/status_short", {}, 1.0).get("playing"):
                    own[0] = time.monotonic() + 0.8
            except (OSError, ValueError):
                pass
            time.sleep(0.3)
    threading.Thread(target=noise, daemon=True).start()
    dog = a.mic == "dog"

    vad = None
    if dog:
        try:
            vad = Silero()
        except Exception as e:  # noqa: BLE001  without it: by loudness, worse
            ears.log("[ears] no voice detector: %s" % e)

    def cutter():
        return Cutter(120.0, 1.6, True, vad) if dog else Cutter(a.min_rms)      # measured with his fans on and commands mixed in
    cut = cutter()
    ears.log("[ears] listening on %s%s" % (a.mic, "" if cut.vad else " (no voice detector: by loudness only)"))
    for x in dog_microphone(a.iface) if dog else microphone(a.mic):
        if x is None or time.monotonic() < own[0]:
            cut = cutter() if x is None or cut.now is not None else cut
            continue
        pcm = cut.feed(x)
        if pcm is None:
            continue
        while True:                                       # behind: drop the oldest, what was said last counts
            try:
                todo.put_nowait(pcm)
                break
            except queue.Full:
                try:
                    todo.get_nowait()
                except queue.Empty:
                    pass
    return 0


if __name__ == "__main__":
    sys.exit(main())
