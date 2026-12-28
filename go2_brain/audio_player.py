#!/usr/bin/env python3
"""
Go2 built-in speaker player. Audio only: this module never moves the robot.

Everything goes over DDS to the Go2 "audiohub" service (tested on our Go2 EDU, 2026-12-21):
  - stored clips: upload once (2001), then play by id (1002); play mode set to "no_cycle" so a
    clip plays once (the robot's default looped it forever)
  - megaphone: 4001 enter, 4003 WAV chunks, 4002 exit; the robot plays while chunks arrive and
    stores nothing. Used for speech.
  - volume: VuiClient SetVolume/GetVolume (0-10)
  - player state: rt/audiohub/player/state (JSON string, ~4 Hz)

AudioPlayer runs its own thread and owns the DDS client. play()/say() only queue a request and
return at once, so the 10 Hz control loop never waits on audio. Requests older than max_age are
dropped instead of played late.

Sound bank: a folder of WAV files. On start, every file whose name (without .wav) is not yet a
stored clip on the robot is uploaded. Then play("bark_hello") plays bank file bark_hello.wav.
A changed file with the same name is NOT uploaded again: give it a new name.

CLI (on the Jetson; the start scripts set LD_LIBRARY_PATH):
    python3 audio_player.py --list
    python3 audio_player.py --bank sounds --volume 5 --play bark_hello
    python3 audio_player.py --say hello.wav
    python3 audio_player.py --dry-run --bank sounds --play bark_hello     # no DDS, logs only
"""
import argparse
import base64
import hashlib
import io
import json
import os
import queue
import threading
import time
import wave

SERVICE = "audiohub"
API_VERSION = "1.0.0.1"
API_LIST, API_PLAY, API_PAUSE = 1001, 1002, 1003
API_SET_MODE, API_GET_MODE = 1007, 1010
API_UPLOAD = 2001
API_MEGA_ENTER, API_MEGA_EXIT, API_MEGA_CHUNK = 4001, 4002, 4003
APIS = (API_LIST, API_PLAY, API_PAUSE, API_SET_MODE, API_GET_MODE, API_UPLOAD,
        API_MEGA_ENTER, API_MEGA_EXIT, API_MEGA_CHUNK)
STATE_TOPIC = "rt/audiohub/player/state"
RETIRED = {"hi_neo"}      # replaced sounds: the robot keeps them for ever, and an old file may still lie here ("sigalla" is "sigallayin" since 2026-12-24)
# The robot's own player stops a stored clip after 0.3-1 s or is barely heard, at volume 6 and 10 (14 of 14, heard with its microphone, 2026-12-23).
# Streamed, every sound came out in full (13 of 13). 16 kHz in few big pieces starts 1 s after the command instead of 2.2 s.
# Measured with its microphone on 2026-12-28: it begins to play when ALL the pieces that were announced have come, about 0.1 s after the last one; every piece takes
# 0.1-0.2 s, whether 60000 or 600000 characters; a new block cuts off the one that plays at its first piece; pieces sent side by side get no answer and nothing plays;
# one piece missing and it is silent, sent again 2 s later it plays. 40 s of music in one block: heard after 0.6 s, to the end, without a gap.
SAY_RATE, SAY_CHUNK = 16000, 600000
PATIENCE_S, TRIES = 1.5, 3      # s for an answer, then the same again, so many times in all
CHUNK = 16384          # base64 characters per request, as in unitree_webrtc_connect
RATE = 44100           # the rate the reference uploader converts to; others not tested yet


SOUNDS = ("play", "say", "music", "announce")
LOUDEST = 10                     # of 0-10
VOICE_RMS = 0.45                 # how loud a voice is made for an announcement, of full scale


def wav_bytes(path, rate=RATE, normalize_db=None):
    """Read a WAV and return (16-bit mono WAV bytes at `rate`, duration s).
    normalize_db: peak level in dBFS (e.g. -3), or None to keep the level."""
    import numpy as np
    w = wave.open(path)
    sr, ch, sw, n = w.getframerate(), w.getnchannels(), w.getsampwidth(), w.getnframes()
    raw = w.readframes(n)
    w.close()
    if sw == 2:
        x = np.frombuffer(raw, np.int16).astype(np.float32) / 32768.0
    elif sw == 4:
        x = np.frombuffer(raw, np.int32).astype(np.float32) / 2147483648.0
    elif sw == 1:
        x = (np.frombuffer(raw, np.uint8).astype(np.float32) - 128.0) / 128.0
    else:
        raise ValueError("unsupported sample width %d" % sw)
    if ch > 1:
        x = x.reshape(-1, ch).mean(1)
    if sr != rate:
        from math import gcd
        from scipy.signal import resample_poly
        g = gcd(rate, sr)
        x = resample_poly(x, rate // g, sr // g).astype(np.float32)
    if normalize_db is not None:
        x *= 10 ** (normalize_db / 20.0) / max(float(np.abs(x).max()), 1e-6)
    x = np.clip(x, -1.0, 1.0)
    buf = io.BytesIO()
    o = wave.open(buf, "wb")
    o.setnchannels(1)
    o.setsampwidth(2)
    o.setframerate(rate)
    o.writeframes((x * 32767).astype(np.int16).tobytes())
    o.close()
    return buf.getvalue(), len(x) / float(rate)


def louder(data):
    """WAV bytes of a voice from a phone -> the same, as loud as it goes: the quiet parts up, the peaks rounded instead of cut."""
    import numpy as np
    w = wave.open(io.BytesIO(data))
    rate, x = w.getframerate(), np.frombuffer(w.readframes(w.getnframes()), np.int16).astype(np.float32) / 32768.0
    w.close()
    n = max(1, rate // 50)
    k = len(x) // n
    if k:
        rms = np.sqrt((x[:k * n].reshape(k, n) ** 2).mean(1))
        voice = float(np.sqrt((rms[rms >= 0.3 * rms.max()] ** 2).mean()))           # without the pauses
        x = np.tanh(x * min(VOICE_RMS / max(voice, 1e-6), 30.0)) * 0.98
    buf = io.BytesIO()
    o = wave.open(buf, "wb")
    o.setnchannels(1)
    o.setsampwidth(2)
    o.setframerate(rate)
    o.writeframes((x * 32767).astype(np.int16).tobytes())
    o.close()
    return buf.getvalue()


def looped(data, secs, rate=SAY_RATE):
    """WAV bytes of wav_bytes() again and again, as one WAV of that length."""
    w = wave.open(io.BytesIO(data))
    raw = w.readframes(w.getnframes())
    w.close()
    n = max(2, int(secs * rate) * 2)
    buf = io.BytesIO()
    o = wave.open(buf, "wb")
    o.setnchannels(1)
    o.setsampwidth(2)
    o.setframerate(rate)
    o.writeframes((raw * (n // max(len(raw), 1) + 1))[:n])
    o.close()
    return buf.getvalue()


def _chunks(data, size=CHUNK):
    b64 = base64.b64encode(data).decode("ascii")
    return [b64[i:i + size] for i in range(0, len(b64), size)]


class _DryHub:
    """Stands in for the robot: logs requests, keeps a fake clip list."""

    def __init__(self, log):
        self.log, self.clips, self.volume = log, {}, 5

    def call(self, api, param, wait=None):
        p = json.loads(param)
        short = {k: (v if k != "block_content" else "<%d chars>" % len(v)) for k, v in p.items()}
        if api != API_MEGA_CHUNK and api != API_UPLOAD:
            self.log("[audio] dry run: api %d %s" % (api, short))
        if api == API_LIST:
            return 0, json.dumps({"audio_list": [{"UNIQUE_ID": u, "CUSTOM_NAME": n} for n, u in self.clips.items()]})
        if api == API_UPLOAD and p["current_block_index"] == p["total_block_number"]:
            self.clips[p["file_name"]] = "dry-" + p["file_md5"][:8]
            self.log("[audio] dry run: uploaded %s" % p["file_name"])
        return 0, ""

    def set_volume(self, v):
        self.volume = v
        return 0

    def get_volume(self):
        return 0, self.volume


class _SdkHub:
    """Real SDK2 RPC client for the audiohub service, plus VuiClient for volume."""

    def __init__(self, iface, timeout=5.0):
        from unitree_sdk2py.core.channel import ChannelFactoryInitialize
        from unitree_sdk2py.rpc.client import Client
        from unitree_sdk2py.go2.vui.vui_client import VuiClient
        ChannelFactoryInitialize(0, iface)   # does nothing if RobotIO already did it

        class _Hub(Client):
            def __init__(self):
                super().__init__(SERVICE, False)

            def Init(self):
                self._SetApiVerson(API_VERSION)
                for a in APIS:
                    self._RegistApi(a, 0)

        self.hub = _Hub()
        self.timeout = timeout
        self.hub.Init()
        self.vui = VuiClient()
        self.vui.SetTimeout(3.0)
        self.vui.Init()

    def call(self, api, param, wait=None):
        self.hub.SetTimeout(wait or self.timeout)
        return self.hub._Call(api, param)

    def set_volume(self, v):
        return self.vui.SetVolume(int(v))

    def get_volume(self):
        return self.vui.GetVolume()


class AudioPlayer:
    def __init__(self, iface="eth0", bank_dir=None, volume=None, log=print, dry_run=False,
                 rate=RATE, max_age=2.0, tail=1.5):
        self.iface, self.bank_dir, self.volume = iface, bank_dir, volume
        self.log, self.dry_run, self.rate, self.max_age = log, dry_run, rate, max_age
        self.tail = tail                # s after enter + audio length before leaving megaphone mode
        self.q = queue.Queue(maxsize=8)
        self.lock = threading.Lock()
        self.clips = {}                 # clip name -> robot unique_id
        self.ready = threading.Event()
        self.hub = None
        self._state = {}
        self._play_t = 0.0              # time of the last play command (audio thread only)
        self._clip_end = 0.0            # when the last clip should end, from its file length
        self.cut, self.cut_t = threading.Event(), 0.0       # stop(): ends the sound that is being streamed, and those asked for before
        self.begins = 0.0               # s until the last sound was sent
        self.files = {}                 # bank clip name -> its WAV here: streamed, not played from the robot
        self.durations = {}             # bank clip name -> length in s (from the local WAV)
        self._st = {"ok": False, "error": "", "last": "", "last_t": 0.0, "played": 0,
                    "dropped": 0, "failed": 0, "megaphone": False, "busy": False}
        self._thread = threading.Thread(target=self._run, name="audio", daemon=True)

    # ------------------------------------------------------------ for other threads
    def start(self):
        self._thread.start()
        return self

    def play(self, name):
        """Queue a stored clip by bank name. Returns False if the clip is unknown or the queue is full."""
        if self.status()["ok"] and name not in self.clips and name not in self.files:
            self.log("[audio] unknown clip: " + name)
            return False
        return self._put(("play", name))

    def say(self, wav_path):
        """Queue a WAV file for the megaphone (speech). Nothing is stored on the robot."""
        return self._put(("say", wav_path))

    def music(self, name, secs):
        """A bank clip again and again for so long, or until stop()."""
        if name not in self.files:
            return self.play(name)
        return self._put(("music", (name, float(secs))))

    def announce(self, wav):
        """A voice recorded in the app (WAV bytes), at full volume, in place of what plays now. Only in memory: it is stored nowhere."""
        data, dur = wav_bytes(io.BytesIO(wav), SAY_RATE)
        self.stop()
        return dur if self._put(("announce", (louder(data), dur))) else None

    def stop(self):
        self.cut_t = time.monotonic()
        self.cut.set()
        return self._put(("stop", None))

    def set_volume(self, v):
        """Chimes on the robot if the value changes. Normally pass volume= once at start instead."""
        return self._put(("volume", int(v)))

    def status(self):
        with self.lock:
            d = dict(self._st)
            # the robot's state topic sometimes says idle while the clip is still audible, so the
            # clip length from the bank file decides; the state only helps for unknown clips
            d["playing"] = d["megaphone"] or time.monotonic() < self._clip_end or bool(self._state.get("is_playing"))
            d["clip"] = self._state.get("current_audio_custom_name", "")
            d["clips"] = len(set(self.clips) | set(self.files))
            d["names"] = sorted(set(self.clips) | set(self.files))   # both are only ever replaced or grow at the start
            d["queued"] = self.q.qsize()
            return d

    def wait_idle(self, timeout=10.0):
        """For the CLI: wait until the queue is empty and nothing is playing."""
        t_end = time.monotonic() + timeout
        time.sleep(0.6)
        while time.monotonic() < t_end:
            st = self.status()
            if st["queued"] == 0 and not st["busy"] and not st["playing"] and not st["megaphone"]:
                return True
            time.sleep(0.1)
        return False

    def _put(self, req):
        try:
            self.q.put_nowait((time.monotonic(), req))
            return True
        except queue.Full:
            with self.lock:
                self._st["dropped"] += 1
            return False

    def _set(self, **kw):
        with self.lock:
            self._st.update(kw)

    # ------------------------------------------------------------ audio thread
    def _call(self, api, param=None, wait=None):
        code, data = self.hub.call(api, json.dumps(param or {}), wait)
        if code != 0:
            raise RuntimeError("audiohub api %d -> code %s" % (api, code))
        return data

    def _sure(self, api, param=None, end=False):
        """Now and then the robot does not answer, mostly while it moves: the same again. After stop() only what ends a sound (end)."""
        for k in range(1, TRIES + 1):
            try:
                return self._call(api, param, PATIENCE_S)
            except RuntimeError as e:
                if k == TRIES or self.cut.is_set() and not end:
                    raise
                self.log("[audio] %s, again" % e)

    def _connect(self):
        if self.dry_run:
            self.hub = _DryHub(self.log)
            return
        self.hub = _SdkHub(self.iface)
        from unitree_sdk2py.core.channel import ChannelSubscriber
        from unitree_sdk2py.idl.std_msgs.msg.dds_ import String_

        def on_state(m):
            try:
                d = json.loads(m.data)
            except ValueError:
                return
            with self.lock:
                self._state = d
        self._sub = ChannelSubscriber(STATE_TOPIC, String_)
        self._sub.Init(on_state, 10)

    def _list(self):
        data = json.loads(self._call(API_LIST) or "{}")
        out = {}
        for it in data.get("audio_list", []):
            out.setdefault(str(it.get("CUSTOM_NAME", "")), str(it.get("UNIQUE_ID", "")))
        return {n: i for n, i in out.items() if n not in RETIRED}

    def _upload(self, name, path):
        data, dur = wav_bytes(path, self.rate)
        md5 = hashlib.md5(data).hexdigest()
        parts = _chunks(data)
        for i, ch in enumerate(parts, 1):
            self._call(API_UPLOAD, {"file_name": name, "file_type": "wav", "file_size": len(data),
                                    "current_block_index": i, "total_block_number": len(parts),
                                    "block_content": ch, "current_block_size": len(ch),
                                    "file_md5": md5, "create_time": int(time.time() * 1000)})
        self.log("[audio] uploaded %s (%.1f s)" % (name, dur))

    def _sync_bank(self):
        self.clips = self._list()
        if self.bank_dir and os.path.isdir(self.bank_dir):
            for fn in os.listdir(self.bank_dir):
                name, ext = os.path.splitext(fn)
                if ext.lower() == ".wav" and name not in RETIRED:
                    try:
                        w = wave.open(os.path.join(self.bank_dir, fn))
                        self.durations[name] = w.getnframes() / float(w.getframerate())
                        self.files[name] = os.path.join(self.bank_dir, fn)
                        w.close()
                    except (wave.Error, OSError, EOFError):
                        pass
        if not self.bank_dir or not os.path.isdir(self.bank_dir):
            return
        for fn in sorted(os.listdir(self.bank_dir)):
            name, ext = os.path.splitext(fn)
            if ext.lower() != ".wav" or name in RETIRED or name in self.clips or name in self.files:         # ours are streamed: no need for them on the robot
                continue
            try:
                self._upload(name, os.path.join(self.bank_dir, fn))
            except Exception as e:  # noqa: BLE001
                self.log("[audio] upload failed %s: %s" % (fn, e))
        self.clips = self._list()

    def _wait_clip_end(self, limit=10.0):
        """The megaphone cuts off a playing clip, so speech waits for it. Bank clips: until the end
        computed from the file length (the robot's state topic can report idle too early, seen
        2026-12-21). Other clips: the state, with the first second after a play counted as playing
        because the state shows a new clip only ~0.25-0.4 s after the command."""
        t_end = time.monotonic() + limit
        while time.monotonic() < t_end:
            with self.lock:
                playing = bool(self._state.get("is_playing"))
            now = time.monotonic()
            if now >= self._clip_end and not playing and now - self._play_t > 1.0:
                return
            time.sleep(0.05)

    def _say(self, path, secs=None):
        """Streams a WAV to its end or until stop(). secs: again and again for so long."""
        data, dur = path if isinstance(path, tuple) else wav_bytes(path, SAY_RATE, normalize_db=-3.0)
        if secs is not None:
            data, dur = looped(data, secs), secs
        parts = _chunks(data, SAY_CHUNK)
        tw = time.monotonic()
        self._wait_clip_end()
        if time.monotonic() - tw > 0.1:
            self.log("[audio] speech waited %.1f s for a clip to end" % (time.monotonic() - tw))
        self._set(megaphone=True)
        t0 = time.monotonic()
        try:
            self._sure(API_MEGA_ENTER)
            for i, ch in enumerate(parts, 1):
                if self.cut.is_set():
                    break
                self._sure(API_MEGA_CHUNK, {"current_block_size": len(ch), "block_content": ch,
                                            "current_block_index": i, "total_block_number": len(parts)})
            # it begins when the last piece is there; leaving megaphone mode stops playback, so wait for the audio length plus a tail (0.5 s cut the end off)
            self.begins = time.monotonic() - t0
            self.cut.wait(max(0.0, dur + self.tail))
        except RuntimeError:
            if not self.cut.is_set():                      # stopped while it did not answer: no fault
                raise
        finally:
            try:
                self._sure(API_MEGA_EXIT, end=True)           # or it stays in this mode
            finally:
                self._set(megaphone=False)
        return time.monotonic() - t0, dur

    def _setup(self):
        if self.hub is None:
            self._connect()
        self._call(API_SET_MODE, {"play_mode": "no_cycle"})
        if self.volume is not None:
            self._volume_once(self.volume)
        self._sync_bank()

    def _volume_once(self, v):
        """Every SetVolume makes the robot chime, even to the same value: set only if it differs."""
        code, cur = self.hub.get_volume()
        if code == 0 and cur == int(v):
            return
        self.hub.set_volume(int(v))
        self.log("[audio] volume %s -> %d" % (cur, int(v)))

    def _run(self):
        # keep retrying: one timeout at boot (e.g. another client busy) must not leave the robot mute
        wait = 2.0
        while True:
            try:
                self._setup()
                self._set(ok=True, error="")
                self.log("[audio] ready: %d sounds of ours, %d on the robot" % (len(self.files), len(self.clips)))
                self.ready.set()
                break
            except Exception as e:  # noqa: BLE001
                self._set(ok=False, error=str(e))
                self.log("[audio] not available (%s), retry in %.0f s" % (e, wait))
                self.ready.set()             # first attempt done; callers can read status()
                time.sleep(wait)
                wait = min(wait * 2, 30.0)

        while True:
            t, (kind, arg) = self.q.get()
            if kind in SOUNDS and time.monotonic() - t > self.max_age * (4 if kind in ("music", "announce") else 1):      # a dance goes on for longer: late is better than silent
                with self.lock:
                    self._st["dropped"] += 1
                continue
            self._set(busy=True)
            if kind in SOUNDS:
                self.cut.clear()
                if t <= self.cut_t:                       # stopped before its turn came
                    self._set(busy=False)
                    continue
            try:
                if kind == "play" and arg in self.files:
                    self._say(self.files[arg])
                elif kind == "play":
                    uid = self.clips.get(arg)
                    if uid is None:
                        raise RuntimeError("unknown clip " + arg)
                    self._call(API_PLAY, {"unique_id": uid})
                    self._play_t = time.monotonic()
                    if arg in self.durations:      # ~0.35 s from command to sound, measured
                        self._clip_end = self._play_t + 0.35 + self.durations[arg]
                elif kind == "music":
                    took, _ = self._say(self.files[arg[0]], arg[1])
                    self.log("[audio] music over: %s, all sent after %.1f s, over after %.1f s" % (arg[0], self.begins, took))
                    arg = arg[0]
                elif kind == "announce":
                    sound, arg = arg, "announcement"
                    code, was = self.hub.get_volume()
                    self._volume_once(LOUDEST)
                    try:
                        took, dur = self._say(sound)
                    finally:
                        if code == 0 and was != LOUDEST:
                            self._volume_once(was)
                    self.log("[audio] announcement over (%.1f s, all sent after %.1f s)" % (dur, self.begins))
                elif kind == "say":
                    took, dur = self._say(arg)
                    self.log("[audio] said %s (%.1f s audio, %.1f s total)" % (os.path.basename(arg), dur, took))
                elif kind == "stop":
                    try:
                        self._call(API_PAUSE, wait=PATIENCE_S)
                    except RuntimeError as e:                    # he often does not answer when nothing plays: no fault, the next sound comes all the same
                        self.log("[audio] stop: %s" % e)
                elif kind == "volume":
                    self._volume_once(arg)
                if kind in SOUNDS:
                    with self.lock:
                        self._st.update(last=str(arg), last_t=time.time(), error="")       # it speaks again
                        self._st["played"] += 1
            except Exception as e:  # noqa: BLE001
                with self.lock:
                    self._st["failed"] += 1
                    self._st["error"] = str(e)
                self.log("[audio] %s %s failed: %s" % (kind, arg, e))
            finally:
                self._set(busy=False)


def main(argv=None):
    ap = argparse.ArgumentParser(description="Go2 speaker player (audio only, no motion)")
    ap.add_argument("--iface", default="eth0")
    ap.add_argument("--bank", help="folder of WAV files to sync to the robot")
    ap.add_argument("--volume", type=int, help="set speaker volume 0-10")
    ap.add_argument("--list", action="store_true", help="list stored clips")
    ap.add_argument("--play", help="play a stored clip by name")
    ap.add_argument("--say", help="play a WAV file through the megaphone")
    ap.add_argument("--rate", type=int, default=RATE, help="sample rate sent to the robot")
    ap.add_argument("--tail", type=float, default=1.5, help="s to keep megaphone open after the audio length")
    ap.add_argument("--dry-run", action="store_true", help="no DDS, log requests only")
    a = ap.parse_args(argv)

    p = AudioPlayer(a.iface, a.bank, a.volume, dry_run=a.dry_run, rate=a.rate, tail=a.tail).start()
    t_end = time.monotonic() + 20.0
    while not p.status()["ok"] and time.monotonic() < t_end:   # covers the first retries
        time.sleep(0.2)
    if not p.status()["ok"]:
        return 1
    if a.list:
        for name, uid in sorted(p.clips.items()):
            print("%s\t%s" % (uid, name))
    t0 = time.monotonic()
    if a.play:                       # queued back to back, like the control loop would
        p.play(a.play)
    if a.say:
        p.say(a.say)
    if a.play or a.say:
        p.wait_idle(60)
        print("[audio] done in %.1f s" % (time.monotonic() - t0))
    print("[audio] status:", json.dumps(p.status()))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
