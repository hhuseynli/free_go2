#!/usr/bin/env python3
"""
Makes a spoken recording sound like a robot, with cuts. Used on the PC to make the files in this folder, not on the robot.

    python3 robot_voice.py in.wav out.wav [--strength 1.0] [--seed 1] [--clear 0.2 0.8]      16 kHz mono in and out

1. one flat pitch: the phase of every short piece is thrown away, one pulse per piece is left
2. a metal tail: two short echoes, and a small part of the clean voice, so that the words stay clear
3. coarse steps in time and loudness, as from an old chip
4. cuts: a syllable starts twice (stutter), or the voice drops out for a moment
--clear: from, to in seconds: a name that must be understood. More of the clean voice there, and no cuts.
The same file and seed always give the same result.
"""
import argparse
import wave

import numpy as np
from scipy.signal import butter, sosfiltfilt

FS = 16000
PITCH = 100              # Hz, his one note


def flat(x, pitch=PITCH, win=512):
    hop = FS // pitch
    w = np.hanning(win)
    y, norm = np.zeros(len(x) + 2 * win), np.zeros(len(x) + 2 * win)
    x = np.r_[np.zeros(win // 2), x, np.zeros(2 * win)]
    for i in range(0, len(y) - win, hop):
        q = np.fft.irfft(np.abs(np.fft.rfft(x[i:i + win] * w)))
        y[i:i + win] += np.fft.fftshift(q) * w
        norm[i:i + win] += w ** 2
    y = y / np.maximum(norm, .3)
    return y[win // 2:win // 2 + len(x) - win // 2 - 2 * win]


def like(y, x):
    """y as loud as x, all along."""
    env = lambda q: np.sqrt(np.convolve(q ** 2, np.ones(400) / 400, "same") + 1e-7)  # noqa: E731
    return y * env(x) / env(y)


def crush(x, bits, keep):
    n = 2 ** (bits - 1)
    return np.round(np.repeat(x[::keep], keep)[:len(x)] * n) / n


def loud_starts(x):
    """Where a syllable begins: the loudness jumps up."""
    e = np.sqrt(np.convolve(x ** 2, np.ones(320) / 320, "same"))[::80]
    up, out = e[6:] - e[:-6], []
    for i in np.argsort(-up):
        if up[i] < .12 * e.max():
            break
        if all(abs(i - k) > 26 for k in out):        # not two within 130 ms
            out.append(int(i))
    return sorted((i + 2) * 80 for i in out)


def cuts(x, strength, seed, clear=None):
    """Stutters at the start of syllables, drop-outs in the middle of others. Short fades: no clicks."""
    rng = np.random.default_rng(seed)
    a, b = [int(FS * t) for t in clear] if clear else (0, 0)
    starts = [s for s in loud_starts(x) if not a - 2600 < s < b]
    if not starts:
        return x
    n = max(1, int(round(len(starts) * .34 * strength)))
    twice = set(rng.permutation(starts)[:n].tolist())
    fade = np.linspace(0, 1, 32)

    def piece(a, b):
        q = x[a:b].copy()
        if len(q) > 64:
            q[:32] *= fade
            q[-32:] *= fade[::-1]
        return q
    out, last = [], 0
    for s in starts:
        if s in twice:
            d = int(rng.integers(900, 1300))          # 56-81 ms, said again after a short gap
            out += [piece(last, s)]
            for _ in range(int(rng.integers(1, 3))):
                out += [piece(s, s + d), np.zeros(int(rng.integers(320, 560)))]
            last = s
        elif rng.random() < .6 * strength:
            a = s + int(rng.integers(1500, 2100))     # the syllable is already understood by now
            if a + 500 < len(x):
                out += [piece(last, a), np.zeros(480)]
                last = a + 480                        # 30 ms are gone
    return np.concatenate(out + [piece(last, len(x))])


def robot(x, strength=1.0, seed=1, clear=None):
    x = np.asarray(x, float) / max(np.abs(x).max(), 1e-9)
    y = like(flat(x), x)
    fx = np.ones(len(x))
    if clear:
        fx[int(FS * clear[0]):int(FS * clear[1])] = .45
        fx = np.convolve(np.pad(fx, 400, "edge"), np.ones(801) / 801, "valid")
    clean = 1 - .75 * min(strength, 1.2) * fx
    y = (1 - clean) * y + clean * x
    for d, g in ((.011, .45), (.023, .28)):
        k = int(d * FS)
        y[k:] += g * strength * fx[k:] * y[:-k]
    y = y / np.abs(y).max()
    y = .55 * y + .45 * crush(y, 6, 3)
    y = cuts(y, strength, seed, clear)
    y = sosfiltfilt(butter(2, [220, 6500], "bandpass", fs=FS, output="sos"), y)      # below that his speaker only rattles
    y = np.tanh(1.8 * y / np.abs(y).max())
    y = y / np.abs(y).max() * .7
    return np.r_[np.zeros(1600), y, np.zeros(4800)]


def load(path):
    with wave.open(path) as w:
        assert (w.getframerate(), w.getnchannels(), w.getsampwidth()) == (FS, 1, 2), "16 kHz mono, please"
        return np.frombuffer(w.readframes(w.getnframes()), np.int16) / 32768.


def save(path, x):
    with wave.open(path, "wb") as w:
        w.setnchannels(1)
        w.setsampwidth(2)
        w.setframerate(FS)
        w.writeframes((x * 32767).astype(np.int16).tobytes())


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("src")
    ap.add_argument("dst")
    ap.add_argument("--strength", type=float, default=1.0)
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--clear", type=float, nargs=2)
    a = ap.parse_args()
    save(a.dst, robot(load(a.src), a.strength, a.seed, a.clear))
