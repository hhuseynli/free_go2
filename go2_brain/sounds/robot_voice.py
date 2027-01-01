#!/usr/bin/env python3
"""
Makes a spoken recording sound like a robot, with cuts. Used on the PC to make the files in this folder, not on the robot.

    python3 robot_voice.py in.wav out.wav [--strength 0.45] [--stutter 1]      16 kHz mono in and out

1. one flat pitch: the phase of every short piece is thrown away, one pulse per piece is left; mixed with the clean voice
2. a metal tail: one short echo
3. coarse steps in time and loudness, as from an old chip
4. the first syllable starts twice; the rest is never cut
"""
import argparse
import wave

import numpy as np
from scipy.signal import butter, sosfiltfilt

FS = 16000
PITCH = 100              # Hz, his one note


def flat(x, pitch=PITCH, win=400):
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


def stutter(x, times):
    """The first syllable starts twice ("M-Men Neoyam"). Nothing is taken away, and no word after it is touched:
    cuts inside the words made him hard to understand in the room."""
    first = loud_starts(x)[:1]
    if not first or times < 1:
        return x
    s, d, fade = max(first[0] - 160, 0), 1120, np.linspace(0, 1, 48)      # 70 ms, then a gap of 45 ms
    q = x[s:s + d].copy()
    q[:48] *= fade
    q[-48:] *= fade[::-1]
    rest = x[s:].copy()
    rest[:48] *= fade
    return np.concatenate([x[:s]] + [q, np.zeros(720)] * times + [rest])


def robot(x, strength=.45, times=1):
    """strength: 0 the clean voice, 1 all robot."""
    x = np.asarray(x, float) / max(np.abs(x).max(), 1e-9)
    y = strength * like(flat(x), x) + (1 - strength) * x
    k = int(.009 * FS)
    y[k:] += .35 * strength * y[:-k]
    y = y / np.abs(y).max()
    y = (1 - .3 * strength) * y + .3 * strength * crush(y, 6, 2)
    y = stutter(y, times)
    y = sosfiltfilt(butter(2, [220, 6500], "bandpass", fs=FS, output="sos"), y)      # below that his speaker only rattles
    y = np.tanh(1.5 * y / np.abs(y).max())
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
    ap.add_argument("--strength", type=float, default=.45)
    ap.add_argument("--stutter", type=int, default=1)
    a = ap.parse_args()
    save(a.dst, robot(load(a.src), a.strength, a.stutter))
