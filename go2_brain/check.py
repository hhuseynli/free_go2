#!/usr/bin/env python3
"""Is everything ready? Reads only, moves nothing.   python3 check.py [--stt http://pc:9000] [--iface eth0]"""
import argparse
import importlib
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
WANT = {"bark": "any answer", "hi": "meeting somebody", "happy": "after a card", "no": "cannot do it", "yes": "heard its name",
        "intro": "company introduction (about 15 s)", "party": "music for party mode", "yawn": "before a nap", "bye": "leaving the charger"}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--stt", default="")
    ap.add_argument("--iface", default="eth0")
    ap.add_argument("--dispenser-host", default="carddispenser.local")
    a = ap.parse_args()
    bad = 0

    def say(ok, name, more="", need=False):
        nonlocal bad
        bad += bool(need and not ok)
        print("%-5s %s%s" % ("ok" if ok else "MISS" if need else "--", name, ": " + str(more) if more != "" else ""))

    say(sys.version_info >= (3, 8), "Python", sys.version.split()[0], True)
    for m, why, need in (("numpy", "", True), ("cv2", "", True), ("scipy", "sounds", False), ("pyrealsense2", "depth camera", False),
                         ("apriltag", "docking", True), ("unitree_sdk2py", "robot", True), ("pywebpush", "alerts with the app closed", False)):
        try:
            v = getattr(importlib.import_module(m), "__version__", "")
            say(True, m, v, need)
        except Exception as e:  # noqa: BLE001
            say(False, m, (why + " · " if why else "") + str(e)[:80], need)
    p = lambda *q: os.path.join(HERE, *q)  # noqa: E731
    say(os.path.exists(p("models", "yolov8n-pose.engine")), "pose model", "without it Neo sees no people", True)
    names = any(os.path.exists(p("models", "yolov8n" + e)) for e in (".engine", ".onnx"))
    say(names, "object model", "" if names else "the app shows shapes without names: README, The phone app")
    faces_ok = all(os.path.exists(p("models", n)) for n in ("face_detection_yunet_2023mar.onnx", "face_recognition_sface_2021dec.onnx"))
    say(faces_ok, "face models", "" if faces_ok else "python3 faces.py --get-models")
    try:
        import faces
        say(True, "people enrolled", len(faces.Book().people))
    except Exception as e:  # noqa: BLE001
        say(False, "faces", e)
    names = sorted(f[:-4].lower() for f in os.listdir(p("sounds")) if f.lower().endswith(".wav")) if os.path.isdir(p("sounds")) else []
    for k, why in WANT.items():
        say(any(n.startswith(k) for n in names), "sound %s*.wav" % k, why)
    from dispenser import DispenserClient, DispenserError
    try:
        s = DispenserClient(a.dispenser_host).status()
        say(True, "card dispenser", "cards: %s" % ("yes" if s.get("cards_available") else "EMPTY"))
    except DispenserError as e:
        say(False, "card dispenser", e)
    from alerts import Links
    k = Links(a.stt, lambda *q: None, background=False)
    k.check()
    say(bool(k.state["internet"]), "internet")
    say(bool(k.state["stt"]), "speech server", a.stt or "not given (--stt)")
    print("\nReady." if not bad else "\n%d thing(s) missing that it cannot do without." % bad)
    return bad


if __name__ == "__main__":
    raise SystemExit(1 if main() else 0)
