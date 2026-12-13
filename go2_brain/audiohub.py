#!/usr/bin/env python3
"""
Go2 built-in speaker over DDS (NEO-T-37). Audio only: nothing here moves the robot.

The Go2 audio service answers SDK2 RPC requests on service "audiohub"
(DDS topic rt/api/audiohub/request). The Unitree app and unitree_webrtc_connect only relay to
this service. If it also answers the Jetson directly, announcements (PR #4) can play through the
robot's own speaker without WebRTC, its one-client limit, or an extra USB speaker.

Not verified on Go2 B yet. probe below checks it in two minutes, robot lying down.

API ids used here (audio only):
    1001 list stored audio      1002 play stored audio {"unique_id": ...}
    1003 pause                  1004 resume
Not exposed on purpose: 2001 upload, 4001/4002 megaphone. Upload stays a one-time job in the
Unitree app.

Pieces:
    AudioHub(transport)   list_audio(), play(unique_id), pause(), resume()
    SdkTransport          real SDK2 RPC client, imported lazily (needs unitree_sdk2py)
    DryRunTransport       prints requests, returns fixed replies; no DDS
    RobotSpeakerPlayer    player for announce.py (PR #4): maps an announcement's audio file
                          name or text to a stored unique_id and calls play()

CLI:
    python3 audiohub.py --dry-run --list
    python3 audiohub.py --iface eth0 --volume          # VuiClient GetVolume, read only
    python3 audiohub.py --iface eth0 --list            # 1001
    python3 audiohub.py --iface eth0 --play <unique_id>  # 1002, keep volume low first time
"""
import argparse
import json
import os
import sys

SERVICE = "audiohub"
API_VERSION = "1.0.0.1"   # same as the Go2 vui service; change with --api-version if refused

API_LIST = 1001
API_PLAY = 1002
API_PAUSE = 1003
API_RESUME = 1004
ALLOWED_APIS = (API_LIST, API_PLAY, API_PAUSE, API_RESUME)


class AudioHubError(RuntimeError):
    def __init__(self, api_id, code):
        super().__init__(f"audiohub api {api_id} returned code {code}")
        self.api_id = api_id
        self.code = code


def _pick(d, *keys):
    for k in keys:
        if k in d:
            return d[k]
        for kk in (k.upper(), k.lower()):
            if kk in d:
                return d[kk]
    return None


def parse_audio_list(data):
    """
    Turn a 1001 reply into [{"unique_id", "name"}]. Accepts the JSON string or a dict, with
    upper or lower case keys, as different firmware and relays print it.
    """
    if isinstance(data, (bytes, str)):
        data = json.loads(data or "{}")
    if isinstance(data, dict) and "data" in data and isinstance(data["data"], (str, dict)):
        inner = data["data"]
        data = json.loads(inner) if isinstance(inner, str) else inner
    items = data.get("audio_list", data.get("AUDIO_LIST", [])) if isinstance(data, dict) else data
    out = []
    for it in items or []:
        uid = _pick(it, "unique_id")
        if uid:
            out.append({"unique_id": str(uid), "name": str(_pick(it, "custom_name", "name") or "")})
    return out


class AudioHub:
    def __init__(self, transport):
        self.t = transport

    def _call(self, api_id, param=None):
        if api_id not in ALLOWED_APIS:
            raise ValueError(f"api {api_id} is not allowed here")
        code, data = self.t.call(api_id, json.dumps(param or {}))
        if code != 0:
            raise AudioHubError(api_id, code)
        return data

    def list_audio(self):
        return parse_audio_list(self._call(API_LIST))

    def play(self, unique_id):
        if not unique_id:
            raise ValueError("unique_id is empty")
        self._call(API_PLAY, {"unique_id": str(unique_id)})
        return True

    def pause(self):
        self._call(API_PAUSE)

    def resume(self):
        self._call(API_RESUME)


class DryRunTransport:
    def __init__(self, log=print, audio=None):
        self.log = log
        self.calls = []
        self.audio = audio if audio is not None else [{"UNIQUE_ID": "dry-1", "CUSTOM_NAME": "dry run clip"}]

    def call(self, api_id, param_json):
        self.calls.append((api_id, param_json))
        self.log(f"[audiohub] dry run: service={SERVICE} api={api_id} param={param_json}")
        if api_id == API_LIST:
            return 0, json.dumps({"audio_list": self.audio})
        return 0, "{}"


def make_sdk_transport(iface, api_version=API_VERSION, timeout=3.0):
    """Real SDK2 RPC client for service 'audiohub'. Imported lazily."""
    from unitree_sdk2py.core.channel import ChannelFactoryInitialize
    from unitree_sdk2py.rpc.client import Client

    ChannelFactoryInitialize(0, iface)

    class _AudioHubClient(Client):
        def __init__(self):
            super().__init__(SERVICE, False)

        def Init(self):
            self._SetApiVerson(api_version)
            for a in ALLOWED_APIS:
                self._RegistApi(a, 0)

        def call(self, api_id, param_json):
            return self._Call(api_id, param_json)

    c = _AudioHubClient()
    c.SetTimeout(timeout)
    c.Init()
    return c


def read_volume():
    """VuiClient GetVolume (read only). Returns (code, volume)."""
    from unitree_sdk2py.go2.vui.vui_client import VuiClient
    v = VuiClient()
    v.SetTimeout(3.0)
    v.Init()
    return v.GetVolume()


class RobotSpeakerPlayer:
    """
    Player for announce.py (PR #4). An announcement plays a stored clip on the robot speaker.

    audio_map: {"lunch.mp3": "<unique_id>", "Office closes in 15 minutes": "<unique_id>"}
               keys are the entry's file name (basename) or its text. Load it from a JSON file
               with load_audio_map(). Clips are uploaded once in the Unitree app; run
               `audiohub.py --list` to read their unique_id.
    """
    name = "robot"

    def __init__(self, hub, audio_map, log=print):
        self.hub = hub
        self.map = dict(audio_map)
        self.log = log

    def resolve(self, entry):
        f = getattr(entry, "file", None)
        if f and os.path.basename(f) in self.map:
            return self.map[os.path.basename(f)]
        text = getattr(entry, "text", "")
        return self.map.get(text)

    def play(self, entry):
        """Same contract as announce.py players: True means handled (do not retry this entry)."""
        label = entry.label() if hasattr(entry, "label") else str(entry)
        uid = self.resolve(entry)
        if not uid:
            self.log(f"[announce] no robot clip mapped for: {label}")
            return True
        try:
            self.hub.play(uid)
            self.log(f"[announce] robot speaker: {label}")
        except (AudioHubError, OSError, RuntimeError) as e:
            # RPC timeouts and refusals end up here; log once, do not retry every loop
            self.log(f"[announce] robot speaker failed: {e}")
        return True


def load_audio_map(path):
    with open(path, encoding="utf-8") as f:
        m = json.load(f)
    if not isinstance(m, dict):
        raise ValueError("audio map must be a JSON object")
    return {str(k): str(v) for k, v in m.items()}


def main(argv=None):
    ap = argparse.ArgumentParser(description="Go2 built-in speaker probe (audio only, no motion)")
    ap.add_argument("--iface", default="eth0")
    ap.add_argument("--api-version", default=API_VERSION)
    ap.add_argument("--dry-run", action="store_true", help="no DDS, print requests only")
    g = ap.add_mutually_exclusive_group(required=True)
    g.add_argument("--list", action="store_true", help="list stored clips (api 1001)")
    g.add_argument("--play", metavar="UNIQUE_ID", help="play a stored clip (api 1002)")
    g.add_argument("--volume", action="store_true", help="read speaker volume (VuiClient, read only)")
    args = ap.parse_args(argv)

    if args.dry_run:
        transport = DryRunTransport()
        if args.volume:
            print("[audiohub] dry run: would call VuiClient.GetVolume()")
            return 0
    else:
        transport = make_sdk_transport(args.iface, args.api_version)
        if args.volume:
            code, vol = read_volume()
            print(f"[audiohub] GetVolume code={code} volume={vol}")
            return 0 if code == 0 else 1

    hub = AudioHub(transport)
    try:
        if args.list:
            clips = hub.list_audio()
            for c in clips:
                print(f"{c['unique_id']}\t{c['name']}")
            print(f"[audiohub] {len(clips)} clip(s)")
        else:
            hub.play(args.play)
            print(f"[audiohub] play requested: {args.play}")
    except AudioHubError as e:
        print(f"[audiohub] {e}")
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
