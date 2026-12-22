#!/usr/bin/env python3
"""
Speech to text for Neo. Runs on the office PC with the RTX card, not on the robot.

    pip install faster-whisper
    python3 stt_server.py                    # port 9000, model large-v3-turbo
    curl --data-binary @test.wav http://<pc>:9000/stt        # -> {"text": "...", "language": "en"}

It takes any audio a phone or a microphone sends (wav, webm, mp4) and keeps nothing.
"""
import argparse
import io
import json
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

LANGS = ("en", "ru", "az")
HINT = "Neo, come here. Neo, stretch. Neo, sit. Нео, иди сюда. Нео, стой. Neo, bura gəl. Neo, dayan."
MAX = 4_000_000


def make_reader(name, device):
    from faster_whisper import WhisperModel
    model = WhisperModel(name, device=device, compute_type="float16" if device == "cuda" else "int8")
    lock = threading.Lock()

    def read(data):
        with lock:
            kw = dict(beam_size=3, vad_filter=True, initial_prompt=HINT, condition_on_previous_text=False)
            segs, info = model.transcribe(io.BytesIO(data), **kw)
            lang = info.language
            if lang not in LANGS:                              # Azerbaijani is often taken for Turkish: only our languages count
                p = dict(info.all_language_probs or [])
                p["az"] = max(p.get("az", 0.0), p.get("tr", 0.0))
                lang = max(LANGS, key=lambda q: p.get(q, 0.0))
                segs, _ = model.transcribe(io.BytesIO(data), language=lang, **kw)
            # what it makes up from noise has a high no_speech_prob
            return " ".join(s.text.strip() for s in segs if s.no_speech_prob < 0.6).strip(), lang
    return read


def serve(read, port, host="0.0.0.0"):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _json(self, code, d):
            b = json.dumps(d).encode()
            self.send_response(code)
            self.send_header("Content-Type", "application/json")
            self.send_header("Content-Length", str(len(b)))
            self.end_headers()
            self.wfile.write(b)

        def do_GET(self):
            self._json(200, {"ok": True})

        def do_POST(self):
            n = int(self.headers.get("Content-Length", 0) or 0)
            if not 0 < n <= MAX:
                return self._json(413, {"error": "no audio or too long"})
            try:
                text, lang = read(self.rfile.read(n))
                self._json(200, {"text": text, "language": lang})
            except Exception as e:  # noqa: BLE001  one bad recording must not end the server
                self._json(400, {"error": repr(e)[:200]})

    srv = ThreadingHTTPServer((host, port), H)
    srv.daemon_threads = True
    return srv


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=9000)
    ap.add_argument("--model", default="large-v3-turbo")
    ap.add_argument("--device", default="cuda", choices=["cuda", "cpu"])
    a = ap.parse_args()
    s = serve(make_reader(a.model, a.device), a.port)
    print("Neo speech server on port", a.port, flush=True)
    s.serve_forever()
