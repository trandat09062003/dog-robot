"""
Free Vietnamese Speech-to-Text (STT) server for Robot Dog Smart Handle (INMP441 WAV).
Uses Google Web Speech API (vi-VN) via `SpeechRecognition` — no API key required.

Install dependency once:
    pip install SpeechRecognition

Run:
    python voice_stt_server.py
"""

from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import io
import json
import socket
import sys

try:
    import speech_recognition as sr
except ImportError:
    print("Missing dependency: SpeechRecognition")
    print("Install it with:  pip install SpeechRecognition")
    sys.exit(1)

PORT = 8000
RECOGNIZER = sr.Recognizer()


def get_lan_ip() -> str:
    try:
        s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        s.connect(("8.8.8.8", 80))
        ip = s.getsockname()[0]
        s.close()
        return ip
    except Exception:
        return "127.0.0.1"


class SttHandler(BaseHTTPRequestHandler):
    def _send_cors(self) -> None:
        self.send_header("Access-Control-Allow-Origin", "*")
        self.send_header("Access-Control-Allow-Methods", "GET, POST, OPTIONS")
        self.send_header("Access-Control-Allow-Headers", "Content-Type")

    def _send_json(self, code: int, payload: dict) -> None:
        body = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self._send_cors()
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_OPTIONS(self) -> None:
        self.send_response(204)
        self._send_cors()
        self.end_headers()

    def do_GET(self) -> None:
        if self.path.startswith("/health") or self.path == "/":
            self._send_json(200, {"ok": True, "engine": "google-vi-VN"})
        else:
            self._send_json(404, {"ok": False, "error": "Not found"})

    def do_POST(self) -> None:
        if not self.path.startswith("/stt"):
            self._send_json(404, {"ok": False, "error": "Use POST /stt"})
            return

        length = int(self.headers.get("Content-Length", "0"))
        if length < 44:
            self._send_json(400, {"ok": False, "error": "Empty WAV payload"})
            return

        wav_bytes = self.rfile.read(length)
        try:
            with sr.AudioFile(io.BytesIO(wav_bytes)) as source:
                audio_data = RECOGNIZER.record(source)
            text = RECOGNIZER.recognize_google(audio_data, language="vi-VN")
            print(f"[STT] -> \"{text}\"")
            self._send_json(200, {"ok": True, "text": text})
        except sr.UnknownValueError:
            print("[STT] -> (khong nghe ro)")
            self._send_json(200, {"ok": True, "text": ""})
        except sr.RequestError as e:
            print(f"[STT] Google API error: {e}")
            self._send_json(502, {"ok": False, "error": f"Google STT error: {e}"})
        except Exception as e:
            print(f"[STT] Error: {e}")
            self._send_json(500, {"ok": False, "error": str(e)})

    def log_message(self, fmt: str, *args) -> None:
        # Keep console output concise
        pass


if __name__ == "__main__":
    lan_ip = get_lan_ip()
    print("=" * 56)
    print("  ROBOT DOG VOICE STT SERVER (Vietnamese vi-VN - FREE)")
    print(f"  Paste this URL into Web UI:  http://{lan_ip}:{PORT}")
    print("=" * 56)
    server = ThreadingHTTPServer(("0.0.0.0", PORT), SttHandler)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\nStopped.")
