"""Read-only picture of the tactical map for cockpit displays (RAF Poseidon add-on).

vASW hands over a snapshot once a second and a background thread serves it as
JSON at http://127.0.0.1:8767/tactical. Only this computer can reach it, and it
only carries what vASW already shows the player: undetected contacts and their
names are never included.

The one thing it takes in is the aircraft's launcher report, POST /p8, which it
just hands to p8_link.py. Web pages are refused.
"""
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HOST = "127.0.0.1"
PORT = 8767
INTERVAL_SECONDS = 1.0
MAX_CONTACTS = 150
MAX_POST_BYTES = 2048


class _Server(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = False  # on Windows, reuse would let two programs share the port


class TacticalFeed:
    def __init__(self, port=PORT, enabled=True, p8_link=None):
        self.port = port
        self.body = b'{"v":1,"active":false}'
        self.next_update = 0.0
        self.warned = False
        self.server = None
        if not enabled:
            return
        feed = self

        class Handler(BaseHTTPRequestHandler):
            timeout = 5  # seconds for a request to arrive

            def do_GET(self):
                if self.path.split("?", 1)[0] != "/tactical":
                    self.send_error(404)
                    return
                self.answer(feed.body)

            def do_POST(self):
                self.close_connection = True
                if p8_link is None or self.path.split("?", 1)[0] != "/p8":
                    self.send_error(404)
                    return
                # A browser names the page a post comes from; "null" is a page that hides it.
                if self.headers.get("Origin", "").strip().lower().startswith(("http://", "https://", "null")):
                    self.send_error(403)
                    return
                length = self.headers.get("Content-Length", "")
                if not length.isdecimal():
                    self.send_error(411)
                    return
                if len(length) > 9 or int(length) > MAX_POST_BYTES:
                    self.send_error(413)
                    return
                if not p8_link.take(self.rfile.read(int(length))):
                    self.send_error(400)
                    return
                self.answer(p8_link.reply())

            def answer(self, body):
                self.send_response(200)
                self.send_header("Content-Type", "application/json")
                self.send_header("Content-Length", str(len(body)))
                self.send_header("Cache-Control", "no-store")
                self.send_header("Access-Control-Allow-Origin", "*")
                self.end_headers()
                self.wfile.write(body)

            def log_message(self, *_args):
                pass

        try:
            self.server = _Server((HOST, port), Handler)
            threading.Thread(target=self.server.serve_forever, name="vASW tactical feed", daemon=True).start()
            print(f"[TACTICAL] cockpit map feed on http://{HOST}:{port}/tactical")
        except OSError as exc:
            print(f"[TACTICAL] cockpit map feed is off: {exc}")

    def update(self, make_snapshot):
        """Call every frame; make_snapshot() only runs once a second."""
        now = time.time()
        if self.server is None or now < self.next_update:
            return
        self.next_update = now + INTERVAL_SECONDS
        try:
            snapshot = dict(make_snapshot(), v=1, time=now)
            self.body = json.dumps(snapshot, separators=(",", ":"), allow_nan=False).encode("utf-8")
            self.warned = False
        except Exception as exc:  # a display feed must never stop the game
            if not self.warned:
                print(f"[TACTICAL] cockpit map feed skipped an update: {exc!r}")
                self.warned = True


def _buoy(buoy, kind, to_latlon, lines_on):
    latitude, longitude = to_latlon(buoy.x, buoy.y)
    lines = []
    if lines_on and getattr(buoy, "bearing_lines_visible", True):
        for detection in getattr(buoy, "detections", []):
            if getattr(detection.get("contact"), "bearing_lines_hidden", False):
                continue
            lines.append([round(float(detection["bearing"]) % 360, 1), round(float(detection.get("uncert", 0)), 1)])
    return {
        "ch": str(buoy.channel), "kind": kind, "lat": round(latitude, 6), "lon": round(longitude, 6),
        "circle": bool(getattr(buoy, "range_circle", False)), "lines": lines,
    }


def build_snapshot(contacts, passive, active, manual_lines, torpedoes, *, to_latlon, is_visible, label_for,
                   target=None, lines_on=True, range_circle_nm=1.8):
    buoys = [_buoy(item, "DIFAR", to_latlon, lines_on) for item in passive]
    buoys += [_buoy(item, "DICASS", to_latlon, False) for item in active]
    shown = []
    for contact in contacts:
        if not is_visible(contact):
            continue
        shown.append({
            "track": getattr(contact, "track_number", 0), "label": str(label_for(contact)).split("\n")[:2],
            "lat": round(float(contact.contact_lat), 6), "lon": round(float(contact.contact_long), 6),
            "course": round(float(getattr(contact, "bearing", 0) or 0) % 360, 1),
            "id": str(getattr(contact, "identity_status", "P")),
            "type": str(getattr(contact, "classification_type", "Unknown")),
            "target": contact is target,
        })
        if len(shown) >= MAX_CONTACTS:
            break
    manual = []
    for item in manual_lines:
        if item.get("sono") in passive:
            latitude, longitude = to_latlon(item["sono"].x, item["sono"].y)
            manual.append([round(latitude, 6), round(longitude, 6), round(float(item.get("bearing", 0)) % 360, 1), round(float(item.get("freq", 0)))])
    weapons = []
    for torpedo in torpedoes:
        position = getattr(torpedo, "pos", None)
        if position is not None:
            latitude, longitude = to_latlon(position.x, position.y)
            weapons.append([round(latitude, 6), round(longitude, 6)])
    return {"active": True, "circle_nm": range_circle_nm, "buoys": buoys, "contacts": shown, "manual": manual, "torpedoes": weapons}
