"""Multiplayer through the MODv website instead of straight between computers.

WebRelaySocket looks like the non-blocking UDP socket vASW used before:
sendto() queues a packet and recvfrom() returns the next one received, or
raises BlockingIOError. A background thread swaps them with the website a few
times a second. Everyone in the same room gets every packet; vASW already
ignores the ones that aren't for it. See docs/website_multiplayer.md.
"""
import json
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from collections import deque

POLL_SECONDS = 0.5  # the game state changes once a second, so twice a second is plenty
RETRY_SECONDS = 2.0
BUSY_GIVE_UP = 3  # "too many requests" this many times in a row: stop using the website
GIVE_UP_SECONDS = 20.0  # never reached the website in this long: give up
MAX_PACKET_BYTES = 256 * 1024
MAX_BODY_BYTES = 900 * 1024


class RelayRefused(Exception):
    pass


class WebRelaySocket:
    def __init__(self, url, token, room, sender_id, describe, version="", context=None):
        parts = urllib.parse.urlsplit(url)
        if parts.scheme != "https" and parts.hostname not in ("localhost", "127.0.0.1"):
            raise ValueError("the relay address must start with https, so the token stays secret")
        self.url = url
        self.token = token
        self.room = room
        self.sender_id = sender_id
        self.describe = describe  # () -> {"callsign", "role"}, read every exchange
        self.version = version
        self.context = context
        self.outgoing = []
        self.incoming = deque()
        self.lock = threading.Lock()
        self.since = None
        self.connected = False
        self.failed = None  # why it gave up, for the player
        self.host_taken = None  # callsign of the player who already hosts this room
        self.last_ok = 0.0
        self.last_error = ""
        self.closed = False
        self.busy_count = 0
        self.started = time.time()
        self.thread = threading.Thread(target=self._run, name="vASW web relay", daemon=True)
        self.thread.start()

    # --- the socket bits vASW uses ---
    def sendto(self, data, _address=None):
        if self.closed:
            raise OSError("relay closed")
        if len(data) > MAX_PACKET_BYTES:
            raise OSError(f"packet too big for the relay ({len(data)} bytes)")
        with self.lock:
            # The same packet goes to several addresses over UDP; the relay sends it to everyone once.
            if data not in self.outgoing:
                self.outgoing.append(data)
        return len(data)

    def recvfrom(self, _size=65535):
        with self.lock:
            if not self.incoming:
                raise BlockingIOError()
            return self.incoming.popleft()

    def close(self):
        self.closed = True

    # --- the exchange ---
    def _take_outgoing(self):
        with self.lock:
            batch, size = [], 0
            while self.outgoing and size + len(self.outgoing[0]) <= MAX_BODY_BYTES:
                data = self.outgoing.pop(0)
                size += len(data)
                batch.append(data)
            return batch

    def _exchange(self, batch):
        packets = []
        for data in batch:
            try:
                packets.append(json.loads(data.decode("utf-8")))
            except (UnicodeDecodeError, ValueError):
                continue
        me = self.describe()
        body = {
            "room": self.room,
            "id": self.sender_id,
            "callsign": me.get("callsign", ""),
            "role": me.get("role", "JOIN"),
            "since": self.since,
            "packets": packets,
        }
        request = urllib.request.Request(self.url, data=json.dumps(body).encode("utf-8"), method="POST", headers={
            "Content-Type": "application/json",
            "User-Agent": f"vASW/{self.version}",
            "Authorization": f"Bearer {self.token}",
        })
        with urllib.request.urlopen(request, timeout=8, context=self.context) as response:
            return json.loads(response.read().decode("utf-8") or "{}")

    def _take_reply(self, reply):
        if not isinstance(reply, dict):
            return
        seq = reply.get("seq")
        if isinstance(seq, int):
            self.since = seq
        taken = reply.get("hostTaken")
        self.host_taken = str(taken.get("callsign") or "another player") if isinstance(taken, dict) else None
        with self.lock:
            for item in reply.get("packets") or []:
                if not isinstance(item, dict) or item.get("from") == self.sender_id:
                    continue
                packet = item.get("packet")
                if isinstance(packet, dict):
                    self.incoming.append((json.dumps(packet).encode("utf-8"), ("web:" + str(item.get("from", "")), 0)))
            while len(self.incoming) > 2000:
                self.incoming.popleft()

    def _sleep(self, seconds):
        end = time.time() + seconds
        while not self.closed and time.time() < end:
            time.sleep(min(0.25, end - time.time()))

    def _run(self):
        batch = []
        while not self.closed:
            began = time.time()
            batch = batch or self._take_outgoing()
            try:
                self._take_reply(self._exchange(batch))
                batch = []
                self.connected = True
                self.busy_count = 0
                self.last_ok = time.time()
                wait = POLL_SECONDS
            except urllib.error.HTTPError as exc:
                self.last_error = f"HTTP {exc.code}"
                batch = []  # don't send a refused packet again
                if exc.code in (401, 403):
                    self.failed = "the website refused this token for multiplayer"
                elif exc.code == 404:
                    self.failed = "the website has no multiplayer relay yet"
                elif exc.code == 413:
                    wait = POLL_SECONDS
                    continue
                elif exc.code == 429:
                    # Wait as long as the website asks (else 5, 10, 20 s). Never keep knocking:
                    # the website may block this computer for its ship and sub feeds too.
                    self.busy_count += 1
                    if self.busy_count >= BUSY_GIVE_UP:
                        self.failed = "the website is limiting multiplayer requests"
                    else:
                        try:
                            wait = float(exc.headers.get("Retry-After", ""))
                        except (TypeError, ValueError, AttributeError):
                            wait = 5.0 * 2 ** (self.busy_count - 1)
                        wait = max(2.0, min(wait, 300.0))
                        self.last_error = f"HTTP 429, waiting {int(wait)} s"
                        self._sleep(wait)
                        continue
                if self.failed:
                    self.closed = True
                    return
                wait = RETRY_SECONDS
            except Exception as exc:
                self.last_error = str(exc) or type(exc).__name__
                if not self.connected and time.time() - self.started > GIVE_UP_SECONDS:
                    self.failed = "can't reach the website"
                    self.closed = True
                    return
                self.connected = self.connected and time.time() - self.last_ok < 10.0
                wait = RETRY_SECONDS
            time.sleep(max(0.0, wait - (time.time() - began)))
