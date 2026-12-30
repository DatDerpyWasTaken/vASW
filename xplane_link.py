"""The connection to the vASW plugin in X-Plane, over UDP on this computer.

The messages are described in docs/xplane.md. update() is called from the main
loop and never waits.
"""

import socket
import time

ADDRESS = ("127.0.0.1", 49755)
HELLO_EVERY = 1.0
SHIPS_EVERY = 0.2
LOST_AFTER = 3.0
MOST_BYTES = 8000
FEET = 3.280839895
KNOTS = 1.943844492


class Link:
    def __init__(self, address=ADDRESS):
        self.address = address
        self.sock = None
        self.heard = 0.0
        self.position = None  # {"lat", "lon", "height_ft", "above_ground_ft", "indicated_ft", "heading", "knots"}
        self.version = ""
        self.root = ""  # the X-Plane folder
        self.states = {}  # ship id -> "L" loading, "D" drawn, "F" failed
        self.seq = int(time.time()) % 1000000  # differs from the list of a vASW that ran before
        self.next_hello = 0.0
        self.next_ships = 0.0
        self.ships_sent = False

    def live(self):
        """Is the plugin answering?"""
        return time.time() - self.heard < LOST_AFTER

    def _send(self, text):
        try:
            if self.sock is None:
                sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
                sock.bind(("127.0.0.1", 0))
                sock.setblocking(False)
                sock.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 1 << 20)
                self.sock = sock
            self.sock.sendto(text.encode("utf-8"), self.address)
        except OSError:
            pass  # X-Plane isn't running

    def update(self):
        """Say hello now and then, and read what the plugin has sent."""
        now = time.time()
        if now >= self.next_hello:
            self.next_hello = now + HELLO_EVERY
            self._send("vASW1\tHELLO")
        states = None
        for _ in range(500 if self.sock is not None else 0):
            try:
                words = self.sock.recv(65536).decode("utf-8", "replace").split("\t")
            except BlockingIOError:
                break
            except OSError:  # Windows reports that nobody listens on the port
                continue
            if words[0] != "vASW1" or len(words) < 2:
                continue
            self.heard = now
            if words[1] == "POS" and len(words) == 11:
                try:
                    lat, lon, height, above, indicated, heading, speed = map(float, words[3:10])
                except ValueError:
                    continue
                self.position = {
                    "lat": lat, "lon": lon, "height_ft": height * FEET, "above_ground_ft": above * FEET,
                    "indicated_ft": indicated, "heading": heading % 360.0, "knots": speed * KNOTS,
                }
                self.version, self.root = words[2], words[10]
            elif words[1] == "STATE":
                states = states if states is not None else {}
                states.update((word[1:], word[0]) for word in words[2:] if word)
        if states is not None:
            self.states = {**self.states, **states} if self.ships_sent else states
        if not self.live():
            self.states = {}

    def send_ships(self, ships, force=False):
        """Everything that should be in the sea: (id, lat, lon, heading, course, knots, shape, parts)."""
        now = time.time()
        if not force and now < self.next_ships:
            return
        self.next_ships = now + SHIPS_EVERY
        self.seq += 1
        lines = [
            f"S\t{name}\t{lat:.8f}\t{lon:.8f}\t{heading % 360.0:.3f}\t{course % 360.0:.3f}\t"
            f"{min(200.0, max(0.0, knots)):.2f}\t"
            f"{shape.bow:.2f}\t{shape.x:.2f}\t{shape.z:.2f}\t{'|'.join(parts)}"
            for name, lat, lon, heading, course, knots, shape, parts in ships
        ]
        head = f"vASW1\tSHIPS\t{self.seq}\t{len(lines)}"
        message = head
        for line in lines:
            if len(message) + len(line) > MOST_BYTES and message != head:
                self._send(message)
                message = head
            message += "\n" + line
        self._send(message)
        self.ships_sent = bool(lines)
        names = {ship[0] for ship in ships}
        self.states = {name: state for name, state in self.states.items() if name in names}

    def clear_ships(self):
        """Take every ship out of X-Plane now."""
        if self.ships_sent:
            self.send_ships([], force=True)
            self.send_ships([], force=True)  # nothing repeats this one if it is lost
        self.states = {}

    def move_aircraft(self, lat, lon, height_ft, heading, knots):
        if not self.live():
            return False
        self._send(f"vASW1\tMOVE\t{lat:.8f}\t{lon:.8f}\t{height_ft / FEET:.3f}\t{heading % 360.0:.2f}\t{max(0.0, knots):.2f}")
        return True

    def close(self):
        if self.sock is not None:
            self._send("vASW1\tBYE")
            self.sock.close()
            self.sock = None
        self.heard, self.next_hello, self.states, self.ships_sent = 0.0, 0.0, {}, False
