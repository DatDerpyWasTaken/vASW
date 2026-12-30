"""The RAF Poseidon add-on's side of launching sonobuoys: what is in its launchers, and its release buttons.

The aircraft posts to /p8 on the cockpit feed's server (tactical_feed.py). The server's
threads only store the post and read the reply; everything else happens on vASW's main
loop. docs/p8_cockpit_link.md describes the messages.
"""
import json
import time
import uuid

FRESH_SECONDS = 10.0
MOST_AT_ONCE = 5  # a bigger jump in the release count is not a button being pressed
LIMITS = {"mc": 1, "loaded": 30, "ack": 2 ** 31, "rel": 2 ** 31, "torp": 2 ** 31}


class P8Link:
    def __init__(self, clock=time.monotonic):
        self.clock = clock
        self.sid = uuid.uuid4().hex[:12]
        self.p8 = False
        self.draws = False  # does vASW show falling buoys in the simulator?
        self.torpedoes = 0  # to launch now; set by releases()
        self.used = self.done = 0
        self.post = None  # (when it came, what it said)
        self.seen = self.looked = self.base = self.torp_base = None

    # --- the server's threads ---
    def take(self, raw):
        """Store a post. False if it makes no sense."""
        try:
            said = json.loads(raw)
        except (ValueError, RecursionError):
            return False
        if not isinstance(said, dict) or said.get("v") != 1 or not isinstance(said.get("sid"), str) or len(said["sid"]) > 64:
            return False
        said.setdefault("torp", 0)  # older aircraft don't send it
        if any(type(said.get(name)) is not int or not 0 <= said[name] <= most for name, most in LIMITS.items()):
            return False
        self.post = (self.clock(), said)
        return True

    def reply(self):
        return json.dumps({"v": 1, "sid": self.sid, "p8": self.p8, "used": self.used, "done": self.done, "draws": self.draws}).encode()

    # --- the main loop ---
    def linked(self):
        """Is our aircraft a P8 whose cockpit is talking to us?"""
        return self.p8 and self.post is not None and self.clock() - self.post[0] < FRESH_SECONDS

    def multi_crew(self):
        return self.linked() and self.post[1]["mc"] == 1

    def left(self):
        said = self.post[1]
        waiting = max(0, self.used - said["ack"]) if said["sid"] == self.sid else 0
        return max(0, said["loaded"] - waiting)

    def can_launch(self):
        return not self.multi_crew() or self.left() > 0

    def spend(self):
        """We launched a sonobuoy, so the aircraft takes one out of a launcher."""
        if self.multi_crew():
            self.used += 1

    def releases(self, p8):
        """Call every frame. How many times RELEASE was pressed since the last call; call handled() after.

        Torpedoes let go from the cockpit are put in self.torpedoes."""
        now, self.p8 = self.clock(), p8
        idle = self.looked is None or now - self.looked > FRESH_SECONDS
        self.looked, self.torpedoes = now, 0
        if self.post is None or self.post is self.seen:
            return 0
        post, before = self.post, self.seen
        self.seen = post
        # Never act on a count from before we were listening.
        heard = before is not None and not idle and post[0] - before[0] <= FRESH_SECONDS

        def steps(now_at, base):
            return now_at - base if heard and 0 < now_at - base <= MOST_AT_ONCE else 0
        pressed, torp = post[1]["rel"], post[1]["torp"]
        count = steps(pressed, self.base) if self.multi_crew() else 0
        self.torpedoes = steps(torp, self.torp_base) if self.linked() else 0
        self.base, self.torp_base = pressed, torp
        self.done = pressed - count
        return count

    def handled(self):
        """One of those presses has been launched or refused."""
        self.done += 1
