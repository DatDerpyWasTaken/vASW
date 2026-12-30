"""Several players crewing one aircraft: who is in the crew, and where its aircraft is.

Players with MULTI-CREW on, flying as an aircraft under the same callsign in the same
game, are one crew. Only the sums are here; vASW.py does the rest. See docs/multicrew.md.
"""
import math

FOLLOW_SECONDS = 8.0  # how long to carry on from the last position a crewmate sent
SNAP_NM = 1.0  # further off than this: go straight there
CATCH_UP = 2.0  # how quickly a small difference is closed, per second


def key(player):
    """Players with the same key are in the same aircraft. None if this one isn't in a crew."""
    if not player.get("crew") or player.get("player_type", "Aircraft") != "Aircraft":
        return None
    return str(player.get("callsign", "")).strip().upper() or None


def aircraft(players):
    """One player for each aircraft: the one whose simulator flies it, if there is one."""
    chosen, crews = [], {}
    for player in players:
        crew = key(player)
        if crew is None:
            chosen.append(player)
        elif crew not in crews:
            crews[crew] = len(chosen)
            chosen.append(player)
        elif chosen[crews[crew]].get("follow") and not player.get("follow"):
            chosen[crews[crew]] = player
    return chosen


def groups(players):
    """Lists of players sharing an aircraft, in an order that doesn't change from call to call."""
    found = {}
    for player in sorted(players, key=lambda item: (str(item["callsign"]).upper(), str(item["id"]))):
        crew = key(player)
        found.setdefault(("crew", crew) if crew else ("one", player["id"]), []).append(player)
    return list(found.values())


def fields(source):
    """The crew part of a player's packet, checked."""
    def number(name):
        value = source.get(name)
        return float(value) if type(value) in (int, float) and math.isfinite(value) else None
    stores = source.get("p8")
    return {
        "crew": source.get("crew") is True, "follow": source.get("follow") is True, "auto": source.get("auto") is True,
        "height": number("height"), "sent": number("timestamp"), "p8": stores if type(stores) is int and 0 <= stores <= 30 else None,
    }


class Follow:
    """The aircraft's place between a crewmate's packets, without jumps."""

    def __init__(self):
        self.place = None  # (lat, lon) shown
        self.at = 0.0
        self.packet = None  # (whose, when sent) of the last one
        self.delay = 0.0  # their clock to ours, for the quickest packets

    def age(self, peer, now):
        """Seconds since the aircraft was there. Packets come in bunches, so go by when they were sent."""
        if peer.get("sent") is None:
            return now - peer["last_seen"]
        if (peer["id"], peer["sent"]) != self.packet:
            delay = now - peer["sent"]
            if self.packet is None or self.packet[0] != peer["id"] or delay < self.delay or delay - self.delay > FOLLOW_SECONDS:
                self.delay = delay
            self.packet = (peer["id"], peer["sent"])
        return now - peer["sent"] - self.delay

    def update(self, peer, now, destination):
        """(lat, lon) now. destination(lat, lon, bearing, nm) gives a place."""
        speed = max(0.0, peer["speed"]) / 3600.0
        goal = destination(peer["lat"], peer["lon"], peer["hdg"], speed * max(0.0, min(FOLLOW_SECONDS, self.age(peer, now))))
        elapsed, self.at = max(0.0, now - self.at), now
        if self.place is None or now - peer["last_seen"] > FOLLOW_SECONDS:
            self.place = goal
            return goal
        # Fly on at the aircraft's speed, and close what is left of the difference.
        moved = destination(*self.place, peer["hdg"], speed * min(elapsed, 1.0))
        north, east = goal[0] - moved[0], goal[1] - moved[1]
        if abs(east) > 180 or math.hypot(north, east * math.cos(math.radians(goal[0]))) * 60.0 > SNAP_NM:
            self.place = goal
        else:
            part = min(1.0, elapsed * CATCH_UP)
            self.place = (moved[0] + north * part, moved[1] + east * part)
        return self.place
