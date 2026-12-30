"""The magnetic anomaly detector: what the magnetometer in the tail boom feels, and when that is a contact.

Everything is worked out from the earth's field, the steel nearby and the way the aircraft is flown.
Only the sums are here; vASW.py draws the chart. See docs/mad.md. One gamma is one nanotesla.
"""
import hashlib
import hmac
import math
import random
from collections import deque

EARTH_M = 6371000.0
RATE = 10  # readings a second
CHART_SECONDS = 180

# Submerged tonnes, roughly. More steel, more signal.
TONNES = {
    "Kilo": 3100, "Akula": 12800, "Delta": 18200, "Delta IV": 18200, "Borei": 24000, "Yasen": 13800,
    "Astute": 7800, "Vanguard": 15900, "Trafalgar": 5300,
}
USUAL_SUB_TONNES = 7000
MOMENT_PER_TONNE = 250.0  # A m2: puts detection of a big sub at 450 to 800 m, as published
ALONG, ACROSS = 1.0, 0.5  # a long hull is magnetised more easily along its length

GEOMAGNETIC_POLE = (80.8, -72.8)
EQUATOR_GAMMA = 29800.0

SENSOR_NOISE = 0.05  # gamma
SLOW_S, FAST_S = 6.0, 0.35  # the recorder leaves out changes slower and faster than these
CONTACT_GAMMA = 0.5  # top to bottom swing for an automatic mark
CONTACT_OVER_NOISE = 8.0
WINDOW_S = 12.0
STEADY_TURN, STEADY_CLIMB = 1.0, 5.0  # degrees and metres a second: marks are held off beyond these
REARM_S = 8.0
LEAST_SPEED = 15.0  # metres a second
GATHER_S = 0.15  # how long to wait for the rest of a new position

# The cheat mode's password. Only a slow hash of it is kept here, because the code is public.
PASSWORD_SALT = bytes.fromhex("c4ff8423974e5556b3b740adb186ecf0")
PASSWORD_HASH = bytes.fromhex("8d5514b05c5b6972e590004731e086561401c98bd38294922be46b5c3654697e")


def password_fits(text):
    return hmac.compare_digest(hashlib.pbkdf2_hmac("sha256", text.strip().encode("utf-8"), PASSWORD_SALT, 300000), PASSWORD_HASH)


def globe(lat, lon):
    a, o = math.radians(lat), math.radians(lon)
    return math.cos(a) * math.cos(o), math.cos(a) * math.sin(o), math.sin(a)


def dot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def earth_field(lat, lon):
    """The earth's field as (east, north, up) in gamma: a magnet tilted to the geomagnetic pole."""
    a, o = math.radians(lat), math.radians(lon)
    up = globe(lat, lon)
    east = (-math.sin(o), math.cos(o), 0.0)
    north = (-math.sin(a) * math.cos(o), -math.sin(a) * math.sin(o), math.cos(a))
    pole = globe(*GEOMAGNETIC_POLE)
    along = dot(pole, up)
    field = [EQUATOR_GAMMA * (pole[i] - 3 * along * up[i]) for i in range(3)]
    return dot(field, east), dot(field, north), dot(field, up)


def unit(vector):
    size = math.sqrt(dot(vector, vector))
    return tuple(v / size for v in vector)


def tonnes_of_ship(length_m):
    return 0.0024 * length_m ** 3


def moment(tonnes, heading, field_way, seed=0):
    """The hull as one magnet, (east, north, up) in A m2: part lent by the earth's field, part its own."""
    strength = tonnes * MOMENT_PER_TONNE
    hull = (math.sin(math.radians(heading)), math.cos(math.radians(heading)), 0.0)
    along = dot(hull, field_way)
    own = random.Random(f"mad {seed}")
    lengthways, upright = own.uniform(-0.25, 0.25), own.uniform(-0.15, 0.15)
    return tuple(
        strength * (ALONG * along * hull[i] + ACROSS * (field_way[i] - along * hull[i]) + lengthways * hull[i] + upright * (i == 2))
        for i in range(3)
    )


def anomaly(magnet, away, field_way):
    """Change in the total field, in gamma, at a place `away` (east, north, up) metres from the magnet."""
    r = max(20.0, math.sqrt(dot(away, away)))
    way = tuple(v / r for v in away)
    # Tesla is 1e-7 (3 (m.r) r - m) / r^3, and a tesla is 1e9 gamma.
    return 100.0 * (3 * dot(magnet, way) * dot(way, field_way) - dot(magnet, field_way)) / r ** 3


def metres_between(lat, lon, to_lat, to_lon):
    """(east, north) metres, for places near each other."""
    east = ((to_lon - lon + 540) % 360 - 180) * math.cos(math.radians((lat + to_lat) / 2))
    return math.radians(east) * EARTH_M, math.radians(to_lat - lat) * EARTH_M


def reach_m(tonnes, down_m):
    """About how far to the side a hull can be marked from, `down_m` below the aircraft. 0 if it is too deep."""
    slant = (200.0 * 0.55 * tonnes * MOMENT_PER_TONNE / (CONTACT_GAMMA * 2.4)) ** (1 / 3)
    return math.sqrt(max(0.0, slant ** 2 - down_m ** 2))


def _rock():
    pick = random.Random("rock under the sea")
    waves = []
    for index in range(10):
        length = 1200.0 * 7.5 ** (index / 9)
        way = unit(tuple(pick.gauss(0, 1) for _ in range(3)))
        waves.append((length, way, pick.uniform(0, 2 * math.pi)))
    return waves


ROCK = _rock()
ROCK_GAMMA = 0.16


def geology(lat, lon, above_rock_m):
    """The rock under the sea has its own pattern. It is stronger in shallow water, and always the same there."""
    place = globe(lat, lon)
    return sum(
        ROCK_GAMMA * math.exp(-2 * math.pi * max(0.0, above_rock_m) / length) * math.sin(2 * math.pi * EARTH_M * dot(place, way) / length + start)
        for length, way, start in ROCK
    )


class Track:
    """Where the aircraft is between the simulator's updates, which can be two seconds apart."""

    def __init__(self):
        self.fix = None

    def update(self, now, lat, lon, height, heading):
        """The place now as (lat, lon, height, heading), carried on smoothly from the last fix."""
        new = (lat, lon, height, heading)
        if self.fix is None or now - self.when > 6.0 or max(map(abs, metres_between(*self.fix[:2], lat, lon))) > 3000:
            self.fix = self.seen = new
            self.when = self.changed = self.joined = now
            self.started = None
            self.speed, self.error = (0.0,) * 4, (0.0,) * 4
            return new
        if new != self.seen:
            self.seen, self.changed = new, now
            self.started = self.started or now
        if self.started is not None and now - self.started >= GATHER_S:
            # The simulator can give latitude and longitude on different frames, so changes are taken together.
            shown, passed = self.at(now), self.changed - self.when
            rate = tuple(d / passed for d in self.minus(new, self.fix))
            share = min(1.0, passed / 0.3)  # many small steps are averaged, one long one is taken as it is
            self.speed = tuple(old + share * (r - old) for old, r in zip(self.speed, rate))
            self.fix, self.when, self.started, self.error = new, self.changed, None, (0.0,) * 4
            self.error, self.joined = self.minus(shown, self.at(now)), now
        elif now - self.when > 4.0:
            self.speed = (0.0,) * 4  # stopped, or paused
        return self.at(now)

    @staticmethod
    def minus(a, b):
        return a[0] - b[0], (a[1] - b[1] + 540) % 360 - 180, a[2] - b[2], (a[3] - b[3] + 540) % 360 - 180

    def at(self, now):
        ahead, left = min(now - self.when, 3.0), math.exp(-max(0.0, now - self.joined) / 0.7)
        place = [f + s * ahead + e * left for f, s, e in zip(self.fix, self.speed, self.error)]
        return place[0], (place[1] + 540) % 360 - 180, place[2], place[3] % 360

    def pace(self):
        """(metres a second over the ground, degrees a second of turn, metres a second of climb)"""
        north, east = math.radians(self.speed[0]) * EARTH_M, math.radians(self.speed[1]) * EARTH_M * math.cos(math.radians(self.fix[0]))
        return math.hypot(north, east), self.speed[3], self.speed[2]


class Pen:
    """The recorder's filter: keeps swings a few seconds long."""

    def __init__(self):
        self.base = self.out = None

    def draw(self, value):
        if self.base is None:
            self.base, self.out = value, 0.0
        self.base += (value - self.base) / (SLOW_S * RATE)
        self.out += (value - self.base - self.out) / (FAST_S * RATE)
        return self.out


class Detector:
    """Takes readings, keeps the chart and finds contacts."""

    def __init__(self, seed=None):
        self.random = random.Random(seed)
        self.track = Track()
        self.setup = None  # (noise, boost) at the last reading
        self.reset()

    def reset(self):
        self.pen, self.clean_pen = Pen(), Pen()
        self.clock = None
        self.chart = deque(maxlen=CHART_SECONDS * RATE)  # (time, gamma, gamma from known things alone)
        self.window = deque(maxlen=int(WINDOW_S * RATE))  # (time, gamma, lat, lon)
        self.quiet_until = 0.0
        self.moving = 0.0  # when it last manoeuvred
        self.tail = (0.0, 0.0)  # (time, gamma) of the last big swing: the pen takes a while to settle after it
        self.noise = SENSOR_NOISE
        self.place = None
        self.sums = []  # (thing, metres to the side, slant metres, gamma) at the last reading

    def update(self, now, place, things, rock_depth=None, noise=True, boost=1.0):
        """Take the readings due by now. things: dicts with lat, lon, depth, heading, tonnes, seed, known.

        Returns the contacts found, as dicts with lat, lon, time and gamma.
        """
        at = self.place = self.track.update(now, *place)
        if self.clock is None or now - self.clock > 2.0 or now < self.clock or self.setup != (noise, boost):
            keep = self.chart
            self.reset()
            self.chart, self.place, self.clock, self.setup = keep, at, now, (noise, boost)
            self.quiet_until = now + WINDOW_S / 2
        found = []
        while self.clock + 1.0 / RATE <= now:
            self.clock += 1.0 / RATE
            contact = self.read(self.clock, self.track.at(self.clock) if self.clock > self.track.when else at, things, rock_depth, noise, boost)
            if contact:
                found.append(contact)
        return found

    def read(self, when, at, things, rock_depth, noise, boost):
        lat, lon, height, heading = at
        speed, turn, climb = self.track.pace()
        way = unit(earth_field(lat, lon))
        total = known = 0.0
        self.sums = []
        for thing in things:
            east, north = metres_between(thing["lat"], thing["lon"], lat, lon)
            aside = math.hypot(east, north)
            if aside > 4000:
                continue
            away = (east, north, height + thing["depth"])
            gamma = boost * anomaly(moment(thing["tonnes"], thing["heading"], way, thing["seed"]), away, way)
            total += gamma
            if thing.get("known", True):
                known += gamma
                self.sums.append((thing, aside, math.sqrt(dot(away, away)), gamma))
        clean = self.clean_pen.draw(known)
        if noise:
            total += geology(lat, lon, height + (rock_depth if rock_depth is not None else 100.0))
            # What is left of the aircraft's own field after compensation.
            total += 2.5 * math.cos(math.radians(heading - 35)) + 0.5 * turn + 0.05 * climb
            total += self.random.gauss(0, SENSOR_NOISE) * math.sqrt(2 * FAST_S * RATE)
        gamma = self.pen.draw(total)
        self.chart.append((when, gamma, clean))
        self.window.append((when, gamma, lat, lon))
        if abs(turn) > STEADY_TURN or abs(climb) > STEADY_CLIMB:
            self.moving = when
        if self.manoeuvring():
            self.window.clear()
            self.tail = (when, 2 * abs(gamma))
        return self.find(when, speed)

    def quiet_level(self):
        """Size of the noise, from the quieter parts of the last minute, so that a contact doesn't hide itself."""
        rows = [self.chart[i][1] for i in range(max(0, len(self.chart) - 60 * RATE), len(self.chart))]
        parts = [rows[i:i + 3 * RATE] for i in range(0, len(rows) - 3 * RATE + 1, 3 * RATE)]
        sizes = sorted(math.sqrt(sum(v * v for v in part) / len(part)) for part in parts)
        return max(SENSOR_NOISE, 1.3 * sizes[len(sizes) // 4]) if sizes else SENSOR_NOISE

    def manoeuvring(self):
        return self.clock is not None and self.clock - self.moving < 6.0

    def find(self, when, speed):
        """A swing well above the noise that has come and gone."""
        if round(when * RATE) % RATE == 0:
            self.noise = self.quiet_level() if self.setup[0] else SENSOR_NOISE
        if when < self.quiet_until or len(self.window) < self.window.maxlen // 2 or speed < LEAST_SPEED or self.manoeuvring():
            return None
        values = [item[1] for item in self.window]
        swing = max(values) - min(values)
        settling = 1.5 * self.tail[1] * math.exp(-(self.window[0][0] - self.tail[0]) / SLOW_S)
        if swing < max(CONTACT_GAMMA, CONTACT_OVER_NOISE * self.noise, settling):
            return None
        peak = max(range(len(values)), key=lambda i: abs(values[i]))
        if len(values) - peak < 2 * RATE or max(map(abs, values[-RATE:])) > 0.5 * abs(values[peak]):
            return None  # not past it yet
        near = [self.window[i] for i in range(max(0, peak - 5 * RATE), min(len(values), peak + 5 * RATE)) if abs(values[i]) > 0.3 * abs(values[peak])]
        weight = sum(item[1] ** 2 for item in near)
        first = near[0][3]
        lon = first + sum(((item[3] - first + 540) % 360 - 180) * item[1] ** 2 for item in near) / weight
        contact = {
            "lat": sum(item[2] * item[1] ** 2 for item in near) / weight, "lon": (lon + 540) % 360 - 180,
            "time": self.window[peak][0], "gamma": swing,
        }
        self.quiet_until, self.tail = when + REARM_S, (self.window[peak][0], swing)
        self.window.clear()
        return contact
