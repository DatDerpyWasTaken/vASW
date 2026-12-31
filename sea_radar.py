"""A sea search radar worked out from the shapes of the ships.

Each ship's triangles are drawn as the radar sees them. Every patch the beam
reaches sends back power by its size and the way it faces, at its own range. What
stands in the beam throws a shadow, over the sea and over whatever is behind it.
The sea, land, rain and wind turbines send power back too, and the receiver adds
noise. The picture is only that power: nothing is drawn from a list of contacts.

Positions are metres east and north of the radar. Sea returns follow the NRL
model (Gregers-Hansen and Mital, 2012). How much power a ship sends back is scaled
to published averages for ships of its size. Land heights are made up.
"""
import functools
import math
from collections import OrderedDict

import numpy as np
from scipy import ndimage

import ship_models

AZIMUTHS = 1200
RANGES = 640
FREQUENCY_GHZ = 9.4
CURVE_M = 2 * 6371000.0 * 4 / 3  # twice the radar's effective Earth radius
# One square metre stands 15 dB over the noise at 20 NM.
REFERENCE_M, REFERENCE_SNR = 37040.0, 10 ** 1.5
SPOT_GAIN = 10 ** 2.5  # staring at one place adds up many more pulses
SPOT_SIZE = 320
# What sets the radars apart. docs/sea_radar_and_ir.md says which numbers are published and which are estimates.
# beam: degrees. gain_db: against REFERENCE_SNR. farthest: NM. resolution: metres in a close look. mode: beside plain search.
RADARS = {
    "BLUE KESTREL": {"beam": 1.5, "gain_db": 2.0, "farthest": 100, "resolution": 3.0, "mode": None},
    "CROWSNEST": {"beam": 2.0, "gain_db": 8.2, "farthest": 200, "resolution": 5.0, "mode": "MTI"},
    "SEARCHWATER": {"beam": 2.0, "gain_db": 3.0, "farthest": 200, "resolution": 8.0, "mode": None},
    "AN/APY-10": {"beam": 1.8, "gain_db": 6.0, "farthest": 200, "resolution": 1.0, "mode": "PERISCOPE"},
}
PLAIN = {"beam": 1.6, "gain_db": 0.0, "resolution": 1.0}
PERISCOPE_FARTHEST = 30  # NM
SEA_HEIGHTS = (0.0, 0.1, 0.5, 1.25, 2.5, 4.0, 6.0, 9.0, 14.0)


# --- the sea ---------------------------------------------------------------

def wave_height(wind_ms):
    """Significant wave height in metres of a sea that has built up fully."""
    return 0.0214 * max(0.0, wind_ms) ** 2


def sea_state(height_m):
    """The Douglas sea state, as a number with a fraction."""
    return float(np.interp(height_m, SEA_HEIGHTS, range(len(SEA_HEIGHTS))))


def wind_for_height(height_m):
    return math.sqrt(max(0.0, height_m) / 0.0214)


def sea_sigma0_db(grazing_deg, state, angle_from_wind_deg=90.0):
    """Sea return for each square metre, horizontal polarisation."""
    a = np.clip(grazing_deg, 0.1, 60.0)
    out = (-73.0 + 20.78 * np.log10(np.sin(np.radians(a))) + (27.5 + 7.351 * a) * math.log10(FREQUENCY_GHZ) / (1 + 0.95 * a)
           + 25.65 * (1 + state) ** (1 / (2 + 0.085 * a + 0.033 * state)) + 0.0054 * a * a)
    turn = np.radians(angle_from_wind_deg)
    out = out + 2.0 * np.cos(turn) + 1.5 * np.cos(2 * turn)  # most looking into the wind, least across it
    return np.where(np.asarray(grazing_deg) > 60, out + (np.asarray(grazing_deg) - 60) * 0.6, out)


def swell(wind_ms, wind_from_deg, count=10):
    """Waves as (kx, ky, rad/s, height) rows for a sea with this wind."""
    rng = np.random.default_rng(5)
    height = max(0.02, wave_height(wind_ms))
    peak = max(4.0, 0.78 * max(1.5, wind_ms) ** 2)  # metres from crest to crest
    long = peak * np.geomspace(1.3, 0.16, count)
    k = 2 * math.pi / long
    way = np.radians(wind_from_deg + 180 + rng.normal(0, 24, count))
    size = long ** 0.9
    size *= height / 4 * math.sqrt(2) / math.sqrt((size ** 2).sum())
    return np.column_stack([k * np.sin(way), k * np.cos(way), np.sqrt(9.81 * k), size])


# --- a ship as the radar sees it -------------------------------------------

def _raster(x, y, z, triangles, cell):
    """Nearest triangle at each cell: (ix, iy, triangle, depth) of the filled cells."""
    x0, y0 = x.min(), y.min()
    px, py = (x - x0) / cell, (y - y0) / cell
    wide = int(px.max()) + 1
    tx, ty, tz = px[triangles], py[triangles], z[triangles]
    left, right = np.ceil(tx.min(1) - 0.5).astype(int), np.floor(tx.max(1) - 0.5).astype(int)
    low, high = np.ceil(ty.min(1) - 0.5).astype(int), np.floor(ty.max(1) - 0.5).astype(int)
    across, up = np.maximum(right - left + 1, 0), np.maximum(high - low + 1, 0)
    area = (tx[:, 1] - tx[:, 0]) * (ty[:, 2] - ty[:, 0]) - (tx[:, 2] - tx[:, 0]) * (ty[:, 1] - ty[:, 0])
    many = np.where(np.abs(area) > 1e-9, across * up, 0)
    which = np.repeat(np.arange(len(triangles)), many)
    if not len(which):
        return (np.zeros(0, int),) * 3 + (np.zeros(0),)
    step = np.arange(len(which)) - np.repeat(np.cumsum(many) - many, many)
    ix, iy = left[which] + step % across[which], low[which] + step // across[which]
    cx, cy = ix + 0.5, iy + 0.5
    a, b, c = tx[which].T, ty[which].T, tz[which].T
    w1 = ((cx - a[0]) * (b[2] - b[0]) - (a[2] - a[0]) * (cy - b[0])) / area[which]
    w2 = ((a[1] - a[0]) * (cy - b[0]) - (cx - a[0]) * (b[1] - b[0])) / area[which]
    inside = (w1 >= -1e-6) & (w2 >= -1e-6) & (w1 + w2 <= 1 + 1e-6)
    ix, iy, which, w1, w2 = ix[inside], iy[inside], which[inside], w1[inside], w2[inside]
    depth = tz[which, 0] * (1 - w1 - w2) + tz[which, 1] * w1 + tz[which, 2] * w2
    cells = iy * wide + ix
    order = np.argsort(-depth, kind="stable")
    front = np.full(cells.max() + 1, -1)
    front[cells[order]] = order  # the nearest is written last
    front = front[front >= 0]
    return ix[front], iy[front], which[front], depth[front]


def see(mesh, turn_deg, depression_deg, cell):
    """What the radar gets from a mesh: rows of (across, beyond, height, square metres of echo).

    turn_deg is the ship's heading less the bearing it is seen on, so 0 is stern-on.
    """
    q, d = math.radians(turn_deg), math.radians(min(85.0, max(0.0, depression_deg)))
    right, up, ahead = mesh.points.T.astype(np.float64)
    keep = np.nonzero(up[mesh.triangles].max(axis=1) > 0)[0]  # under the water does not count
    triangles = mesh.triangles[keep]
    across, beyond = right * math.cos(q) + ahead * math.sin(q), -right * math.sin(q) + ahead * math.cos(q)
    ix, iy, which, depth = _raster(across, up * math.cos(d) + beyond * math.sin(d), beyond * math.cos(d) - up * math.sin(d), triangles, cell)
    if not len(ix):
        return np.zeros((0, 4), np.float32)
    x = across.min() + (ix + 0.5) * cell
    y = (up * math.cos(d) + beyond * math.sin(d)).min() + (iy + 0.5) * cell
    height, far = y * math.cos(d) - depth * math.sin(d), y * math.sin(d) + depth * math.cos(d)
    p = np.stack([across, beyond, up], axis=1)[triangles]
    normal = np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0])
    normal /= np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-12)
    normal *= np.where(normal[:, 1:2] * math.cos(d) - normal[:, 2:3] * math.sin(d) > 0, -1.0, 1.0)
    off = np.degrees(np.arctan2(normal[:, 0], -normal[:, 1]))
    lean = np.degrees(np.arcsin(np.clip(normal[:, 2], -1, 1)))
    # A flat side sends most back square-on, or by way of the sea if it is upright.
    lean = np.minimum(np.abs(lean - depression_deg), np.abs(lean))
    square = np.exp(-(off ** 2 + lean ** 2) / (2 * 6.0 ** 2))
    wet = height > 0
    seen = wet.sum() * cell * cell
    strength = max(0.5, 15.0 * (seen / 1000.0) ** 0.8)  # big ships have more corners, masts and rails for their size
    echo = cell * cell * strength * (1 + 20 * square[which])
    return np.column_stack([x, far, height, echo]).astype(np.float32)[wet]


class Looks:
    """Keeps what see() worked out, for ships seen again from about the same side."""

    def __init__(self, most=900):
        self.kept, self.most = OrderedDict(), most

    def _get(self, key, make):
        if key in self.kept:
            self.kept.move_to_end(key)
        else:
            self.kept[key] = make()
            if len(self.kept) > self.most:
                self.kept.popitem(last=False)
        return self.kept[key]

    def fine(self, mesh, turn_deg, depression_deg, cell):
        turn, down = round(turn_deg % 360), round(depression_deg * 2) / 2
        return self._get((id(mesh), turn, down, cell), lambda: see(mesh, turn, down, cell))

    def coarse(self, mesh, turn_deg, depression_deg):
        """The same, gathered into a few blocks for the search picture."""
        turn, down = round((turn_deg % 360) / 3) * 3, round(depression_deg if depression_deg < 6 else round(depression_deg / 4) * 4)

        def make():
            size = max(mesh.length, mesh.beam, mesh.high[1])
            rows = see(mesh, turn, down, max(0.15, size / 140))
            if not len(rows):
                return rows
            block = max(2.0, size / 18)
            ix, iy = np.floor(rows[:, 0] / block).astype(int), np.floor(rows[:, 1] / block).astype(int)
            _, index = np.unique(ix * 100003 + iy, return_inverse=True)
            echo = np.bincount(index, rows[:, 3])
            tall = np.zeros(len(echo))
            np.maximum.at(tall, index, rows[:, 2])
            return np.column_stack([np.bincount(index, rows[:, i] * rows[:, 3]) / echo for i in (0, 1)] + [tall, echo, np.full(len(echo), block)])
        return self._get((id(mesh), turn, down, "coarse"), make)


# --- the search picture ----------------------------------------------------

def noise_field(east, north, size_m, seed=0):
    """Smooth random heights, 0 to 1, that stay put on the Earth."""
    u, v = np.asarray(east) / size_m, np.asarray(north) / size_m
    i, j = np.floor(u).astype(np.int64), np.floor(v).astype(np.int64)
    a, b = u - i, v - j
    a, b = a * a * (3 - 2 * a), b * b * (3 - 2 * b)

    def corner(p, q):
        h = (p * 374761393 + q * 668265263 + seed * 144665) & 0xFFFFFFFF
        h = ((h ^ (h >> 13)) * 1274126177) & 0xFFFFFFFF
        return ((h ^ (h >> 16)) & 0xFFFF) / 65535.0
    return (corner(i, j) * (1 - a) + corner(i + 1, j) * a) * (1 - b) + (corner(i, j + 1) * (1 - a) + corner(i + 1, j + 1) * a) * b


@functools.lru_cache(8)
def _beam(wide):
    off = np.minimum(np.arange(AZIMUTHS), AZIMUTHS - np.arange(AZIMUTHS)) * 360 / AZIMUTHS
    main = np.exp(-2.776 * 2 * (off / wide) ** 2 / 2)
    sides = 10 ** -5.6 / (1 + (off / 6) ** 3) + 10 ** -8.2
    return np.fft.rfft(np.maximum(main, sides))


looks = Looks()


def elevation(range_m, height_m, radar_m):
    """The angle up to something, in radians, allowing for the curve of the Earth."""
    return (height_m - radar_m) / range_m - range_m / CURVE_M


def shadow_end(range_m, height_m, radar_m):
    """How far the shadow of something reaches over the sea."""
    down = -elevation(range_m, height_m, radar_m)
    inside = down * down - 4 * radar_m / CURVE_M
    return CURVE_M / 2 * (down - math.sqrt(inside)) if down > 0 and inside > 0 else math.inf


def turbine_things(rows, wind_from_deg, rng, models):
    """Wind turbines as things to put in scan() or spot(). Their blades are never twice at the same angle."""
    out = []
    for east, north, tip, rotor in rows:
        key = (round(tip / 10) * 10, round(rotor / 10) * 10)
        if key not in models:
            tower, blades, hub, ahead = ship_models.turbine_parts(*key)
            made = []
            for index in range(8):
                a = math.radians(index * 15)
                x, y, z = blades.points.T
                points = np.column_stack([x * math.cos(a) + y * math.sin(a), y * math.cos(a) - x * math.sin(a) + hub, z + ahead])
                made.append(ship_models.Mesh(
                    np.concatenate([tower.points, points]), np.concatenate([tower.triangles, blades.triangles + len(tower.points)]),
                    np.concatenate([tower.kinds, blades.kinds]), "TURBINE", True))
            models[key] = made
        out.append({"east": east, "north": north, "heading": wind_from_deg, "mesh": models[key][rng.integers(8)], "turbine": True,
                    "flash": float(np.exp(rng.normal(0, 0.9)))})
    return out


def scan(things, radar_m, range_m, wind_ms=5.0, wind_from_deg=270.0, when=0.0, land=None, rain=0.0, origin=(0.0, 0.0), rng=None, radar=PLAIN, mode=None):
    """One turn of the antenna: power over the noise, (AZIMUTHS, RANGES), north first.

    things: dicts of east, north, heading, mesh and maybe flash. land(east, north) says
    which places are land. origin is the radar's place on the Earth in metres, so
    that land and rain stay put as it moves. mode "MTI" keeps only what moves towards
    or away from the radar; "PERISCOPE" uses fine range steps, so less sea in each.
    """
    rng = rng or np.random.default_rng()
    radar_m = max(3.0, radar_m)
    step = range_m / RANGES
    away = (np.arange(RANGES) + 0.5) * step
    turn = np.radians((np.arange(AZIMUTHS) + 0.5) * 360 / AZIMUTHS)
    share = 2 * math.pi / AZIMUTHS
    state = sea_state(wave_height(wind_ms))
    east, north = np.sin(turn)[:, None] * away, np.cos(turn)[:, None] * away
    strength = 10 ** (radar["gain_db"] / 10)
    still = 10 ** -8.0 if mode == "MTI" else 1.0
    gain = REFERENCE_SNR * strength * (REFERENCE_M / np.maximum(away, 150.0)) ** 4

    # What the beam meets first along each bearing: sea, land, or something standing up.
    level = elevation(away, 0.0, radar_m)
    top = np.broadcast_to(level, (AZIMUTHS, RANGES)).copy()
    ground = np.zeros((AZIMUTHS, RANGES), bool)
    if land is not None:
        ground = land(east, north)
        if ground.any():
            x, y = east + origin[0], north + origin[1]
            hills = 8 + 140 * noise_field(x, y, 4200, 1) ** 2 + 45 * noise_field(x, y, 900, 2)
            hills = np.where(ground, hills, 0.0)
            top = np.where(ground, elevation(away, hills, radar_m), top)
    through = np.ones((AZIMUTHS, RANGES), np.float32)

    # Lay out every block of every ship.
    rows, starts = [], []
    for thing in things:
        distance = math.hypot(thing["east"], thing["north"])
        mesh = thing["mesh"]
        if distance > range_m * 1.02 + mesh.length or distance < 30:
            continue
        bearing = math.degrees(math.atan2(thing["east"], thing["north"]))
        depression = math.degrees(-elevation(distance, 0.0, radar_m))
        found = looks.coarse(mesh, thing["heading"] - bearing, depression)
        if not len(found):
            continue
        r = np.hypot(distance + found[:, 1], found[:, 0])
        az = np.radians(bearing) + np.arctan2(found[:, 0], distance + found[:, 1])
        slope = math.tan(math.radians(min(80, depression)))
        reach = np.maximum(r - found[:, 2] * slope, 1.0)  # high things are nearer than the sea under them
        flash = thing.get("flash", 1.0) * rng.exponential(1.0, len(found)) * 0.6 + 0.4
        if mode == "MTI":
            closing = abs(thing.get("speed", 0.0) * 0.5144 * math.cos(math.radians(thing["heading"] - bearing)))
            flash = flash * (0.3 if thing.get("turbine") else still + 1 / (1 + (4.0 / max(closing, 1e-3)) ** 8))  # blades move too
        rows.append(np.column_stack([r, az, found[:, 2], found[:, 3] * flash, reach, found[:, 4] / (r * share)]))
        starts.append(np.full(len(found), max(0.0, r.min() - step)))
    echoes = np.zeros((AZIMUTHS, RANGES))
    blocks = np.concatenate(rows) if rows else np.zeros((0, 6))
    if len(blocks):
        r, az, tall, echo, reach, wide = blocks.T
        index = np.floor(az / share).astype(int) % AZIMUTHS
        near = np.minimum(np.floor(r / step).astype(int), RANGES - 1)
        for i, n, distance, height, cover in zip(index, near, r, tall, wide):
            spread = max(1, int(round(cover)))
            end = shadow_end(distance, height, radar_m)
            end = RANGES if end > range_m else int(end / step)
            for k in range(-(spread // 2), spread - spread // 2):
                column = (i + k) % AZIMUTHS
                if cover >= 0.9:
                    top[column, n] = max(top[column, n], elevation(distance, height, radar_m))
                elif end > n + 1:
                    through[column, n + 1:end] *= 1 - cover
    horizon = np.maximum.accumulate(top, axis=1)
    before = np.concatenate([np.full((AZIMUTHS, 1), -math.inf), horizon[:, :-1]], axis=1)
    if len(blocks):
        first = np.minimum((np.concatenate(starts) / step).astype(int), RANGES - 1)
        over = elevation(r, tall, radar_m)
        foot = elevation(r, 0.0, radar_m)
        clear = np.clip((over - before[index, first]) / np.maximum(over - foot, 1e-9), 0, 1)
        clear *= np.sqrt(through[index, first])
        lobes = np.minimum(1.0, (4 * math.pi * radar_m * np.maximum(tall, 0.3) / (0.032 * r)) ** 4)  # the sea's reflection cancels low things far off
        cell = (reach / step).astype(int)
        good = cell < RANGES
        np.add.at(echoes, (index[good], cell[good]), (echo * clear * lobes)[good])

    # Sea and land.
    grazing = np.degrees(np.arctan(np.maximum(radar_m / away - away / CURVE_M, 1e-4)))
    seen = (level >= before - 1e-9) & ~ground
    facing = np.degrees(turn)[:, None] - wind_from_deg
    sea = 10 ** (sea_sigma0_db(grazing, state, facing) / 10) * {"MTI": 10 ** -3.0, "PERISCOPE": 10 ** -2.2}.get(mode, 1.0)
    spiky = float(np.interp(np.median(grazing), (0.3, 3, 12), (0.6, 1.5, 6)))
    texture = rng.gamma(spiky, 1 / spiky, (AZIMUTHS, RANGES)).astype(np.float32)
    texture = 0.5 * texture + 0.5 * ndimage.uniform_filter(texture, (3, 2), mode="wrap") * 1.0
    waves = swell(wind_ms, wind_from_deg)
    for kx, ky, rate, size in waves:
        if 2 * math.pi / math.hypot(kx, ky) > 3 * step:
            texture = texture * (1 + 0.8 * min(1.0, size * math.hypot(kx, ky) * 12) * np.sin(kx * east + ky * north + kx * origin[0] + ky * origin[1] - rate * when))
    patch = away * share * step
    echoes += np.where(seen, sea * np.maximum(texture, 0) * patch * through, 0.0)
    if ground.any():
        lit = ground & (top >= before - 1e-9)
        rough = 10 ** (-2.6 + 1.6 * noise_field(x, y, 600, 3) + 0.8 * noise_field(x, y, 150, 4))
        rising = np.clip(np.gradient(hills, axis=1) / step * 12, 0, 6)
        echoes += np.where(lit, rough * (1 + rising) * patch * still, 0.0)
    power = echoes * gain
    if rain > 0:
        cloud = np.clip(noise_field(east + origin[0] - when * 8, north + origin[1], 9000, 7) * 1.7 - 0.6, 0, 1) ** 2
        power += rain * 400 * strength * (0.03 if mode == "MTI" else 1.0) * cloud * (18520 / np.maximum(away, 500)) ** 2 * share / math.radians(radar["beam"])
    power = np.maximum(np.fft.irfft(np.fft.rfft(power, axis=0) * _beam(radar["beam"])[:, None], AZIMUTHS, axis=0), 0)
    return np.minimum((power + 1) * rng.gamma(8, 1 / 8, power.shape), 1e30).astype(np.float32)


def to_brightness(power, gain_db=0.0, sea_filter=True):
    """0 to 1 for the screen. The sea filter takes off what is usual close by, and echoes are drawn a little deeper."""
    return ndimage.maximum_filter1d(_brightness(power, gain_db, sea_filter), 3, axis=1) if sea_filter else _brightness(power, gain_db, sea_filter)


def _brightness(power, gain_db, sea_filter):
    level = 10 * np.log10(np.maximum(power, 1e-3))
    if sea_filter:
        # A ring's own middle value keeps ships and land from hiding what is next to them.
        ring = np.median(level, axis=0)
        usual = ndimage.uniform_filter(np.minimum(level - ring, 6), (41, 5), mode=("wrap", "nearest")) + ring
        return np.clip((level - np.maximum(usual, 0) - 5 + gain_db) / 25, 0, 1)
    return np.clip((level - 3 + gain_db) / 45, 0, 1)


def find_echo(shown, bearing_deg, away, radius_px, reach_px=16):
    """The echo nearest to a place on the round picture: (bearing in degrees, part of the radius). None if there is none.

    `shown` is the picture as bearings by ranges, 0 to 255. Land and rain fill the
    neighbourhood instead of standing out of it, so they are left alone.
    """
    place = away * radius_px
    wide = 2 * reach_px  # look further than we choose from, to see the whole of an echo
    turn = math.degrees(math.asin(min(1.0, wide / max(place, wide))))
    turn = 180.0 if place <= wide else turn
    rows = min(AZIMUTHS // 2, int(math.ceil(turn / 360 * AZIMUTHS)))
    middle = int(math.floor(bearing_deg % 360 / 360 * AZIMUTHS))
    steps = np.arange(-rows, rows + (rows < AZIMUTHS // 2))
    first = max(0, int((place - wide) / radius_px * RANGES))
    last = min(RANGES, int((place + wide) / radius_px * RANGES) + 1)
    if last <= first:
        return None
    value = shown[(middle + steps) % AZIMUTHS, first:last].astype(float)
    angle = np.radians((middle + steps + 0.5) * 360 / AZIMUTHS - bearing_deg)[:, None]
    out = ((np.arange(first, last) + 0.5) / RANGES * radius_px)[None, :]
    distance = np.hypot(out * np.sin(angle), out * np.cos(angle) - place)
    near = distance <= reach_px
    around = value[distance <= wide]
    usual = float(np.median(around)) if around.size else 0.0
    peak = float(value[near].max()) if near.any() else 0.0
    if peak < 60 or peak - usual < 50:
        return None
    strong = value > usual + 0.4 * (peak - usual)
    if strong[distance <= wide].mean() > 0.35:
        return None
    names, _ = ndimage.label(strong, np.ones((3, 3)))
    score = np.where(near & strong, value * (1 - 0.8 * distance / reach_px), -1.0)
    chosen = names == names[np.unravel_index(int(score.argmax()), score.shape)]
    weight = np.where(chosen, value - usual, 0.0)
    row = float((weight.sum(axis=1) * steps).sum() / weight.sum())
    column = float((weight.sum(axis=0) * np.arange(first, last)).sum() / weight.sum())
    return (middle + row + 0.5) * 360 / AZIMUTHS % 360, (column + 0.5) / RANGES


# --- a close look at one place ---------------------------------------------

def spot(things, east, north, radar_m, cell=1.0, wind_ms=5.0, wind_from_deg=270.0, when=0.0, rng=None, radar=PLAIN):
    """A fine picture round one place: power over the noise, with up being away from the radar.

    None if the place is below the horizon.
    """
    rng = rng or np.random.default_rng()
    distance, bearing = math.hypot(east, north), math.atan2(east, north)
    radar_m = max(3.0, radar_m)
    if distance < 200 or distance > math.sqrt(CURVE_M * radar_m) + math.sqrt(CURVE_M * 25):
        return None
    half = SPOT_SIZE * cell / 2
    down = math.degrees(-elevation(distance, 0.0, radar_m))
    slope = math.tan(math.radians(min(80, max(0.05, down))))
    echo = np.zeros((SPOT_SIZE, SPOT_SIZE))
    tall = np.zeros((SPOT_SIZE * 3, SPOT_SIZE), np.float32)  # with what stands before the picture, for its shadows
    for thing in things:
        de, dn = thing["east"] - east, thing["north"] - north
        x, y = de * math.cos(bearing) - dn * math.sin(bearing), de * math.sin(bearing) + dn * math.cos(bearing)
        reach = thing["mesh"].length + half
        if abs(x) > reach or not -5 * half - reach < y < reach:
            continue
        rows = looks.fine(thing["mesh"], thing["heading"] - math.degrees(bearing), down, min(cell, 1.0) * 0.8)
        if not len(rows):
            continue
        column = np.floor((rows[:, 0] + x + half) / cell).astype(int)
        row = np.floor((rows[:, 1] + y + half) / cell).astype(int)
        ok = (column >= 0) & (column < SPOT_SIZE) & (row >= -2 * SPOT_SIZE) & (row < SPOT_SIZE)
        np.maximum.at(tall, (row[ok] + 2 * SPOT_SIZE, column[ok]), rows[ok, 2])
        row = np.floor((rows[:, 1] - rows[:, 2] * slope + y + half) / cell).astype(int)
        ok = (column >= 0) & (column < SPOT_SIZE) & (row >= 0) & (row < SPOT_SIZE)
        np.add.at(echo, (row[ok], column[ok]), rows[ok, 3])
    beyond = (np.arange(-2 * SPOT_SIZE, SPOT_SIZE) + 0.5) * cell - half + distance
    beyond = np.maximum(beyond, 10.0)[:, None]
    standing = np.where(tall > 0.3, elevation(beyond, tall, radar_m), -math.inf)
    blocked = np.maximum.accumulate(standing, axis=0) > elevation(beyond, 0.0, radar_m)
    blocked = blocked[2 * SPOT_SIZE:]
    across = (np.arange(SPOT_SIZE) + 0.5) * cell - half
    along = across[:, None]
    e = east + across * math.cos(bearing) + along * math.sin(bearing)
    n = north - across * math.sin(bearing) + along * math.cos(bearing)
    tilt = np.zeros_like(e)
    for kx, ky, rate, size in swell(wind_ms, wind_from_deg, 14):
        tilt += size * (kx * math.sin(bearing) + ky * math.cos(bearing)) * np.cos(kx * e + ky * n - rate * when)
    grazing = max(0.05, down)
    sea = 10 ** (float(sea_sigma0_db(grazing, sea_state(wave_height(wind_ms)), math.degrees(bearing) - wind_from_deg)) / 10)
    echo += np.where(blocked, 0.0, sea * np.exp(np.clip(-9 * tilt, -3, 3)) * cell * cell)
    # Bright points spill a little into the cells beside them.
    coarse = max(1.0, radar["resolution"] / cell)
    blur = ndimage.gaussian_filter(echo, 0.65 * coarse)
    cross = np.array([1 / (1 + (i * 2.2) ** 2) if i else 0 for i in range(-24, 25)]) * 10 ** -1.8
    blur += ndimage.convolve1d(blur, cross, axis=1) + ndimage.convolve1d(blur, cross, axis=0)
    power = blur * REFERENCE_SNR * 10 ** (radar["gain_db"] / 10) * SPOT_GAIN * (REFERENCE_M / distance) ** 4 + 1
    speckle = rng.gamma(3, 1 / 3, (int(math.ceil(SPOT_SIZE / coarse)),) * 2)
    if coarse > 1:
        speckle = ndimage.zoom(speckle, SPOT_SIZE / speckle.shape[0], order=1)
    return np.minimum(power * speckle, 1e30).astype(np.float32)[::-1]


def spot_brightness(power, gain_db=0.0):
    level = 10 * np.log10(np.maximum(power, 1e-3))
    usual = np.median(level)
    return np.clip((level - usual + 9 + gain_db) / 58, 0, 1)


def measure(power, cell):
    """(length, width, right of the middle, beyond it) in metres of the main thing in a spot picture, from the picture itself."""
    level = ndimage.gaussian_filter(10 * np.log10(np.maximum(power, 1e-3)), 1.0)
    bright = level > np.median(level) + 13
    names, count = ndimage.label(ndimage.binary_closing(bright, iterations=3))
    if not count:
        return None
    middle = SPOT_SIZE / 2
    best, score = None, 0
    for index in range(1, count + 1):
        points = np.argwhere(names == index)
        if len(points) < 6:
            continue
        value = len(points) / (20 + np.hypot(*(points.mean(axis=0) - middle)))
        if value > score:
            best, score = points, value
    if best is None:
        return None
    where = best.mean(axis=0)
    points = (best - where) * cell
    _, axes = np.linalg.eigh(np.cov(points.T))
    spread = points @ axes
    return float(np.ptp(np.percentile(spread[:, 1], (1, 99)))) + cell, float(np.ptp(np.percentile(spread[:, 0], (1, 99)))) + cell, float(where[1] - middle) * cell, float(middle - where[0]) * cell
