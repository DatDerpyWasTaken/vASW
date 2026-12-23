"""IUSS: fixed hydrophone arrays on the seabed.

Each look builds the sound at every hydrophone, finds the steady lines in it and
measures where each one comes from. Reports are made only from what was measured:
a line set that fits a submarine gives a bearing, and two arrays give an area.
Array places and their gain are made up for the game."""
import math
import re

import numpy as np

import hf_comms

EARTH_NM = 3440.065
SOUND_MPS = 1500.0
LOW_HZ, HIGH_HZ = 30, 1000  # one hertz apart
HYDROPHONES = 40
SNAPSHOTS = 32
APERTURE_M = 150.0  # length of each of the two legs
DETECT_SIGMA = 6.0
WANDER_DEG = 1.5  # currents and fronts bend the sound a little
BEARING_ERROR_DEG = 4.0  # either side, for an area
MAX_RANGE_NM = 300.0
MIN_CROSSING_DEG = 20.0
DRIFT_KT = 8.0  # how fast a submarine may leave the area
WEDGE_NM = 180.0  # how far out the area of a single bearing goes
GAIN_DB = 25.0  # added by the long array
DEFAULT_ARRAYS = (
    ("ROCKALL", 56.8, -11.8), ("FAROES", 60.2, -7.0), ("SHETLAND", 62.2, -1.5),
    ("PORCUPINE", 52.6, -15.0), ("BISCAY", 47.6, -8.5), ("HEBRIDES", 58.9, -8.6), ("HATTON", 57.5, -16.5),
    ("NORWEGIAN", 64.0, -3.0),
)
# Lines to look for: propeller or pump-jet with its harmonics, and reactor or pump.
SUBMARINE_LINES = {
    "KILO": (250, 3, 1000), "AKULA": (350, 3, 620), "DELTA IV": (500, 2, 640), "BOREI": (300, 3, 680),
    "YASEN": (500, 2, 660), "ASTUTE": (420, 2, 740), "VANGUARD": (280, 2, 700), "TRAFALGAR": (380, 2, 720),
}
SHIP_LINES = (  # the loudest line first, then the others
    (120, 245, 980), (105, 215, 820), (60, 125, 360), (100, 205, 760), (95, 185, 740), (145, 520), (80, 160, 620),
    (115, 235, 900), (55, 110, 410), (70, 140, 480),
)
CLASS_SPREAD = 0.05  # each boat is a little off its class
SAME_LINE = 0.006


def hydrophone_places():
    """East and north in metres, on two legs, unevenly spaced so no direction has a double."""
    rng = np.random.default_rng(7)
    along = np.sort(rng.uniform(0.0, APERTURE_M, (2, HYDROPHONES // 2)), axis=1)
    legs = [np.column_stack((along[i] * math.sin(turn), along[i] * math.cos(turn))) for i, turn in enumerate((0.3, 1.8))]
    return np.vstack(legs)


PLACES = hydrophone_places()
SEARCH_DEG = np.arange(0.0, 360.0, 0.25)
_directions = np.column_stack((np.sin(np.radians(SEARCH_DEG)), np.cos(np.radians(SEARCH_DEG))))
SEARCH_DELAYS = (_directions @ PLACES.T / SOUND_MPS).astype(np.float32)


def wander(source, array_name, now):
    """Slowly changing bearing error on one path."""
    phase = (hash((source, array_name)) % 1000) / 1000.0
    return WANDER_DEG * math.sqrt(2.0) * math.sin(2 * math.pi * (now / 1800.0 + phase))


def look(arrivals, rng):
    """arrivals: (Hz, bearing, dB over the noise in one hydrophone).
    Returns (power in each hertz, [(Hz, bearing, dB)] measured from the sound)."""
    bins = HIGH_HZ - LOW_HZ + 1
    sound = (rng.standard_normal((bins, HYDROPHONES, SNAPSHOTS), dtype=np.float32) +
             1j * rng.standard_normal((bins, HYDROPHONES, SNAPSHOTS), dtype=np.float32)) * np.float32(math.sqrt(0.5))
    for hz, bearing, snr_db in arrivals:
        index = int(round(hz)) - LOW_HZ
        if not 0 <= index < bins or snr_db < -40.0:
            continue
        angle = math.radians(bearing)
        delays = (PLACES @ np.array((math.sin(angle), math.cos(angle)))) / SOUND_MPS
        phases = np.exp(2j * np.pi * rng.random(SNAPSHOTS))
        sound[index] += 10 ** (snr_db / 20) * np.outer(np.exp(2j * np.pi * hz * delays), phases).astype(np.complex64)
    power = np.mean(np.abs(sound) ** 2, axis=(1, 2))
    limit = 1.0 + DETECT_SIGMA / math.sqrt(HYDROPHONES * SNAPSHOTS)
    lines = []
    for index in np.nonzero(power > limit)[0]:
        hz = int(index) + LOW_HZ
        beams = np.exp(np.complex64(-2j * math.pi * hz) * SEARCH_DELAYS) @ sound[index]
        best = int(np.argmax(np.sum(np.abs(beams) ** 2, axis=1)))
        lines.append((hz, float(SEARCH_DEG[best]), 10 * math.log10(max(1e-3, float(power[index]) - 1.0))))
    return power, lines


def turn_between(a, b):
    return (a - b + 180.0) % 360.0 - 180.0


def steady_lines(looks, share=0.4):
    """Lines heard in enough of the looks, from about the same direction."""
    groups = []
    for lines in looks:
        for hz, bearing, level in lines:
            group = next((g for g in groups if abs(g["hz"] - hz) <= 1.5 and abs(turn_between(bearing, g["bearing"])) <= 6.0), None)
            if group is None:
                group = {"hz": float(hz), "bearing": bearing, "level": level, "count": 0}
                groups.append(group)
            group["count"] += 1
            part = 1.0 / group["count"]
            group["hz"] += (hz - group["hz"]) * part
            group["bearing"] = (group["bearing"] + turn_between(bearing, group["bearing"]) * part) % 360.0
            group["level"] += (level - group["level"]) * part
    needed = max(2, math.ceil(share * len(looks)))
    return [group for group in groups if group["count"] >= needed]


def near(hz, wanted, share):
    return abs(hz - wanted) <= max(1.5, share * wanted)


def fits_ship(lines):
    """Indexes of the lines that the best fitting surface ship would explain."""
    best = set()
    for bases in SHIP_LINES:
        if not any(near(line["hz"], bases[0], CLASS_SPREAD) for line in lines):
            continue  # its loudest line isn't there
        found = set()
        for base in bases:
            for index, line in enumerate(lines):
                if near(line["hz"], base, CLASS_SPREAD):
                    found.add(index)
                    found.update(i for i, other in enumerate(lines) for n in range(2, 7) if near(other["hz"], line["hz"] * n, SAME_LINE))
        if len(found) > len(best):
            best = found
    return best


def fits_submarine(lines):
    """(class, indexes) of the submarine that explains most lines, or (None, empty)."""
    best = (None, set(), 0.0)
    for name, (propeller, harmonics, other) in SUBMARINE_LINES.items():
        for index, line in enumerate(lines):
            if not near(line["hz"], propeller, CLASS_SPREAD):
                continue
            found = {index}
            found.update(i for i, item in enumerate(lines) for n in range(2, harmonics + 1) if near(item["hz"], line["hz"] * n, SAME_LINE))
            found.update(i for i, item in enumerate(lines) if near(item["hz"], other, CLASS_SPREAD))
            off = abs(line["hz"] / propeller - 1) + sum(abs(lines[i]["hz"] / other - 1) for i in found if near(lines[i]["hz"], other, CLASS_SPREAD))
            if (len(found), -off) > (len(best[1]), -best[2]):
                best = (name, found, off)
    return best[0], best[1]


def tracks(looks):
    """Steady lines sorted by direction, each with what it sounds like."""
    lines = sorted(steady_lines(looks), key=lambda line: -line["level"])
    groups = []
    for line in lines:
        group = next((g for g in groups if abs(turn_between(line["bearing"], g[0]["bearing"])) <= 5.0), None)
        if group is None:
            groups.append([line])
        else:
            group.append(line)
    found = []
    for group in groups:
        ship = fits_ship(group)
        name, submarine = fits_submarine(group)
        # A submarine needs two lines that belong together, one of which no ship explains.
        is_submarine = len(submarine) >= 2 and bool(submarine - ship)
        chosen = [group[i] for i in submarine] if is_submarine else group
        weights = [10 ** (line["level"] / 10) * line["hz"] for line in chosen]
        middle = chosen[0]["bearing"]
        bearing = middle + sum(w * turn_between(line["bearing"], middle) for w, line in zip(weights, chosen)) / sum(weights)
        found.append({
            "bearing": bearing % 360.0, "lines": sorted(line["hz"] for line in chosen),
            "level": max(line["level"] for line in chosen),
            "kind": "SUBMARINE" if is_submarine else "SHIP" if len(ship) >= 2 else "UNKNOWN",
            "like": name if is_submarine else "",
        })
    return sorted(found, key=lambda track: (track["kind"] != "SUBMARINE", track["bearing"]))


def _vector(lat, lon):
    lat, lon = math.radians(lat), math.radians(lon)
    return np.array((math.cos(lat) * math.cos(lon), math.cos(lat) * math.sin(lon), math.sin(lat)))


def _place(vector):
    return math.degrees(math.asin(max(-1.0, min(1.0, vector[2])))), math.degrees(math.atan2(vector[1], vector[0]))


def _heading(lat, lon, bearing):
    lat, lon, bearing = math.radians(lat), math.radians(lon), math.radians(bearing)
    north = np.array((-math.sin(lat) * math.cos(lon), -math.sin(lat) * math.sin(lon), math.cos(lat)))
    east = np.array((-math.sin(lon), math.cos(lon), 0.0))
    return north * math.cos(bearing) + east * math.sin(bearing)


def along(lat, lon, bearing, distance_nm):
    angle = distance_nm / EARTH_NM
    return _place(_vector(lat, lon) * math.cos(angle) + _heading(lat, lon, bearing) * math.sin(angle))


def crossing(first, bearing1, second, bearing2):
    """Where two bearings meet, as (lat, lon), or None if they don't within range."""
    a, b = _vector(*first), _vector(*second)
    heading1, heading2 = _heading(*first, bearing1), _heading(*second, bearing2)
    point = np.cross(np.cross(a, heading1), np.cross(b, heading2))
    size = float(np.linalg.norm(point))
    if size < 1e-9:
        return None
    point /= size
    if point @ a < 0:
        point = -point
    if point @ heading1 <= 0 or point @ heading2 <= 0:
        return None
    if min(point @ a, point @ b) < math.cos(MAX_RANGE_NM / EARTH_NM):
        return None
    return _place(point)


def area_from(first, bearing1, second, bearing2):
    """(middle, four corners) of the place both arrays point at, or None."""
    middle = crossing(first, bearing1, second, bearing2)
    if middle is None:
        return None
    at = _vector(*middle)
    lines = [np.cross(_vector(*place), at) for place in (first, second)]
    sizes = [float(np.linalg.norm(line)) for line in lines]
    if min(sizes) < 1e-6:
        return None
    angle = math.degrees(math.acos(max(-1.0, min(1.0, float(lines[0] @ lines[1]) / (sizes[0] * sizes[1])))))
    if not MIN_CROSSING_DEG <= angle <= 180.0 - MIN_CROSSING_DEG:
        return None
    error = BEARING_ERROR_DEG
    corners = [
        crossing(first, bearing1 + one * error, second, bearing2 + two * error)
        for one, two in ((-1, -1), (-1, 1), (1, 1), (1, -1))
    ]
    return None if None in corners else (middle, corners)


def distance_nm(a, b):
    return EARTH_NM * math.acos(max(-1.0, min(1.0, float(_vector(*a) @ _vector(*b)))))


def same_boat(one, two):
    """Two arrays hear the same lines, allowing for Doppler. One of them is enough to know what it is."""
    if "SHIP" in (one["kind"], two["kind"]):
        return False
    shared = sum(any(near(a, b, SAME_LINE * 2) for b in two["lines"]) for a in one["lines"])
    return shared >= 1 and (one["like"] == two["like"] or not (one["like"] and two["like"]) or shared >= 2)


def fixes(heard, is_sea=lambda lat, lon: True):
    """heard: [((lat, lon), tracks)] per array. Areas where two arrays agree on a submarine, smallest first,
    and (array number, track) for the submarine bearings that no other array could cross."""
    marked = [(i, place, track) for i, (place, items) in enumerate(heard) for track in items]
    found = []
    for index, (i, place1, one) in enumerate(marked):
        for j, place2, two in marked[index + 1:]:
            if i == j or not (one["like"] or two["like"]) or not same_boat(one, two):
                continue
            result = area_from(place1, one["bearing"], place2, two["bearing"])
            if result is None or not is_sea(*result[0]):
                continue
            middle, corners = result
            spread = max(distance_nm(middle, corner) for corner in corners)
            found.append({"middle": middle, "corners": corners, "spread": spread, "like": one["like"] or two["like"], "from": [i, j], "tracks": (id(one), id(two))})
    found.sort(key=lambda item: item["spread"])
    kept, used = [], set()
    for item in found:
        near_kept = any(distance_nm(item["middle"], other["middle"]) <= item["spread"] + other["spread"] for other in kept)
        if used.isdisjoint(item["tracks"]) and not near_kept:
            kept.append(item)
        if near_kept or item in kept:
            used.update(item["tracks"])
    return kept, [(i, track) for i, _, track in marked if track["like"] and id(track) not in used]


def wedge(place, bearing):
    """The long thin area that one bearing gives."""
    return [tuple(place)] + [along(*place, bearing + off, WEDGE_NM) for off in (-BEARING_ERROR_DEG, 0.0, BEARING_ERROR_DEG)]


# --- Plaindress messages ---

def _position(lat, lon):
    def part(value, digits, letters):
        minutes = round(abs(value) * 60)
        return f"{minutes // 60:0{digits}d}{minutes % 60:02d}{letters[value < 0]}"
    return f"{part(lat, 2, 'NS')} {part(lon, 3, 'EW')}"


def write_message(contacts, serial, heard_at, now):
    """contacts: {"label", "like", "arrays", "bearing" or None, "points"}. Times are UTC."""
    time_heard = heard_at.strftime("%H%MZ")
    lines = []
    for number, contact in enumerate(contacts, 1):
        lines += [
            f"{number}. POSSUB {contact['label']}. ACOUSTIC SIGNATURE {contact['like']}.",
            f"HEARD AT {time_heard} BY {' AND '.join(contact['arrays'])}." +
            (f" BEARING {round(contact['bearing']) % 360:03d}." if contact["bearing"] is not None else ""),
            f"AREA OF {len(contact['points'])} POINTS:",
        ]
        places = [_position(*point) for point in contact["points"]]
        lines += ["  ".join(places[i:i + 2]) for i in range(0, len(places), 2)]
    return hf_comms.clean_text("\n".join([
        f"VZCZCIUS{100 + serial % 900:03d}",
        "(FIGS)JJJJJSSSSS(LTRS)PP ALL AIRCRAFT",
        f"DE IUSS {serial % 1000:03d} {hf_comms.dtg(now)}",
        "ZNR UUUUU",
        f"P {hf_comms.dtg(now)}",
        "FM IUSS",
        "TO ALL AIRCRAFT",
        "BT",
        "PRIORITY",
        *lines,
        f"ALLOW {DRIFT_KT:.0f} NM FOR EACH HOUR SINCE {time_heard}.",
        "BT",
        "NNNN",
    ]).upper())


def read_message(text):
    """The areas in a message, leaving out any that didn't come through whole."""
    areas = []
    pattern = r"^\d+\. POSSUB (IUSS \d+)\. .*\nHEARD AT (\d{4}Z) .*\nAREA OF (\d+) POINTS:\n((?:\d{4}[NS] \d{5}[EW](?:  |\n))+)"
    for label, heard, count, places in re.findall(pattern, text, re.MULTILINE):
        points = [
            ((int(a) + int(b) / 60) * (-1 if ns == "S" else 1), (int(c) + int(d) / 60) * (-1 if ew == "W" else 1))
            for a, b, ns, c, d, ew in re.findall(r"(\d\d)(\d\d)([NS]) (\d{3})(\d\d)([EW])", places)
        ]
        if len(points) == int(count):
            areas.append({"label": label, "time": heard, "points": points})
    return areas


def load_arrays(items):
    """Arrays from the scenario, or the usual ones."""
    arrays = []
    for item in items if isinstance(items, list) else []:
        try:
            lat, lon = float(item["lat"]), float(item["lon"])
            if abs(lat) <= 85 and abs(lon) <= 180:
                arrays.append((str(item.get("name") or f"ARRAY {len(arrays) + 1}").upper()[:12], lat, lon))
        except (AttributeError, KeyError, TypeError, ValueError):
            continue
    return arrays[:8] or [tuple(item) for item in DEFAULT_ARRAYS]
