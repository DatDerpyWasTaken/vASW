"""POSSUB areas: read coordinates in most written forms and turn them into a polygon."""
import math
import re

MAX_POINTS = 100
MAX_RADIUS_NM = 600.0
EARTH_NM = 3440.065
HELP = "Use 54.2, -5.1 or 54.2N 5.1W or 5412N 00506W."


class BadCoordinates(ValueError):
    """The text can't be read; the message is for the player."""


def _angle(numbers, axis):
    """Degrees from [54.2], [54, 12, 30], [5412.5] or [541230]."""
    limit = 90 if axis == "lat" else 180
    text = " ".join(numbers)
    if len(numbers) == 1:
        whole = numbers[0].split(".")[0]
        fraction = numbers[0][len(whole):]
        if len(whole) > (2 if axis == "lat" else 3):  # packed: DDMM, DDDMM, DDMMSS, DDDMMSS
            seconds = len(whole) >= 6
            cut = len(whole) - (4 if seconds else 2)
            if len(whole) > 7 or (axis == "lat" and cut != 2):
                raise BadCoordinates(f"Can't read {text}. {HELP}")
            numbers = [whole[:cut], whole[cut:cut + 2]] + ([whole[cut + 2:]] if seconds else [])
            numbers[-1] += fraction
    if len(numbers) > 3:
        raise BadCoordinates(f"Can't read {text}. {HELP}")
    parts = [float(number) for number in numbers]
    if any(part >= 60 for part in parts[1:]):
        raise BadCoordinates(f"{text}: minutes and seconds must be under 60.")
    value = sum(part / 60 ** index for index, part in enumerate(parts))
    if value > limit:
        raise BadCoordinates(f"{text} is not on the map. {HELP}")
    return value


def _with_letters(text):
    tokens = re.findall(r"\d+(?:\.\d+)?|[NSEW]", text)
    letter_first = tokens[0] in "NSEW"
    if letter_first == (tokens[-1] in "NSEW"):
        raise BadCoordinates(f"Every coordinate needs its N, S, E or W. {HELP}")
    angles = []
    letter, numbers = None, []

    def finish(letter, numbers):
        if not numbers:
            raise BadCoordinates(f"Every N, S, E or W needs a number. {HELP}")
        axis = "lat" if letter in "NS" else "lon"
        angles.append((axis, _angle(numbers, axis) * (-1 if letter in "SW" else 1)))

    for token in tokens:
        if token not in ("N", "S", "E", "W"):
            numbers.append(token)
            continue
        if letter_first:
            if letter is not None:
                finish(letter, numbers)
            letter = token
        else:
            finish(token, numbers)
        numbers = []
    if letter_first:
        finish(letter, numbers)
    if len(angles) % 2:
        raise BadCoordinates("One coordinate has no partner. Each point needs a latitude and a longitude.")
    points = []
    for first, second in zip(angles[::2], angles[1::2]):
        if first[0] == second[0]:
            raise BadCoordinates("Each point needs one N or S and one E or W.")
        pair = dict((first, second))
        points.append((pair["lat"], pair["lon"]))
    return points


def _signed(text, longitude_first):
    if re.search("[\u00b0'\"]", text):
        raise BadCoordinates("Degrees and minutes need N, S, E or W after them.")
    numbers = [float(re.sub(r"\s", "", number)) for number in re.findall(r"[-+]?\s*\d+(?:\.\d+)?", text)]
    if len(numbers) % 2:
        raise BadCoordinates("One coordinate has no partner. Each point needs a latitude and a longitude.")
    points = list(zip(numbers[::2], numbers[1::2]))
    if longitude_first:
        points = [(second, first) for first, second in points]
    for lat, lon in points:
        if abs(lat) > 90 or abs(lon) > 180:
            raise BadCoordinates(f"{lat:g}, {lon:g} is not on the map. {HELP}")
    return points


def parse(text):
    """Every point in the text as (lat, lon), in the order written."""
    text = str(text or "").upper()
    text = re.sub("[\u2212\u2010-\u2014]", "-", text)
    text = re.sub("[\u2032\u2019\u2018\u00b4`]", "'", text)
    text = re.sub("[\u2033\u201c\u201d]", '"', text)
    text = text.replace("\u00ba", "\u00b0")
    text = re.sub(r'"([A-Z]+)"', r" \1 ", text)  # names in JSON
    longitude_first = bool(re.search("POLYGON|COORDINATES", text))  # WKT and GeoJSON
    text = re.sub(r"\b(NORTH|SOUTH|EAST|WEST)\b", lambda match: match.group(1)[0], text)
    text = re.sub(r"(?m)^\s*\d{1,3}[.)]\s+(?=\S)", " ", text)  # 1. 2. 3.
    text = re.sub(r"\b(?:[A-Z]{2,}\s*|(?![NSEW])[A-Z])\d+\s*[:.)=]\s", " ", text)  # POINT 1:  P1:
    text = re.sub(r"[A-Z]{2,}", " ", text)  # LAT, LONG, DEG
    if not re.search(r"\d", text):
        raise BadCoordinates(f"Paste some coordinates first. {HELP}")
    stray = re.search(r"[A-Z]", re.sub("[NSEW]", "", text))
    if stray:
        raise BadCoordinates(f"Can't read the letter {stray.group(0)}. {HELP}")
    return _with_letters(text) if re.search("[NSEW]", text) else _signed(text, longitude_first)


def _crosses(a, b, c, d):
    def side(p, q, r):
        return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])
    return side(a, b, c) * side(a, b, d) < 0 and side(c, d, a) * side(c, d, b) < 0


def crosses_itself(points):
    count = len(points)
    return any(
        _crosses(points[i], points[(i + 1) % count], points[j], points[(j + 1) % count])
        for i in range(count) for j in range(i + 2, count) if (j + 1) % count != i
    )


def polygon(points):
    """(corners, put in order?) ready to draw: no repeats, and no crossed sides."""
    corners = []
    for point in points:
        if point not in corners:
            corners.append(point)
    if len(corners) < 3:
        raise BadCoordinates(f"An area needs at least 3 different points; this has {len(corners)}.")
    if len(corners) > MAX_POINTS:
        raise BadCoordinates(f"Too many points: {len(corners)}, {MAX_POINTS} at most.")
    if max(lon for _, lon in corners) - min(lon for _, lon in corners) > 180:
        raise BadCoordinates("The area can't cross the 180 degree line.")
    sorted_out = crosses_itself(corners)
    if sorted_out:
        lat0 = sum(lat for lat, _ in corners) / len(corners)
        lon0 = sum(lon for _, lon in corners) / len(corners)
        squeeze = math.cos(math.radians(lat0))
        corners.sort(key=lambda point: math.atan2((point[1] - lon0) * squeeze, point[0] - lat0))
    if area_nm2(corners) < 1e-4:
        raise BadCoordinates("Those points are all in one line, so there is no area.")
    return corners, sorted_out


def area_nm2(corners):
    lat0 = math.radians(sum(lat for lat, _ in corners) / len(corners))
    flat = [(lon * 60 * math.cos(lat0), lat * 60) for lat, lon in corners]
    return abs(sum(a[0] * b[1] - b[0] * a[1] for a, b in zip(flat, flat[1:] + flat[:1]))) / 2


def circle(lat, lon, radius_nm, count=36):
    """The corners of a circle: every one is radius_nm from the middle, starting north of it."""
    lat, lon, radius_nm = float(lat), float(lon), float(radius_nm)
    if not 0 < radius_nm <= MAX_RADIUS_NM:
        raise BadCoordinates(f"The radius must be from 0 to {MAX_RADIUS_NM:.0f} NM.")
    turn = radius_nm / EARTH_NM
    if not abs(lat) + math.degrees(turn) < 89 or not abs(lon) <= 180:
        raise BadCoordinates("The circle is not on the map.")
    middle, corners = math.radians(lat), []
    for index in range(count):
        bearing = 2 * math.pi * index / count
        up = math.asin(math.sin(middle) * math.cos(turn) + math.cos(middle) * math.sin(turn) * math.cos(bearing))
        across = math.atan2(math.sin(bearing) * math.sin(turn) * math.cos(middle), math.cos(turn) - math.sin(middle) * math.sin(up))
        corners.append((math.degrees(up), lon + math.degrees(across)))
    if any(abs(east) > 180 for _, east in corners):
        raise BadCoordinates("The circle can't cross the 180 degree line.")
    return corners


def write_position(lat, lon):
    """5412.50N 00506.20W"""
    text = []
    for value, width, letters in ((lat, 2, "NS"), (lon, 3, "EW")):
        degrees, minutes = divmod(round(abs(value) * 6000), 6000)
        text.append(f"{degrees:0{width}d}{minutes / 100:05.2f}{letters[value < 0]}")
    return " ".join(text)


def write_mark(area):
    """An area as text that read_marks() understands."""
    stamp = area["time"] if re.fullmatch(r"\d{4}Z", area["time"]) else ""
    lines = [f"{area['label']} {stamp}".strip()]
    if "circle" in area:
        lat, lon, radius = area["circle"]
        lines += [f"CENTRE {write_position(lat, lon)}", f"RADIUS {radius:.2f}".rstrip("0").rstrip(".") + " NM"]
    else:
        lines += [write_position(*point) for point in area["points"]]
    return "\n".join(lines)


HEADING = re.compile(r"(?mi)^[ \t>*]*((?:POSSUB|IUSS)[ \t]+\d{1,4})[ \t:]*(\d{4}Z)?[ \t*]*$")


def read_marks(text):
    """Every area in the text. Plain coordinates are one area with no label."""
    text = str(text or "").replace("\r\n", "\n").replace("\r", "\n")
    found = list(HEADING.finditer(text))
    parts = [
        (" ".join(match.group(1).upper().split()), (match.group(2) or "").upper(), text[match.end():after.start() if after else None])
        for match, after in zip(found, found[1:] + [None])
    ] or [("", "", text)]
    marks = []
    for label, stamp, body in parts:
        mark = {"label": label, "time": stamp}
        radius = re.search(r"(?i)\bRADIUS\s*:?\s*(\d+(?:\.\d+)?)\s*NM\b", body)
        if radius:
            points = parse(body[:radius.start()] + body[radius.end():])
            if len(points) != 1:
                raise BadCoordinates(f"A circle needs one position; this has {len(points)}.")
            mark["circle"] = (*points[0], float(radius.group(1)))
            mark["points"] = circle(*mark["circle"])
        else:
            mark["points"], _ = polygon(parse(body))
        marks.append(mark)
    return marks


def inside(points, lat, lon):
    """Is the position in the area?"""
    found = False
    for (lat1, lon1), (lat2, lon2) in zip(points[-1:] + points[:-1], points):
        if (lat1 > lat) != (lat2 > lat) and lon < lon1 + (lat - lat1) / (lat2 - lat1) * (lon2 - lon1):
            found = not found
    return found


def edge_distance_nm(points, lat, lon):
    """How far the position is from the nearest side."""
    squeeze = 60 * math.cos(math.radians(lat))
    flat = [((east - lon) * squeeze, (north - lat) * 60) for north, east in points]
    nearest = math.inf
    for (x1, y1), (x2, y2) in zip(flat[-1:] + flat[:-1], flat):
        dx, dy = x2 - x1, y2 - y1
        length = dx * dx + dy * dy
        part = max(0.0, min(1.0, -(x1 * dx + y1 * dy) / length)) if length else 0.0
        nearest = min(nearest, math.hypot(x1 + part * dx, y1 + part * dy))
    return nearest


def load(items):
    """Saved or received areas, leaving out any that make no sense."""
    areas = []
    for item in items if isinstance(items, list) else []:
        try:
            names = {"label": str(item.get("label") or "POSSUB")[:20], "time": str(item.get("time") or "")[:8]}
            if item.get("circle"):
                lat, lon, radius = item["circle"]
                middle = (float(lat), float(lon), float(radius))
                areas.append({**names, "points": circle(*middle), "circle": middle})
                continue
            corners = [(float(point[0]), float(point[1])) for point in item["points"][:MAX_POINTS + 1]]
            if not all(abs(lat) <= 90 and abs(lon) <= 180 for lat, lon in corners):
                continue
            corners, _ = polygon(corners)
            areas.append({**names, "points": corners})
        except (AttributeError, KeyError, TypeError, ValueError, IndexError):
            continue
    return areas[:50]


def clip(points, width, height):
    """Cut a polygon to the screen, so zooming right in never draws a huge shape."""
    for axis, edge, keep_above in ((0, 0.0, True), (0, float(width), False), (1, 0.0, True), (1, float(height), False)):
        cut = []
        for start, end in zip(points[-1:] + points[:-1], points):
            start_in = (start[axis] >= edge) == keep_above or start[axis] == edge
            end_in = (end[axis] >= edge) == keep_above or end[axis] == edge
            if start_in != end_in:
                part = (edge - start[axis]) / (end[axis] - start[axis])
                cut.append(tuple(start[k] + part * (end[k] - start[k]) for k in (0, 1)))
            if end_in:
                cut.append(tuple(end))
        points = cut
        if not points:
            break
    return points
