"""UK danger areas, saved from openAIP (https://www.openaip.net, CC BY-NC 4.0)."""
import json
import os

import numpy as np

FILE = os.path.join("assets", "uk_danger_areas.json")
DANGER = 2
FEET_PER_METRE = 3.28084


def limit_text(limit, lower):
    try:
        value, unit, datum = float(limit["value"]), int(limit["unit"]), int(limit["referenceDatum"])
    except (KeyError, TypeError, ValueError):
        return "?"
    if lower and value <= 0:
        return "SFC"
    if unit == 6:
        return f"FL{value:03.0f}"
    feet = value * FEET_PER_METRE if unit == 0 else value
    return f"{feet:.0f}FT" + (" AGL" if datum == 0 else "")


def parse(items):
    """Turn openAIP items into areas, leaving out any that make no sense."""
    areas = []
    for item in items if isinstance(items, list) else []:
        try:
            if item["type"] != DANGER or item["geometry"]["type"] != "Polygon":
                continue
            ring = np.array([point[:2] for point in item["geometry"]["coordinates"][0]], dtype=float)
            if ring.ndim != 2 or len(ring) < 4 or not np.all(np.isfinite(ring)):
                continue
            if np.any(np.abs(ring[:, 0]) > 180) or np.any(np.abs(ring[:, 1]) > 90):
                continue
            if np.ptp(ring[:, 0]) > 180:  # crosses the date line
                ring[:, 0] = np.where(ring[:, 0] < 0, ring[:, 0] + 360, ring[:, 0])
            if np.any(ring[0] != ring[-1]):
                ring = np.vstack((ring, ring[:1]))
            areas.append({
                "name": str(item.get("name") or "DANGER AREA").upper()[:40],
                "limits": f"{limit_text(item.get('lowerLimit'), True)}-{limit_text(item.get('upperLimit'), False)}",
                "notam": bool(item.get("byNotam")),
                "points": ring,  # longitude, latitude
                "low": ring.min(axis=0), "high": ring.max(axis=0),
            })
        except (KeyError, TypeError, ValueError, IndexError):
            continue
    return areas


def load():
    """The areas in the file, or none if it is missing or damaged."""
    try:
        with open(FILE, encoding="utf-8") as f:
            return parse(json.load(f)["items"])
    except (OSError, ValueError, KeyError, TypeError) as exc:
        print(f"Danger areas were not loaded: {exc}")
        return []


def areas_at(areas, lat, lon):
    found = []
    for area in areas:
        x = lon + 360 if area["high"][0] > 180 and lon < 0 else lon
        if not (area["low"][0] <= x <= area["high"][0] and area["low"][1] <= lat <= area["high"][1]):
            continue
        ax, ay = area["points"][:-1].T
        bx, by = area["points"][1:].T
        crosses = (ay > lat) != (by > lat)
        edge = np.where(crosses, (bx - ax) * (lat - ay) / np.where(by == ay, 1.0, by - ay) + ax, 0.0)
        if np.count_nonzero(crosses & (x < edge)) % 2:
            found.append(area)
    return found


def describe(area):
    return f"{area['name']} {area['limits']}" + (" NOTAM" if area["notam"] else "")


def radar_points(points, lat, lon):
    """Great circle position of each point from here, in NM east and north."""
    lon2, lat2 = np.radians(points[:, 0]), np.radians(points[:, 1])
    lat1, dlon = np.radians(lat), lon2 - np.radians(lon)
    a = np.sin((lat2 - lat1) / 2) ** 2 + np.cos(lat1) * np.cos(lat2) * np.sin(dlon / 2) ** 2
    distance = 2 * 3440.065 * np.arcsin(np.sqrt(np.clip(a, 0, 1)))
    bearing = np.arctan2(np.sin(dlon) * np.cos(lat2), np.cos(lat1) * np.sin(lat2) - np.sin(lat1) * np.cos(lat2) * np.cos(dlon))
    return np.column_stack((np.sin(bearing) * distance, np.cos(bearing) * distance))


def clip_to_circle(points, radius, joins=()):
    """The parts of a line inside a circle around (0, 0), as (start, end) arrays."""
    start, step = points[:-1], np.diff(points, axis=0)
    if len(joins):
        step[joins] = 0.0  # no line here
    a = (step ** 2).sum(axis=1)
    b = (start * step).sum(axis=1)
    c = (start ** 2).sum(axis=1) - radius ** 2
    inside = b * b - a * c
    keep = (a > 0) & (inside > 0)
    start, step, a, b, root = start[keep], step[keep], a[keep], b[keep], np.sqrt(inside[keep])
    t0, t1 = np.maximum(0, (-b - root) / a), np.minimum(1, (-b + root) / a)
    keep = t1 > t0
    start, step, t0, t1 = start[keep], step[keep], t0[keep, None], t1[keep, None]
    return start + step * t0, start + step * t1
