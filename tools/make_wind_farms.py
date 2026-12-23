"""Make assets/wind_farms.json, the offshore wind farms the sea radar and IR camera show.

    python tools/make_wind_farms.py REPD_Publication.csv powerplants.csv

REPD is the UK government's Renewable Energy Planning Database (Open Government
Licence v3.0). It gives a position and the number of turbines for each UK farm.
powerplants.csv is from PyPSA/powerplantmatching (CC BY 4.0). For Germany it has
every turbine at its registered position; elsewhere one position for a farm.

Farms without turbine positions are laid out in rows around their centre, at the
usual spacing, so the farm is in the right place but its rows are not the real ones.
"""
import csv
import json
import math
import os
import re
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# Wrong or repeated in powerplants.csv: on land, or another farm's place.
SKIP = {
    "Ferme Eolienne De Vent Des Iles", "Parc Eolien En Mer De La Baie De St Brieuc", "Vanern Wind Farm",
    "Amazon Shell Hkn Offshore Wind Farm", "Luchterduinen Wind Farm", "Borssele Offshore Wind Farm 740",
    "Beaufort Wind Farm", "Belwind Offshore Wind", "Offshore Wind", "Noordoostpolder Westermeerwind Windpark",
    "Irene Vorrink Wind Farm", "Windplanblauw Offshore Wind Farm", "Dronten Offshore Wind Farm",
    "Nop Agrowind Wind Farm", "Borssele Site Wind Farm", "Hollandse Kust Zuid Wind Farm 735",
}


# The database gives a point on the cable or the shore for these. Published positions,
# good to a mile or two. Race Bank, East Anglia 1 and Westermost Rough are approximate.
MOVED = {
    "Dudgeon": (53.257, 1.385), "Humber Gateway": (53.644, 0.293), "Hornsea 1": (53.885, 1.791), "Triton Knoll": (53.40, 0.90),
    "Race Bank": (53.276, 0.841), "East Anglia 1": (52.234, 2.480), "Westermost Rough": (53.805, 0.149),
}


def number(text):
    try:
        return float(str(text).replace(",", ""))
    except ValueError:
        return 0.0


def grid_to_latlon(east, north):
    """British National Grid metres to WGS84 degrees, good to a few metres."""
    a, b, f0 = 6377563.396, 6356256.909, 0.9996012717
    lat0, lon0, n0, e0 = math.radians(49), math.radians(-2), -100000.0, 400000.0
    e2 = 1 - b * b / (a * a)
    n = (a - b) / (a + b)
    lat, m = lat0, 0.0
    while north - n0 - m >= 1e-5:
        lat += (north - n0 - m) / (a * f0)
        d, s = lat - lat0, lat + lat0
        m = b * f0 * (
            (1 + n + 1.25 * n**2 + 1.25 * n**3) * d - (3 * n + 3 * n**2 + 21 / 8 * n**3) * math.sin(d) * math.cos(s)
            + (15 / 8 * n**2 + 15 / 8 * n**3) * math.sin(2 * d) * math.cos(2 * s) - 35 / 24 * n**3 * math.sin(3 * d) * math.cos(3 * s))
    sin, cos, tan = math.sin(lat), math.cos(lat), math.tan(lat)
    nu = a * f0 / math.sqrt(1 - e2 * sin * sin)
    rho = a * f0 * (1 - e2) / (1 - e2 * sin * sin) ** 1.5
    eta = nu / rho - 1
    de = east - e0
    out_lat = lat - tan / (2 * rho * nu) * de**2 + tan / (24 * rho * nu**3) * (5 + 3 * tan**2 + eta - 9 * tan**2 * eta) * de**4
    out_lon = lon0 + de / (cos * nu) - de**3 / (6 * cos * nu**3) * (nu / rho + 2 * tan**2) + de**5 / (120 * cos * nu**5) * (5 + 28 * tan**2 + 24 * tan**4)
    # Airy 1830 to WGS84
    nu = a / math.sqrt(1 - e2 * math.sin(out_lat) ** 2)
    x, y, z = nu * math.cos(out_lat) * math.cos(out_lon), nu * math.cos(out_lat) * math.sin(out_lon), (1 - e2) * nu * math.sin(out_lat)
    s = 1 - 20.4894e-6
    rx, ry, rz = (math.radians(v / 3600) for v in (0.1502, 0.2470, 0.8421))
    x, y, z = 446.448 + s * x - rz * y + ry * z, -125.157 + rz * x + s * y - rx * z, 542.060 - ry * x + rx * y + s * z
    a, e2 = 6378137.0, 0.00669437999014
    p = math.hypot(x, y)
    lat = math.atan2(z, p * (1 - e2))
    for _ in range(6):
        nu = a / math.sqrt(1 - e2 * math.sin(lat) ** 2)
        lat = math.atan2(z + e2 * nu * math.sin(lat), p)
    return math.degrees(lat), math.degrees(math.atan2(y, x))


def usual_turbine_mw(year):
    return 2.0 if year < 2006 else 3.3 if year < 2014 else 6.0 if year < 2019 else 8.4 if year < 2022 else 11.0


def layout(lat, lon, count, spacing_m, seed):
    """Rows of turbines filling an oval round the centre."""
    turn = math.radians((seed * 47) % 90)
    side = int(math.sqrt(count) * 1.8) + 3
    spots = []
    for row in range(-side, side + 1):
        for column in range(-side, side + 1):
            x, y = (column + 0.5 * (row % 2)) * spacing_m, row * spacing_m * 0.9
            spots.append((math.hypot(x / 1.35, y), x, y))
    spots.sort()
    out = []
    for _, x, y in spots[:count]:
        e, n = x * math.cos(turn) - y * math.sin(turn), x * math.sin(turn) + y * math.cos(turn)
        out.append((lat + n / 111195.0, lon + e / (111195.0 * math.cos(math.radians(lat)))))
    return out


def inside(lat, lon, polygons):
    hit = False
    for ring, (south, north, west, east) in polygons:
        if not (south <= lat <= north and west <= lon <= east):
            continue
        j = len(ring) - 1
        for i in range(len(ring)):
            (x1, y1), (x2, y2) = ring[i][:2], ring[j][:2]
            if (y1 > lat) != (y2 > lat) and lon < (x2 - x1) * (lat - y1) / (y2 - y1) + x1:
                hit = not hit
            j = i
    return hit


def land():
    sys.path.insert(0, ROOT)
    source = open(os.path.join(ROOT, "vASW.py"), encoding="utf-8").read()
    path = re.search(r'^LAND_FILE\s*=\s*(.+)$', source, re.M).group(1)
    path = os.path.join(ROOT, *re.findall(r'"([^"]+)"', path)[-1:][0].split("/"))
    if not os.path.exists(path):
        path = os.path.join(ROOT, "assets", os.path.basename(path))
    out = []
    for feature in json.load(open(path, encoding="utf-8"))["features"]:
        shape = feature["geometry"]
        parts = [shape["coordinates"]] if shape["type"] == "Polygon" else shape["coordinates"]
        for part in parts:
            xs, ys = [p[0] for p in part[0]], [p[1] for p in part[0]]
            out.append((part[0], (min(ys), max(ys), min(xs), max(xs))))
    return out


def main(repd, plants):
    farms = {}

    def add(name, lat, lon, count, mw, tip=0.0, exact=None, check=True):
        rotor = 62.0 * math.sqrt(mw)
        farms[name] = {"name": name, "check": check, "rotor": round(rotor), "tip": round(tip or rotor + 25), "exact": bool(exact),
                       "turbines": exact or layout(lat, lon, count, 7 * rotor, len(farms) + 1)}

    race = 0
    for row in csv.DictReader(open(repd, encoding="latin1")):
        if "ffshore" not in row["Technology Type"] or row["Development Status (short)"] != "Operational":
            continue
        name = re.sub(r"\s*\(.*", "", row["Site Name"]).strip()
        lat, lon = grid_to_latlon(number(row["X-coordinate"]), number(row["Y-coordinate"]))
        count = int(number(row["No. of Turbines"]))
        mw = number(row["Turbine Capacity (MW)"]) or number(row["Installed Capacity (MWelec)"]) / max(1, count)
        if name.startswith("Race Bank"):  # two halves at one position
            race += count
            count, name = race, "Race Bank"
        lat, lon = next((place for start, place in MOVED.items() if name.startswith(start)), (lat, lon))
        add(name, lat, lon, count, mw, number(row["Height of Turbines (m)"]), check=False)

    german = {}
    for row in csv.DictReader(open(plants, encoding="utf-8")):
        if row["Fueltype"] != "Wind" or "ffshore" not in row["Technology"] or row["Country"] == "United Kingdom":
            continue
        name, mw, year = row["Name"], number(row["Capacity"]), number(row["DateIn"])
        if not 1990 < year <= 2025 or name in SKIP or f"{name} {mw:.0f}" in SKIP or not row["lat"]:
            continue
        lat, lon = number(row["lat"]), number(row["lon"])
        if row["Country"] == "Germany":
            german.setdefault((name, mw), []).append((lat, lon))
            continue
        each = usual_turbine_mw(year)
        label = name if name not in farms else f"{name} {year:.0f}"
        if label not in farms:
            add(label, lat, lon, max(1, round(mw / each)), min(each, mw))
    for (name, mw), places in german.items():
        add(f"{name} {mw:g} MW", 0, 0, len(places), mw, exact=places)

    polygons, out, dropped = land(), [], 0
    for farm in farms.values():
        wet = [place for place in farm["turbines"] if not farm["check"] or not inside(*place, polygons)]  # the coast is too rough to check UK farms against
        dropped += len(farm["turbines"]) - len(wet)
        if wet:
            farm.pop("check")
            out.append(dict(farm, turbines=[[round(a, 5), round(b, 5)] for a, b in wet]))
    path = os.path.join(ROOT, "assets", "wind_farms.json")
    with open(path, "w", encoding="utf-8") as f:
        json.dump(out, f, separators=(",", ":"))
    print(len(out), "farms,", sum(len(f["turbines"]) for f in out), "turbines,", dropped, "dropped on land,", os.path.getsize(path), "bytes")
    for farm in out:
        if not farm["exact"]:
            print(f'{farm["name"][:40]:40} {len(farm["turbines"]):4} {farm["turbines"][0]} tip {farm["tip"]}')


if __name__ == "__main__":
    main(*sys.argv[1:3])
