"""Offshore wind farms, from assets/wind_farms.json (see tools/make_wind_farms.py)."""
import json
import math
import os

import numpy as np

_farms = None


def load(path=None):
    """[(names, positions (N, 2), tip heights, rotor widths)] as flat arrays."""
    global _farms
    path = path or os.path.join(os.path.dirname(os.path.abspath(__file__)), "assets", "wind_farms.json")
    try:
        with open(path, encoding="utf-8") as f:
            farms = json.load(f)
    except (OSError, ValueError) as exc:
        print(f"Wind farms not loaded: {exc}")
        farms = []
    places = [place for farm in farms for place in farm["turbines"]]
    _farms = {
        "farms": farms,
        "places": np.array(places, float).reshape(-1, 2),
        "tip": np.array([farm["tip"] for farm in farms for _ in farm["turbines"]], float),
        "rotor": np.array([farm["rotor"] for farm in farms for _ in farm["turbines"]], float),
    }
    return _farms


def near(lat, lon, range_m, most=1500):
    """Turbines within range_m: (east, north, tip, rotor) in metres, nearest first."""
    data = _farms or load()
    if not len(data["places"]):
        return np.zeros((0, 4))
    north = (data["places"][:, 0] - lat) * 111195.0
    east = (data["places"][:, 1] - lon) * 111195.0 * math.cos(math.radians(lat))
    away = np.hypot(east, north)
    pick = np.nonzero(away <= range_m)[0]
    pick = pick[np.argsort(away[pick])][:most]
    return np.column_stack([east[pick], north[pick], data["tip"][pick], data["rotor"][pick]])
