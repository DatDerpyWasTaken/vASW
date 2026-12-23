"""Noise from merchant ships at any place in the world.

The map is made by tools/make_shipping_noise.py from the World Bank / IMF
"Global Shipping Traffic Density" data (AIS positions, 2015-2021, CC BY 4.0)."""
import functools
import math
import os

import numpy as np

FILE = os.path.join("assets", "shipping_noise.npz")
USUAL_DB = 56.0  # at 100 Hz and below, on the scale vASW uses, where the map isn't known


def load(path=FILE):
    try:
        with np.load(path) as data:
            return {"db": data["db"].astype(np.float32) / 4.0, "south": float(data["south"]), "west": float(data["west"]), "step": float(data["step"])}
    except (OSError, KeyError, ValueError) as exc:
        print(f"Shipping noise map was not loaded: {exc}")
        return None


noise_map = load()


@functools.lru_cache(maxsize=50000)
def _level(lat, lon):
    grid = noise_map["db"]
    row = min(max((lat - noise_map["south"]) / noise_map["step"], 0.0), grid.shape[0] - 1.0)
    col = ((lon - noise_map["west"]) / noise_map["step"]) % grid.shape[1]
    r0, c0 = min(int(row), grid.shape[0] - 2), int(col) % grid.shape[1]
    c1 = (c0 + 1) % grid.shape[1]  # the map goes all the way round
    fr, fc = row - r0, col - int(col)
    return float(
        (grid[r0, c0] * (1 - fc) + grid[r0, c1] * fc) * (1 - fr) + (grid[r0 + 1, c0] * (1 - fc) + grid[r0 + 1, c1] * fc) * fr
    )


def level_db(place):
    """Shipping noise at 100 Hz and below, at (lat, lon)."""
    if noise_map is None or place is None:
        return USUAL_DB
    try:
        lat, lon = float(place[0]), float(place[1])
        if not (math.isfinite(lat) and math.isfinite(lon)):
            return USUAL_DB
        return _level(round(lat, 2), round(lon, 2))
    except (TypeError, ValueError, IndexError):
        return USUAL_DB


def describe(place):
    level = level_db(place)
    return "HEAVY" if level >= 56.5 else "BUSY" if level >= 54.0 else "MODERATE" if level >= 51.5 else "LIGHT"
