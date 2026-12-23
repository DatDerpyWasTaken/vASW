"""Where the land is, in enough detail for a radar picture. From assets/coast.npz (see tools/make_coast.py)."""
import math
import os
from threading import Lock

import numpy as np

_edges = None
_lock = Lock()


def _load():
    global _edges
    with _lock:
        if _edges is None:
            try:
                with np.load(os.path.join(os.path.dirname(os.path.abspath(__file__)), "assets", "coast.npz")) as data:
                    points, starts = np.cumsum(data["steps"], axis=0) / 5000.0, data["starts"]
                keep = np.ones(len(points) - 1, bool)
                keep[starts[1:-1] - 1] = False  # no line from one outline to the next
                rows = np.concatenate([points[:-1], points[1:]], axis=1)[keep].astype(np.float32)
                _edges = rows[rows[:, 1] != rows[:, 3]]
            except (OSError, KeyError, ValueError) as exc:
                print(f"Coast not loaded: {exc}")
                _edges = np.zeros((0, 4), np.float32)
    return _edges


def mask(lat, lon, half_m, size):
    """Land in a square centred here, as rows from south to north and columns from west to east. None if it is all sea."""
    edges = _load()
    cell = 2 * half_m / size
    tall, wide = cell / 111195.0, cell / (111195.0 * max(0.05, math.cos(math.radians(lat))))
    south, west = lat - (size / 2 - 0.5) * tall, lon - (size / 2 - 0.5) * wide
    low, high = np.minimum(edges[:, 1], edges[:, 3]), np.maximum(edges[:, 1], edges[:, 3])
    near = edges[(high >= south) & (low <= south + size * tall) & (np.minimum(edges[:, 0], edges[:, 2]) <= west + size * wide)].astype(float)
    if not len(near):
        return None
    y1, y2 = (near[:, 1] - south) / tall, (near[:, 3] - south) / tall
    first = np.maximum(np.ceil(np.minimum(y1, y2)), 0).astype(int)
    last = np.minimum(np.ceil(np.maximum(y1, y2)), size).astype(int)  # rows from first up to last cross this line
    many = np.maximum(last - first, 0)
    which = np.repeat(np.arange(len(near)), many)
    if not len(which):
        return None
    row = first[which] + np.arange(len(which)) - np.repeat(np.cumsum(many) - many, many)
    x1, x2 = (near[:, 0] - west) / wide, (near[:, 2] - west) / wide
    x = x1[which] + (row - y1[which]) / (y2 - y1)[which] * (x2 - x1)[which]
    column = np.clip(np.ceil(x), 0, size).astype(int)
    crossings = np.bincount(row * (size + 1) + column, minlength=size * (size + 1)).reshape(size, size + 1)
    land = (np.cumsum(crossings, axis=1)[:, :size] & 1).astype(bool)
    return land if land.any() else None
