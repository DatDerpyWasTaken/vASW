"""Make assets/coast.npz, the detailed land outline for the sea radar and IR camera.

    python tools/make_coast.py ne_10m_land.geojson ne_10m_minor_islands.geojson

Natural Earth 1:10m land, which is in the public domain.
"""
import json
import os
import sys

import numpy as np

rings = []
for path in sys.argv[1:]:
    with open(path, encoding="utf-8") as f:
        for feature in json.load(f)["features"]:
            shape = feature["geometry"]
            for part in [shape["coordinates"]] if shape["type"] == "Polygon" else shape["coordinates"]:
                rings += [np.round(np.array(ring, float)[:, :2] * 5000).astype(np.int32) for ring in part]
starts = np.cumsum([0] + [len(ring) for ring in rings]).astype(np.int32)
points = np.concatenate(rings)
out = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "assets", "coast.npz")
np.savez_compressed(out, steps=np.diff(points, axis=0, prepend=[[0, 0]]).astype(np.int32), starts=starts)
print(len(rings), "outlines,", len(points), "points,", os.path.getsize(out), "bytes")
