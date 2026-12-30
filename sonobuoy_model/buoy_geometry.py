"""Shapes for the vASW sonobuoy: falling, under its parachute, splashing and afloat.

Everything is built from numbers, after the photos in reference/. Metres, +Y up,
+Z forward. The falling shapes have their origin at the middle of the tube, the
ones at the sea have it on the waterline.
"""
import math
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "usv_model"))
from usv_geometry import Mesh, normalise  # noqa: E402

LENGTH = 0.914  # A size: 36 in long, 4 7/8 in across
RADIUS = 0.0619
TOP = LENGTH / 2
SPREAD = 0.80  # side of the open canopy: about what holds 17 kg to 30 m/s
LINE = 0.95  # from the tube's rim up to the canopy's corners

# colour (linear), metal, roughness
MATERIALS = {
    "tube": ((0.012, 0.012, 0.014), 0.0, 0.42),
    "rim": ((0.16, 0.035, 0.30), 0.0, 0.5),  # the purple collar on USS Howard's buoy
    "inside": ((0.05, 0.05, 0.05), 0.0, 0.9),
    "metal": ((0.55, 0.56, 0.58), 0.9, 0.35),
    "label": ((0.78, 0.78, 0.76), 0.0, 0.7),
    "print": ((0.02, 0.02, 0.02), 0.0, 0.8),
    "red": ((0.55, 0.02, 0.02), 0.0, 0.5),
    "canopy": ((0.60, 0.60, 0.57), 0.0, 0.85),
    "cord": ((0.62, 0.61, 0.56), 0.0, 0.9),
    "float": ((0.90, 0.20, 0.01), 0.0, 0.55),
    "aerial": ((0.02, 0.02, 0.02), 0.2, 0.5),
    "water": ((0.80, 0.86, 0.90), 0.0, 0.35),
    "foam": ((0.80, 0.85, 0.87), 0.0, 0.95),
}
EXTRA = {
    "canopy": {"doubleSided": True},
    "foam": {"doubleSided": True, "alphaMode": "BLEND", "pbrMetallicRoughness": {"baseColorFactor": [0.80, 0.85, 0.87, 0.55], "metallicFactor": 0.0, "roughnessFactor": 0.95}},
}


def turned(mesh, material, profile, sides, centre=(0, 0)):
    """A shape turned on a lathe. profile: (radius, height) points, upwards for an outer face."""
    profile = np.asarray(profile, float)
    angles = np.linspace(0, 2 * math.pi, sides + 1)
    around = np.stack([np.cos(angles), np.sin(angles)], 1)
    for (r0, y0), (r1, y1) in zip(profile[:-1], profile[1:]):
        slope = normalise(np.array([y1 - y0, r0 - r1]))
        points = np.array([[a * r + centre[0], y, b * r + centre[1]] for r, y in ((r0, y0), (r1, y1)) for a, b in around])
        normals = np.array([[a * slope[0], slope[1], b * slope[0]] for _ in range(2) for a, b in around])
        n = sides + 1
        triangles = [t for i in range(sides) for t in ((i, i + n, i + 1), (i + 1, i + n, i + n + 1))]
        mesh.add(material, points, normals, triangles)


def patch(mesh, material, angle, width, low, high, lift=0.0012, steps=5):
    """A label bent round the tube, a hair's breadth off it. angle and width in degrees."""
    angles = np.radians(np.linspace(angle - width / 2, angle + width / 2, steps + 1))
    around = np.stack([np.cos(angles), np.sin(angles)], 1)
    points = [[a * (RADIUS + lift), y, b * (RADIUS + lift)] for y in (low, high) for a, b in around]
    normals = [[a, 0, b] for _ in range(2) for a, b in around]
    n = steps + 1
    mesh.add(material, points, normals, [t for i in range(steps) for t in ((i, i + n, i + 1), (i + 1, i + n, i + n + 1))])


def rod(mesh, material, a, b, radius, sides=5):
    a, b = np.asarray(a, float), np.asarray(b, float)
    along = normalise(b - a)
    side = normalise(np.cross(along, [0, 0, 1] if abs(along[2]) < 0.9 else [1, 0, 0]))
    other = np.cross(along, side)
    angles = np.linspace(0, 2 * math.pi, sides, endpoint=False)
    normals = [math.cos(t) * side + math.sin(t) * other for t in angles]
    points = [end + radius * n for end in (a, b) for n in normals]
    triangles = []
    for i in range(sides):
        j = (i + 1) % sides
        triangles += [(i, j, i + sides), (j, j + sides, i + sides)]
    mesh.add(material, points, normals * 2, triangles)


def tube(mesh, detail, open_top):
    sides = (32, 14, 8)[detail]
    bevel = 0.006
    turned(mesh, "metal", [(0, -TOP), (RADIUS - bevel, -TOP), (RADIUS, -TOP + bevel), (RADIUS, -TOP + 0.022)], sides)
    turned(mesh, "tube", [(RADIUS, -TOP + 0.022), (RADIUS, TOP - 0.028)], sides)
    turned(mesh, "rim", [(RADIUS + 0.0015, TOP - 0.028), (RADIUS + 0.0015, TOP), (RADIUS - 0.007, TOP)], sides)
    if open_top:  # the parachute has gone: look down into the empty end
        turned(mesh, "inside", [(RADIUS - 0.007, TOP), (RADIUS - 0.007, TOP - 0.10), (0, TOP - 0.10)], sides)
        if detail == 0:
            rod(mesh, "metal", (-RADIUS + 0.007, TOP - 0.012, 0), (RADIUS - 0.007, TOP - 0.012, 0), 0.004, 6)
    else:
        turned(mesh, "metal", [(RADIUS - 0.007, TOP), (0, TOP)], sides)
    if detail == 2:
        patch(mesh, "label", 60, 70, 0.10, 0.20, 0.002, 1)
        return
    for side in (60, 240):
        patch(mesh, "label", side, 52, 0.235, 0.335)  # serial number
        patch(mesh, "label", side + 4, 74, 0.030, 0.140)  # type
    if detail:
        return
    for side in (60, 240):
        for row in range(4):
            patch(mesh, "print", side + 4 - row % 2 * 5, 58 - row % 2 * 10, 0.119 - row * 0.024, 0.130 - row * 0.024, 0.0018)
        for row in range(3):
            patch(mesh, "print", side, 38 - row * 6, 0.312 - row * 0.026, 0.319 - row * 0.026, 0.0018)
        patch(mesh, "red", side + 42, 18, 0.262, 0.290, 0.0018)  # the red disc beside the label
        patch(mesh, "label", side + 28, 9, -0.090, -0.072)  # plugs down the tube
        patch(mesh, "label", side + 34, 7, -0.290, -0.277)
    for height in (0.19, -0.02, -0.24):  # seams
        turned(mesh, "inside", [(RADIUS + 0.0004, height), (RADIUS + 0.0004, height + 0.003)], sides)


def canopy(mesh, corners, height, belly, count, creases=0.0, seed=3):
    """A square of cloth held by its corners, blown up from below. Edges scoop inwards, as in the photos."""
    u, v = np.meshgrid(np.linspace(-1, 1, count + 1), np.linspace(-1, 1, count + 1), indexing="ij")
    scoop = 0.15
    x = corners * u * (1 - scoop * (1 - v ** 2) * np.abs(u) ** 3)
    z = corners * v * (1 - scoop * (1 - u ** 2) * np.abs(v) ** 3)
    y = height + belly * ((1 - 0.72 * u ** 2) * (1 - 0.72 * v ** 2) - 0.0784) + 0.30 * belly * (1 - np.abs(u * v)) * np.maximum(np.abs(u), np.abs(v)) ** 4
    if creases:
        rng = np.random.default_rng(seed)
        for _ in range(5):
            angle, phase, pace = rng.uniform(0, math.pi), rng.uniform(0, 6.28), rng.uniform(2.5, 6)
            y = y + creases * np.sin(pace * (u * math.cos(angle) + v * math.sin(angle)) + phase)
    points = np.stack([x, y, z], -1)
    normals = normalise(np.cross(np.gradient(points, axis=1), np.gradient(points, axis=0)))
    n = count + 1
    triangles = []
    for i in range(count):
        for j in range(count):
            a, b, c, d = i * n + j, i * n + j + 1, (i + 1) * n + j, (i + 1) * n + j + 1
            triangles += [(a, b, c), (b, d, c)]
    mesh.add("canopy", points.reshape(-1, 3), normals.reshape(-1, 3), triangles)
    return [points[i, j] for i in (0, -1) for j in (0, -1)]


def lines(mesh, corners, detail):
    for corner in corners:
        foot = normalise(np.array([corner[0], 0, corner[2]])) * (RADIUS - 0.004)
        rod(mesh, "cord", foot + [0, TOP - 0.004, 0], corner, (0.0022, 0.003, 0.005)[detail], (5, 4, 3)[detail])


def closed(detail):
    """Just out of the launcher."""
    mesh = Mesh()
    tube(mesh, detail, False)
    return mesh


def opening(detail):
    """The canopy streams out, not yet full of air."""
    mesh = Mesh()
    tube(mesh, detail, True)
    lines(mesh, canopy(mesh, 0.13, TOP + 0.72, 0.42, (14, 8, 4)[detail], 0.018), detail)
    return mesh


def parachute(detail):
    mesh = Mesh()
    tube(mesh, detail, True)
    drop = math.sqrt(LINE ** 2 - (SPREAD / 2 * math.sqrt(2) - RADIUS) ** 2)
    lines(mesh, canopy(mesh, SPREAD / 2, TOP + drop, 0.30, (18, 10, 4)[detail], 0.006), detail)
    return mesh


def cloth(detail):
    """The canopy let go, lying on the water."""
    mesh = Mesh()
    canopy(mesh, 0.36, 0.015, 0.03, (16, 8, 4)[detail], 0.014, 8)
    return mesh


def afloat(detail):
    """What stays up: an orange float with the aerial on it. The hydrophone hangs far below."""
    mesh = Mesh()
    sides = (28, 14, 8)[detail]
    turned(mesh, "tube", [(0, -0.34), (0.058, -0.34), (0.058, -0.14)], sides)
    turned(mesh, "float", [(0.058, -0.14), (0.095, -0.10), (0.112, -0.03), (0.112, 0.08), (0.095, 0.15), (0.060, 0.19), (0.036, 0.20)], sides)
    turned(mesh, "aerial", [(0.036, 0.20), (0.036, 0.235), (0, 0.235)], sides)
    rod(mesh, "aerial", (0, 0.23, 0), (0, 0.66, 0), (0.0045, 0.006, 0.008)[detail], 5)
    if detail == 0:
        for height in (0.0, 0.055):
            turned(mesh, "print", [(0.1125, height), (0.1125, height + 0.006)], sides)
    return mesh


def spray(mesh, rng, count, place):
    """Water thrown up: fine streaks that point the way they fly, and round drops among them."""
    around = [(math.cos(k * math.pi / 2), math.sin(k * math.pi / 2)) for k in range(4)]
    faces = []
    for index in range(count):
        at, way, length, width = place(rng)
        if index % 3 == 0:  # a drop
            length = width = width * rng.uniform(1.2, 2.2)
            length *= 2
        way = normalise(way)
        side = normalise(np.cross(way, [0.31, 0.2, 0.93]))
        other = np.cross(way, side)
        ring = [at + width * (c * side + d * other) for c, d in around]
        tail, tip = at - way * length / 2, at + way * length / 2
        for i in range(4):
            a, b = ring[i], ring[(i + 1) % 4]
            faces += [(a, b, tip), (b, a, tail)]
    mesh.add_flat("water", np.array(faces))


def spout(detail):
    """The jet that jumps up after the tube goes under. It rises and falls as one piece."""
    mesh, rng = Mesh(), np.random.default_rng(5)
    knots = rng.uniform(0, 2 * math.pi, 7)  # the water goes up in ropes, not evenly

    def place(rng):
        up = rng.uniform(0, 1) ** 1.7
        angle = rng.choice(knots) + rng.normal(0, 0.45)
        out = (0.07 + 0.50 * up ** 1.8) * math.sqrt(rng.uniform(0.0, 1))
        way = np.array([math.cos(angle) * out * 0.6, 1.0, math.sin(angle) * out * 0.6])
        high = 3.4 * up * (0.78 + 0.22 * math.sin(3 * angle))
        size = 1 - 0.5 * up
        return np.array([math.cos(angle) * out, high, math.sin(angle) * out]), way, rng.uniform(0.08, 0.42) * size, (rng.uniform(0.006, 0.020) * size + 0.002) * (1, 1.6, 3)[detail]

    spray(mesh, rng, (1500, 420, 90)[detail], place)
    return mesh


def crown(detail):
    """The skirt of water pushed outwards."""
    mesh, rng = Mesh(), np.random.default_rng(9)

    def place(rng):
        angle, up = rng.uniform(0, 2 * math.pi), rng.uniform(0, 1) ** 1.3
        jet = 0.70 + 0.30 * math.sin(angle * 9 + math.sin(angle * 4))
        out = 0.30 + 0.80 * up ** 1.2 * jet + rng.normal(0, 0.05)
        way = np.array([math.cos(angle) * (0.4 + 0.7 * up), 1.0, math.sin(angle) * (0.4 + 0.7 * up)])
        return np.array([math.cos(angle) * out, 1.05 * up * jet, math.sin(angle) * out]), way, rng.uniform(0.05, 0.22), rng.uniform(0.005, 0.014) * (1, 1.6, 3)[detail]

    spray(mesh, rng, (1300, 380, 80)[detail], place)
    return mesh


def foam(detail, across):
    """White water on the surface, broken up towards its edge."""
    mesh, rng = Mesh(), np.random.default_rng(int(across * 10))
    for _ in range((220, 110, 45)[detail]):
        out, angle = across * math.sqrt(rng.uniform(0, 1)), rng.uniform(0, 2 * math.pi)
        size = across * rng.uniform(0.04, 0.13) * (1.15 - 0.7 * out / across)
        middle = np.array([math.cos(angle) * out, rng.uniform(0.02, 0.05), math.sin(angle) * out])
        turn, sides = rng.uniform(0, 6.28), 6
        rim = [middle + size * rng.uniform(0.6, 1.2) * np.array([math.cos(turn - i * 2 * math.pi / sides), 0, math.sin(turn - i * 2 * math.pi / sides)]) for i in range(sides)]
        mesh.add("foam", [middle] + rim, [[0, 1, 0]] * (sides + 1), [(0, i + 1, (i + 1) % sides + 1) for i in range(sides)])
    return mesh


# name in MSFS (sonobuoy_drop.py asks for these): shape
SHAPES = {
    "vASW Sonobuoy": closed,
    "vASW Sonobuoy Opening": opening,
    "vASW Sonobuoy Parachute": parachute,
    "vASW Sonobuoy Canopy": cloth,
    "vASW Sonobuoy Float": afloat,
    "vASW Sonobuoy Spout": spout,
    "vASW Sonobuoy Spray": crown,
    "vASW Sonobuoy Foam 1": lambda detail: foam(detail, 0.8),
    "vASW Sonobuoy Foam 2": lambda detail: foam(detail, 1.5),
    "vASW Sonobuoy Foam 3": lambda detail: foam(detail, 2.3),
}
