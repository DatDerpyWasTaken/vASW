"""The shapes of ships, for the sea radar and the IR camera.

The simulator draws each ship from a glTF model in its SimObjects folder. This
finds the model by its title and reads the same triangles. A ship whose model is
not on this computer, or is locked, gets a plain built-in shape of about the right size.

Mesh axes are metres: right, up, forward, with the waterline at up = 0.
"""
import base64
import json
import math
import os
import re
import struct
import sys
from threading import Lock

import numpy as np

MOST_TRIANGLES = 60000
MOST_EXHAUSTS = 6
_TITLE = re.compile(r'^\s*title\s*=\s*"?([^";\r\n]+)', re.I | re.M)
_SKIP_NAME = re.compile(r"wake|collision|collider|_col\b|shadow|splash|foam|spray|waterline_?mask|water_?mask", re.I)
_SKIP_MATERIAL = ("ASOBO_material_invisible", "ASOBO_material_environment_occluder", "ASOBO_material_fake_terrain")
_HOT_NAME = re.compile(r"funnel|exhaust|chimney|smoke|stack\b|uptake", re.I)
_EXHAUST_POINT = re.compile(r"^(fx_)?[ab]?(smoke|exhaust)(?!.*flare)", re.I)  # where the model's own smoke comes out
_GLASS_NAME = re.compile(r"glass|window", re.I)
_TYPES = {5120: "i1", 5121: "u1", 5122: "<i2", 5123: "<u2", 5125: "<u4", 5126: "<f4"}
_PARTS = {"SCALAR": 1, "VEC2": 2, "VEC3": 3, "VEC4": 4, "MAT4": 16}

PLAIN, HOT, GLASS = 0, 1, 2


class Mesh:
    """points (N, 3), triangles (M, 3) and what each triangle is made of (M,)."""

    def __init__(self, points, triangles, kinds, name, built_in=False):
        self.points = np.asarray(points, np.float32)
        self.triangles = np.asarray(triangles, np.int32)
        self.kinds = np.asarray(kinds, np.uint8)
        self.name = name
        self.built_in = built_in
        self.exhausts = []  # (right, up, forward, radius) of each place hot gas comes out
        self.exhausts_from = ""  # "table", "model", "parts" or "guess"
        low, high = self.points.min(axis=0), self.points.max(axis=0)
        self.low, self.high = low, high
        self.beam, self.height, self.length = float(high[0] - low[0]), float(high[1]), float(high[2] - low[2])


# --- finding a model -------------------------------------------------------

def _read(path):
    with open(path, "r", encoding="utf-8-sig", errors="ignore") as f:
        return f.read()


def index_models(packages):
    """{title in lower case: (folder with the .cfg, model suffix, metres above the water)} for boats in these folders."""
    found = {}
    for package in packages:
        for folder, _, files in os.walk(package):
            name = next((name for name in files if name.lower() in ("sim.cfg", "aircraft.cfg")), None)
            if name is None:
                continue
            try:
                text = _read(os.path.join(folder, name))
            except OSError:
                continue
            lift = re.search(r"^\s*static_cg_height\s*=\s*([-\d.]+)", text, re.I | re.M)
            lift = float(lift.group(1)) * 0.3048 if lift else 0.0
            base = re.search(r'^\s*base_container\s*=\s*"?([^"\r\n;]+)', text, re.I | re.M)
            base = base.group(1).strip().replace("\\", os.sep) if base else ""
            for part in re.split(r"(?m)^\s*\[", text):
                title = _TITLE.search(part)
                if title:
                    suffix = re.search(r'^\s*model\s*=\s*"?([^"\r\n;/]*)', part, re.I | re.M)
                    found.setdefault(title.group(1).strip().lower(), (folder, suffix.group(1).strip() if suffix else "", lift, base))
    return found


def _child(folder, name):
    """A file or folder by name, whatever its case."""
    try:
        return next((os.path.join(folder, item) for item in os.listdir(folder) if item.lower() == name.lower()), None)
    except OSError:
        return None


def model_files(entry):
    """The glTF files for a model, finest first."""
    folder, suffix, _, base = entry
    places = [folder] + ([os.path.normpath(os.path.join(folder, base))] if base else [])
    for place in places:
        for name in ([f"model.{suffix}"] if suffix else []) + ["model"]:
            model = _child(place, name)
            if not model:
                continue
            named = []
            cfg = _child(model, "model.cfg")
            normal = re.search(r"^\s*normal\s*=\s*\"?([^\"\r\n;]+)", _read(cfg), re.I | re.M) if cfg else None
            xml = os.path.join(model, normal.group(1).strip().replace("\\", os.sep)) if normal else None
            if xml and os.path.isfile(xml):
                named = re.findall(r'ModelFile\s*=\s*"([^"]+)"', _read(xml), re.I)
            paths = [os.path.join(model, item.replace("\\", os.sep)) for item in named]
            paths = [path for path in paths if os.path.isfile(path)]
            if not paths:
                paths = [os.path.join(model, item) for item in sorted(os.listdir(model)) if item.lower().endswith((".gltf", ".glb"))]
            if paths:
                return paths
    return []


# --- reading glTF ----------------------------------------------------------

def _load_document(path):
    with open(path, "rb") as f:
        data = f.read()
    if data[:4] != b"glTF":
        return json.loads(data.decode("utf-8-sig")), None
    document = blob = None
    at = 12
    while at + 8 <= len(data):
        size, kind = struct.unpack_from("<I4s", data, at)
        chunk = data[at + 8:at + 8 + size]
        if kind == b"JSON":
            document = json.loads(chunk.decode("utf-8"))
        elif kind[:3] == b"BIN":
            blob = chunk
        at += 8 + size
    return document, blob


def triangle_count(path):
    document, _ = _load_document(path)
    total = 0
    for mesh in document.get("meshes", []):
        for part in mesh.get("primitives", []):
            asobo = (part.get("extras") or {}).get("ASOBO_primitive")
            total += asobo["PrimitiveCount"] if asobo and "PrimitiveCount" in asobo else (
                document["accessors"][part["indices"]]["count"] // 3 if "indices" in part else 0)
    return total


def _local(node):
    if "matrix" in node:
        return np.array(node["matrix"], np.float64).reshape(4, 4).T
    out = np.eye(4)
    x, y, z, w = node.get("rotation", (0, 0, 0, 1))
    out[:3, :3] = [
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    out[:3, :3] *= np.array(node.get("scale", (1, 1, 1)))
    out[:3, 3] = node.get("translation", (0, 0, 0))
    return out


def load_gltf(path, lift=0.0):
    document, blob = _load_document(path)
    if set(document.get("extensionsRequired", [])) & {"KHR_draco_mesh_compression", "EXT_meshopt_compression"}:
        raise ValueError("compressed model")
    folder = os.path.dirname(path)
    buffers = []
    for item in document.get("buffers", []):
        uri = item.get("uri")
        if uri is None:
            buffers.append(blob)
        elif uri.startswith("data:"):
            buffers.append(base64.b64decode(uri.split(",", 1)[1]))
        else:
            with open(os.path.join(folder, uri.replace("%20", " ")), "rb") as f:
                buffers.append(f.read())

    def values(index):
        accessor = document["accessors"][index]
        view = document["bufferViews"][accessor["bufferView"]]
        kind, parts = np.dtype(_TYPES[accessor["componentType"]]), _PARTS[accessor["type"]]
        start = view.get("byteOffset", 0) + accessor.get("byteOffset", 0)
        step = view.get("byteStride") or kind.itemsize * parts
        out = np.ndarray((accessor["count"], parts), kind, buffers[view["buffer"]], start, (step, kind.itemsize))
        if accessor.get("normalized") and kind.kind in "iu":
            return np.maximum(out.astype(np.float32) / np.iinfo(kind).max, -1.0)
        return out

    materials = document.get("materials", [])
    nodes = document.get("nodes", [])
    all_points, all_triangles, all_kinds, offset = [], [], [], 0
    roots = document["scenes"][document.get("scene", 0)]["nodes"] if document.get("scenes") else range(len(nodes))
    stack = [(index, np.eye(4), "") for index in roots]
    while stack:
        index, parent, trail = stack.pop()
        node = nodes[index]
        trail = f"{trail} {node.get('name', '')}"
        if _SKIP_NAME.search(node.get("name", "")):
            continue
        world = parent @ _local(node)
        stack += [(child, world, trail) for child in node.get("children", [])]
        if "mesh" not in node:
            continue
        for part in document["meshes"][node["mesh"]].get("primitives", []):
            if part.get("mode", 4) != 4 or "POSITION" not in part.get("attributes", {}):
                continue
            material = materials[part["material"]] if part.get("material") is not None and part["material"] < len(materials) else {}
            if any(name in (material.get("extensions") or {}) for name in _SKIP_MATERIAL) or _SKIP_NAME.search(material.get("name", "")):
                continue
            points = values(part["attributes"]["POSITION"])[:, :3].astype(np.float64)
            order = values(part["indices"])[:, 0].astype(np.int64) if "indices" in part else np.arange(len(points))
            asobo = (part.get("extras") or {}).get("ASOBO_primitive")
            if asobo:
                start = asobo.get("StartIndex", 0)
                order = order[start:start + asobo.get("PrimitiveCount", len(order) // 3) * 3] + asobo.get("BaseVertexIndex", 0)
            order = order[:len(order) // 3 * 3]
            if not len(order) or order.max() >= len(points):
                continue
            used, order = np.unique(order, return_inverse=True)
            points = points[used] @ world[:3, :3].T + world[:3, 3]
            if not np.isfinite(points).all():
                continue
            name = f"{trail} {material.get('name', '')}"
            kind = HOT if _HOT_NAME.search(name) else GLASS if _GLASS_NAME.search(name) else PLAIN
            # glTF is right-handed, so with the bow along +Z its +X is to port.
            all_points.append(points * (-1.0, 1.0, 1.0) + (0.0, lift, 0.0))
            all_triangles.append(order.reshape(-1, 3) + offset)
            all_kinds.append(np.full(len(order) // 3, kind))
            offset += len(points)
    if not offset:
        raise ValueError("no triangles")
    return Mesh(np.concatenate(all_points), np.concatenate(all_triangles), np.concatenate(all_kinds), os.path.basename(path))


# --- exhausts --------------------------------------------------------------

_exhaust_table = None


def exhaust_table():
    """Exhausts found by looking at each model that does not mark its own: {model file: [[right, up, forward, radius]]}."""
    global _exhaust_table
    if _exhaust_table is None:
        for folder in (getattr(sys, "_MEIPASS", ""), os.path.dirname(os.path.abspath(__file__)), os.getcwd()):
            try:
                with open(os.path.join(folder, "assets", "ship_exhausts.json"), encoding="utf-8") as f:
                    _exhaust_table = json.load(f)
                    break
            except (OSError, ValueError):
                continue
        else:
            _exhaust_table = {}
    return _exhaust_table


def exhaust_points(path, lift=0.0):
    """Where the model's maker put its funnel smoke, from the names of its empty nodes."""
    document, _ = _load_document(path)
    nodes = document.get("nodes", [])
    inside = {child for node in nodes for child in node.get("children", [])}
    stack, found = [(index, np.eye(4)) for index in range(len(nodes)) if index not in inside], []
    while stack:
        index, parent = stack.pop()
        node = nodes[index]
        world = parent @ _local(node)
        stack += [(child, world) for child in node.get("children", [])]
        if "mesh" not in node and _EXHAUST_POINT.search(node.get("name", "")):
            found.append((-world[0, 3], world[1, 3] + lift, world[2, 3]))
    return found


def _top_under(mesh, x, z):
    """Heights where a plumb line at (x, z) goes through the mesh."""
    p = mesh.points[mesh.triangles].astype(np.float64)
    a, b, c = p[:, 0], p[:, 1], p[:, 2]
    turn = (b[:, 0] - a[:, 0]) * (c[:, 2] - a[:, 2]) - (c[:, 0] - a[:, 0]) * (b[:, 2] - a[:, 2])
    safe = np.where(np.abs(turn) < 1e-9, 1.0, turn)
    u = ((x - a[:, 0]) * (c[:, 2] - a[:, 2]) - (c[:, 0] - a[:, 0]) * (z - a[:, 2])) / safe
    v = ((b[:, 0] - a[:, 0]) * (z - a[:, 2]) - (x - a[:, 0]) * (b[:, 2] - a[:, 2])) / safe
    hit = (np.abs(turn) >= 1e-9) & (u >= 0) & (v >= 0) & (u + v <= 1)
    return (a[:, 1] + u * (b[:, 1] - a[:, 1]) + v * (c[:, 1] - a[:, 1]))[hit]


def _hot_groups(mesh):
    """The middle of the top of each separate group of triangles named as a funnel or exhaust."""
    middle = mesh.points[mesh.triangles[mesh.kinds == HOT]].mean(axis=1)
    groups, near = [], max(1.5, 0.03 * mesh.length)
    while len(middle):
        reach = np.zeros(len(middle), bool)
        reach[np.argmax(middle[:, 1])] = True
        while True:
            low, high = middle[reach].min(axis=0) - near, middle[reach].max(axis=0) + near
            wider = ((middle >= low) & (middle <= high)).all(axis=1)
            if wider.sum() == reach.sum():
                break
            reach = wider
        part, middle = middle[reach], middle[~reach]
        top = part[part[:, 1] > part[:, 1].max() - 0.8]
        groups.append((top[:, 0].mean(), part[:, 1].max(), top[:, 2].mean()))
    return groups


def _guess_exhaust(mesh):
    """For a model nobody has looked at: the top of the works aft of the middle."""
    if mesh.length < 15:  # an outboard, or a pipe through the stern
        return [(0.0, 0.5, float(mesh.low[2]) + 0.04 * mesh.length)]
    middle = mesh.points[mesh.triangles].mean(axis=1)
    p = mesh.points[mesh.triangles]
    area = np.linalg.norm(np.cross(p[:, 1] - p[:, 0], p[:, 2] - p[:, 0]), axis=1)
    where = (middle[:, 2] - mesh.low[2]) / mesh.length
    pick = (where > 0.12) & (where < 0.5) & (middle[:, 1] > 0)
    if not pick.any():
        return [(0.0, mesh.height * 0.5, -0.2 * mesh.length)]
    order = np.argsort(middle[pick, 1])
    total = np.cumsum(area[pick][order])
    top = middle[pick][order][min(np.searchsorted(total, 0.96 * total[-1]), len(order) - 1)]
    return [(0.0, top[1], top[2])]


def find_exhausts(mesh, files=(), lift=0.0):
    """Fill in mesh.exhausts, from the best that is known about the model."""
    name = os.path.splitext(os.path.basename(files[0]))[0].lower() if files else ""
    if name in exhaust_table():
        mesh.exhausts, mesh.exhausts_from = [tuple(row) for row in exhaust_table()[name]], "table"
        if not mesh.exhausts:
            mesh.kinds[mesh.kinds == HOT] = PLAIN  # nuclear, or no engine
        return
    size = min(2.0, max(0.2, 0.3 + 0.009 * mesh.length))
    points = []
    for path in files:
        try:
            points = exhaust_points(path, lift)
        except (OSError, ValueError, KeyError, IndexError, TypeError):
            continue
        points = [p for p in points if (np.array(p) > mesh.low - 1).all() and (np.array(p) < mesh.high + (1, 8, 1)).all() and p[1] > 0.2]
        if points:
            break
    mesh.exhausts_from = "model"
    if points:  # the smoke may start a little above the funnel: bring it down to the metal
        placed = []
        for x, up, z in points:
            tops = np.concatenate([_top_under(mesh, x + dx * size, z + dz * size) for dx, dz in ((0, 0), (0.6, 0), (-0.6, 0), (0, 0.6), (0, -0.6))])
            tops = tops[(tops < up + 1.0) & (tops > up - 8.0)]
            placed.append((x, float(tops.max()) if len(tops) else up, z))
        points = placed
    elif (mesh.kinds == HOT).any():
        points, mesh.exhausts_from = _hot_groups(mesh), "parts"
    else:
        points, mesh.exhausts_from = _guess_exhaust(mesh), "guess"
    for x, up, z in points:
        if len(mesh.exhausts) < MOST_EXHAUSTS and all(math.dist((x, up, z), other[:3]) > 0.4 for other in mesh.exhausts):
            mesh.exhausts.append((float(x), float(up), float(z), size))


# --- built-in shapes -------------------------------------------------------

class _Builder:
    def __init__(self):
        self.points, self.triangles, self.kinds = [], [], []

    def add(self, points, triangles, kind=PLAIN):
        start = len(self.points)
        self.points += [tuple(point) for point in points]
        self.triangles += [tuple(start + i for i in triangle) for triangle in triangles]
        self.kinds += [kind] * len(triangles)

    def rings(self, rings, kind=PLAIN):
        """Skin over a row of equal rings of points, with both ends closed."""
        size = len(rings[0])
        faces = []
        for r in range(len(rings) - 1):
            for i in range(size):
                a, b = r * size + i, r * size + (i + 1) % size
                faces += [(a, b, a + size), (b, b + size, a + size)]
        for start in (0, (len(rings) - 1) * size):
            faces += [(start, start + i, start + i + 1) for i in range(1, size - 1)]
        self.add([point for ring in rings for point in ring], faces, kind)

    def box(self, x, y, z, wide, high, long, kind=PLAIN, taper=0.0):
        """A box on (x, y, z), its base's middle. taper leans the sides in, as warships have."""
        rings = []
        for up, shrink in ((0, 0), (high, high * taper)):
            w, l = wide / 2 - shrink, long / 2 - shrink
            rings.append([(x - w, y + up, z - l), (x + w, y + up, z - l), (x + w, y + up, z + l), (x - w, y + up, z + l)])
        self.rings(rings, kind)

    def tube(self, start, end, r0, r1, sides=10, kind=PLAIN):
        start, end = np.array(start, float), np.array(end, float)
        along = (end - start) / np.linalg.norm(end - start)
        side = np.cross(along, (1, 0, 0) if abs(along[0]) < 0.9 else (0, 1, 0))
        side /= np.linalg.norm(side)
        other = np.cross(along, side)
        turn = [2 * math.pi * i / sides for i in range(sides)]
        self.rings([[place + r * (math.cos(t) * side + math.sin(t) * other) for t in turn] for place, r in ((start, r0), (end, r1))], kind)

    def hull(self, length, beam, freeboard, draught, bow=0.3, flare=0.0):
        rings = []
        for t in (0, 0.04, 0.2, 0.5, 1 - bow, 1 - bow * 0.6, 1 - bow * 0.3, 1 - bow * 0.1, 1.0):
            half = beam / 2 * (1.0 if t <= 1 - bow else max(0.02, 1 - ((t - 1 + bow) / bow) ** 1.8))
            deck = freeboard * (1 + 0.35 * max(0, (t - 0.6) / 0.4) ** 2)
            z, rake = (t - 0.5) * length, 0.04 * length * max(0, (t - 0.8) / 0.2)
            low = half * (0.8 - 0.3 * max(0, (t - 0.6) / 0.4))
            water = half * (1 - flare)
            rings.append([(-half, deck, z), (-water, 0, z - rake * 0.5), (-low, -draught, z - rake),
                          (low, -draught, z - rake), (water, 0, z - rake * 0.5), (half, deck, z)])
        self.rings(rings)

    def mesh(self, name):
        return Mesh(self.points, self.triangles, self.kinds, name, True)


def _warship(length, beam, name):
    b, k = _Builder(), length / 133.0
    b.hull(length, beam, 5.5 * k, 4.6 * k, 0.4, 0.1)
    b.box(0, 5.5 * k, 0.17 * length, beam * 0.8, 9 * k, 0.14 * length, taper=0.12)
    b.box(0, 14 * k, 0.18 * length, beam * 0.55, 3 * k, 0.07 * length, GLASS, 0.1)
    b.box(0, 5.5 * k, 0, beam * 0.6, 4 * k, 0.2 * length, taper=0.1)
    b.box(0, 5.5 * k, -0.06 * length, beam * 0.42, 9 * k, 0.07 * length, taper=0.1)
    b.box(0, 14.5 * k, -0.06 * length, beam * 0.25, 1.5 * k, 0.045 * length, HOT)
    b.box(0, 5.5 * k, -0.24 * length, beam * 0.75, 6.5 * k, 0.16 * length, taper=0.08)
    b.tube((0, 14 * k, 0.12 * length), (0, 30 * k, 0.12 * length), 1.6 * k, 0.4 * k)
    b.tube((0, 11 * k, -0.17 * length), (0, 20 * k, -0.17 * length), 1.1 * k, 0.4 * k)
    b.box(0, 6 * k, 0.33 * length, 3 * k, 2.4 * k, 4 * k, taper=0.2)
    b.tube((0, 7.6 * k, 0.345 * length), (0, 8.6 * k, 0.4 * length), 0.12 * k, 0.1 * k, 6)
    return b.mesh(name)


def _carrier(length, beam, name):
    b = _Builder()
    b.hull(length, beam * 0.75, 0.05 * length, 0.03 * length, 0.25, 0.1)
    b.box(0, 0.05 * length, 0, beam, 0.012 * length, length * 0.96)
    x = beam * 0.38
    b.box(x, 0.06 * length, 0.05 * length, beam * 0.16, 0.055 * length, 0.2 * length, taper=0.05)
    b.box(x, 0.115 * length, 0.09 * length, beam * 0.15, 0.012 * length, 0.05 * length, GLASS)
    b.box(x, 0.115 * length, 0, beam * 0.1, 0.012 * length, 0.03 * length, HOT)
    b.tube((x, 0.115 * length, 0.05 * length), (x, 0.19 * length, 0.05 * length), 1.8, 0.5)
    return b.mesh(name)


def _merchant(length, beam, name, cargo=0.0, freeboard=None):
    b = _Builder()
    deck = freeboard or 0.04 * length
    b.hull(length, beam, deck, 0.045 * length, 0.18)
    house = -0.38 * length
    high = 0.09 * length + 4
    b.box(0, deck, house, beam * 0.75, high, 0.07 * length)
    b.box(0, deck + high, house + 0.01 * length, beam * 0.98, 3, 0.04 * length, GLASS)
    b.box(0, deck, house - 0.055 * length, beam * 0.25, high * 0.95, 0.03 * length)
    b.box(0, deck + high * 0.95, house - 0.055 * length, beam * 0.18, 2.5, 0.022 * length, HOT)
    b.tube((0, deck + high + 3, house), (0, deck + high + 11, house), 0.6, 0.2)
    b.tube((0, deck, 0.42 * length), (0, deck + 0.05 * length + 4, 0.42 * length), 0.5, 0.2)
    if cargo:
        for index in range(8):
            z = (-0.28 + index * 0.085) * length
            b.box(0, deck, z, beam * 0.94, cargo * (0.75 + 0.25 * ((index * 5) % 3) / 2), 0.075 * length)
    else:
        b.box(0, deck, 0.05 * length, 2.5, 2.2, 0.7 * length)
        for z in (-0.12, 0.03, 0.18):
            b.box(0, deck, z * length, beam * 0.8, 1.6, 2.0)
        b.tube((0, deck, 0.03 * length), (0, deck + 0.06 * length, 0.03 * length), 0.7, 0.4)
    return b.mesh(name)


def _liner(length, beam, name):
    b = _Builder()
    b.hull(length, beam, 0.045 * length, 0.028 * length, 0.25)
    for index in range(5):
        b.box(0, (0.045 + 0.022 * index) * length, -0.03 * length, beam * (0.98 - 0.05 * index), 0.02 * length, (0.8 - 0.05 * index) * length,
              GLASS if index % 2 else PLAIN)
    b.box(0, 0.155 * length, -0.25 * length, beam * 0.3, 0.035 * length, 0.05 * length, HOT)
    b.tube((0, 0.155 * length, 0.2 * length), (0, 0.2 * length, 0.2 * length), 1.0, 0.3)
    return b.mesh(name)


def _small(length, beam, name, mast=0.4):
    b = _Builder()
    b.hull(length, beam, 0.09 * length, 0.08 * length, 0.4, 0.1)
    b.box(0, 0.08 * length, 0.1 * length, beam * 0.6, 0.14 * length, 0.2 * length, taper=0.05)
    b.box(0, 0.17 * length, 0.12 * length, beam * 0.5, 0.05 * length, 0.17 * length, GLASS)
    b.tube((0, 0.2 * length, 0.05 * length), (0, mast * length, 0.05 * length), 0.012 * length, 0.004 * length, 6)
    b.box(0, 0.22 * length, -0.02 * length, 0.05 * length, 0.06 * length, 0.04 * length, HOT)
    b.tube((0, 0.09 * length, -0.3 * length), (0, 0.3 * length, -0.35 * length), 0.008 * length, 0.005 * length, 6)
    return b.mesh(name)


def _submarine(length, beam, name):
    b, r = _Builder(), beam / 2
    rings = []
    for t in (0, 0.05, 0.15, 0.3, 0.6, 0.85, 0.94, 0.98, 1.0):
        size = r * max(0.05, min(1.0, math.sqrt(max(0, 1 - max(0, (0.3 - t) / 0.3) ** 2)), math.sqrt(max(0, 1 - max(0, (t - 0.85) / 0.15) ** 2))))
        rings.append([(size * math.cos(a), size * math.sin(a) - r * 0.65, (t - 0.5) * length) for a in np.linspace(0, 2 * math.pi, 15)[:-1]])
    b.rings(rings)
    b.box(0, r * 0.3, 0.15 * length, beam * 0.22, beam * 0.5, 0.11 * length)
    b.tube((0, beam * 0.6, 0.16 * length), (0, beam * 0.6 + 4, 0.16 * length), 0.18, 0.14, 8)
    b.box(0, -r * 0.6, -0.47 * length, 0.5, beam * 0.55, 0.04 * length)
    return b.mesh(name)


def _mast():
    b = _Builder()
    b.tube((0, -2, 0), (0, 1.6, 0), 0.16, 0.14, 8)
    b.tube((0, -2, -1.3), (0, 1.1, -1.3), 0.25, 0.25, 8, HOT)
    b.tube((0, -2, 1.2), (0, 2.2, 1.2), 0.09, 0.07, 8)
    return b.mesh("SUB MASTS")


def turbine_parts(tip, rotor):
    """(tower with its nacelle, rotor about its hub, hub height, how far the rotor is ahead of the tower)."""
    hub, k = tip - rotor / 2, rotor / 120.0
    tower = _Builder()
    tower.tube((0, -3, 0), (0, 14, 0), 3.4 * k, 3.4 * k, 14)
    tower.tube((0, 14, 0), (0, hub - 2 * k, 0), 2.6 * k, 1.6 * k, 14)
    tower.box(0, hub - 2 * k, -2.5 * k, 4 * k, 4 * k, 11 * k, HOT)
    blades = _Builder()
    blades.tube((0, 0, -1.5 * k), (0, 0, 2 * k), 1.8 * k, 0.8 * k, 10)
    for index in range(3):
        a = 2 * math.pi * index / 3
        across, out = np.array((math.cos(a), -math.sin(a), 0)), np.array((math.sin(a), math.cos(a), 0))
        rings = []
        for t, chord in ((0.02, 1.2), (0.2, 2.1), (0.6, 1.2), (1.0, 0.35)):
            c, thick = chord * k * across, np.array((0, 0, 0.28 * chord * k))
            place = out * t * rotor / 2
            rings.append([place - c, place - thick, place + c, place + thick])
        blades.rings(rings)
    return tower.mesh("TURBINE"), blades.mesh("ROTOR"), hub, 4.5 * k


def built_in(kind):
    kind = str(kind or "").lower()
    sizes = {
        "destroyer": (_warship, 152, 21), "arleigh burke": (_warship, 155, 20), "ticonderoga": (_warship, 173, 17),
        "frigate": (_warship, 133, 16), "triton": (_warship, 113, 14), "independence": (_warship, 128, 30),
        "cutter": (_warship, 100, 14), "surveillance": (_warship, 86, 24), "carrier": (_carrier, 270, 60), "adelaide": (_carrier, 230, 32), "juan carlos": (_carrier, 230, 32),
        "tanker": (_merchant, 230, 38), "cruise": (_liner, 290, 36), "hospital": (_liner, 270, 32), "ferry": (_liner, 170, 26),
        "fishing": (_small, 24, 7), "tug": (_small, 30, 10), "yacht": (_small, 15, 4.5), "sinking sail ship": (_small, 14, 4), "usv": (_small, 5.5, 1.4),
    }
    if kind == "mast":
        return _mast()
    if kind == "submarine":
        return _submarine(110, 11, "SUBMARINE")
    if kind in sizes:
        maker, length, beam = sizes[kind]
        return maker(length, beam, kind.upper())
    return _merchant(185, 28, "CARGO SHIP", 11.0)


# --- the library -----------------------------------------------------------

class Library:
    """Loads each model once. packages is a function giving the folders to look in.

    xplane(title) gives the (points, triangles) of a ship in X-Plane, or None.
    """

    def __init__(self, packages, xplane=None):
        self.packages = packages
        self.xplane = xplane
        self.titles = None
        self.meshes = {}
        self.problems = {}
        self.lock = Lock()

    def get(self, title, kind=""):
        key = (str(title or "").strip().lower(), str(kind or "").lower())
        with self.lock:
            if key not in self.meshes:
                self.meshes[key] = self._load(*key)
            return self.meshes[key]

    def _load_xplane(self, title):
        try:
            found = self.xplane(title)
        except (OSError, ValueError, IndexError) as exc:
            self.problems[title] = str(exc) or type(exc).__name__
            return None
        if found is None:
            self.problems[title] = "model not found"
            return None
        mesh = Mesh(*found, np.zeros(len(found[1]), np.uint8), title)
        if not 2.0 <= mesh.length <= 600.0 or mesh.height <= 0.2:
            self.problems[title] = "size not that of a ship"
            return None
        find_exhausts(mesh)
        return mesh

    def _load(self, title, kind):
        if self.xplane and title.startswith("x-plane: "):
            mesh = self._load_xplane(title)
            if mesh is not None:
                return mesh
        elif title:
            if self.titles is None:
                self.titles = index_models(self.packages())
            entry = self.titles.get(title)
            files = model_files(entry) if entry else []
            problem = "model not found" if not files else ""
            try:
                counts = [(triangle_count(path), path) for path in files] if files else []
            except (OSError, ValueError, KeyError, IndexError, TypeError) as exc:
                counts, problem = [(0, path) for path in files], str(exc)
            # The finest that is not too heavy, then the rest from the lightest.
            for _, path in sorted(counts, key=lambda item: (item[0] > MOST_TRIANGLES, item[0] if item[0] > MOST_TRIANGLES else -item[0])):
                try:
                    mesh = load_gltf(path, entry[2])
                    if 2.0 <= mesh.length <= 600.0 and mesh.height > 0.2:
                        find_exhausts(mesh, files, entry[2])
                        return mesh
                    problem = "size not that of a ship"
                except (OSError, ValueError, KeyError, IndexError, TypeError) as exc:
                    problem = str(exc) or type(exc).__name__
            self.problems[title] = problem
        mesh = built_in(kind)
        if kind != "submarine":
            find_exhausts(mesh)
        return mesh
