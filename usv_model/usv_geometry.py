"""Geometry for the vASW one-way attack drone boat (an uncrewed surface vessel).

Everything is built from numbers, so the model can be changed and rebuilt with
build_usv.py. Units are metres. MSFS axes: +Z forward (bow), +Y up, origin on
the waterline amidships.

The hull is lofted from cross-sections. Each section is a list of points from
the keel up to the deck centreline on the right-hand side; the left-hand side is
a mirror. Neighbouring points form long panels with sharp creases between them,
which gives the faceted look of these boats, while each panel stays smooth from
stern to bow.
"""
import math
import numpy as np

LENGTH = 5.5
STERN_Z = -LENGTH / 2
BOW_Z = LENGTH / 2


def smooth(a, b, t):
    u = np.clip((t - a) / (b - a), 0.0, 1.0)
    return u * u * (3 - 2 * u)


def ramp(a, b, t):
    return np.clip((t - a) / (b - a), 0.0, 1.0)


# --- the hull's lines, as functions of t: 0 at the transom, 1 at the bow tip ---
def sheer_half_beam(t):
    taper = ramp(0.45, 1.0, t)
    aft = 0.70 + 0.04 * smooth(0.0, 0.25, t)
    return aft * (1.0 - taper ** 1.75)


def sheer_y(t):
    return 0.30 + 0.11 * smooth(0.45, 1.0, t)


def chine_half_beam(t):
    return sheer_half_beam(t) * (0.80 - 0.08 * smooth(0.6, 1.0, t))


def chine_y(t):
    return -0.08 + 0.30 * smooth(0.42, 1.0, t) ** 1.25


def keel_y(t):
    return -0.25 + 0.47 * ramp(0.52, 1.0, t) ** 1.9


def top_y(t):
    """Height of the flat top panel. It runs level, then drops to the stem."""
    level = sheer_y(t) + 0.19
    tip = sheer_y(1.0) + 0.03
    return level + (tip - level) * smooth(0.80, 1.0, t)


def top_half_beam(t):
    return np.minimum(0.34, sheer_half_beam(t) * 0.48) * (1.0 - smooth(0.70, 0.92, t))


# Point names, keel to deck centre. A crease runs along every point.
SECTION_POINTS = ["keel", "bottom", "chine_in", "chine_out", "knuckle", "sheer", "bulwark", "top_edge", "top_centre"]


def section(t):
    """(x, y) of each section point at t, right-hand side."""
    bs, ys = sheer_half_beam(t), sheer_y(t)
    bc, yc = chine_half_beam(t), chine_y(t)
    yk = keel_y(t)
    bt, yt = top_half_beam(t), top_y(t)
    shrink = 1.0 - smooth(0.93, 1.0, t)  # the small ledges fade out at the tip
    chine_out = (bc + 0.035 * shrink, yc + 0.006)
    knuckle_h = chine_out[1] + 0.55 * (ys - chine_out[1])
    knuckle = (chine_out[0] + 0.55 * (bs - chine_out[0]) + 0.040 * shrink, knuckle_h)
    bulwark = (bs - 0.025 * shrink, ys + 0.055)
    return np.array([
        (0.0, yk),
        (0.46 * bc, yk + 0.38 * (yc - yk) - 0.012 * shrink),
        (bc, yc),
        chine_out,
        knuckle,
        (bs, ys),
        bulwark,
        (bt, yt),
        (0.0, yt),
    ], dtype=float)


def stations(count):
    """Positions along the hull, closer together towards the bow where it curves."""
    u = np.linspace(0.0, 1.0, count)
    return 1.0 - (1.0 - u) ** 1.35


def z_of(t):
    return STERN_Z + LENGTH * np.asarray(t)


class Mesh:
    """Triangles grouped by material, with per-vertex normals and UVs."""

    def __init__(self):
        self.parts = {}

    def add(self, material, positions, normals, triangles, uvs=None):
        positions = np.asarray(positions, dtype=np.float32)
        normals = np.asarray(normals, dtype=np.float32)
        triangles = np.asarray(triangles, dtype=np.int64)
        if uvs is None:
            uvs = np.zeros((len(positions), 2), dtype=np.float32)
            uvs[:, 0] = positions[:, 2] / LENGTH + 0.5
            uvs[:, 1] = positions[:, 1] + 0.5
        part = self.parts.setdefault(material, {"p": [], "n": [], "uv": [], "t": [], "count": 0})
        part["p"].append(positions)
        part["n"].append(normals)
        part["uv"].append(np.asarray(uvs, dtype=np.float32))
        part["t"].append(triangles + part["count"])
        part["count"] += len(positions)

    def add_flat(self, material, triangles_xyz):
        """Triangles given as (n, 3, 3) corners, each with its own flat normal."""
        tri = np.asarray(triangles_xyz, dtype=np.float64).reshape(-1, 3, 3)
        normal = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
        normal /= np.maximum(np.linalg.norm(normal, axis=1, keepdims=True), 1e-12)
        positions = tri.reshape(-1, 3)
        normals = np.repeat(normal, 3, axis=0)
        self.add(material, positions, normals, np.arange(len(positions)).reshape(-1, 3))

    def merged(self):
        out = {}
        for material, part in self.parts.items():
            out[material] = (
                np.concatenate(part["p"]), np.concatenate(part["n"]),
                np.concatenate(part["uv"]), np.concatenate(part["t"]),
            )
        return out

    def triangle_count(self):
        return sum(sum(len(t) for t in part["t"]) for part in self.parts.values())


def normalise(v):
    v = np.asarray(v, dtype=np.float64)
    return v / np.maximum(np.linalg.norm(v, axis=-1, keepdims=True), 1e-12)


def mirror(positions, normals, triangles):
    p = positions.copy()
    n = normals.copy()
    p[:, 0] *= -1
    n[:, 0] *= -1
    return p, n, triangles[:, ::-1]


def add_mirrored(mesh, material, positions, normals, triangles, both=True):
    mesh.add(material, positions, normals, triangles)
    if both:
        mesh.add(material, *mirror(np.asarray(positions), np.asarray(normals), np.asarray(triangles)))


# --- the hull ---
def hull_grid(count):
    ts = stations(count)
    grid = np.array([section(t) for t in ts])  # (stations, points, 2)
    zs = z_of(ts)
    xyz = np.zeros((len(ts), grid.shape[1], 3))
    xyz[:, :, 0] = grid[:, :, 0]
    xyz[:, :, 1] = grid[:, :, 1]
    xyz[:, :, 2] = zs[:, None]
    return ts, xyz


def strip_normals(a, b):
    """Normals along one long panel between point rows a and b (each (stations, 3)).

    Smooth from stern to bow, so the panel looks like one curved sheet."""
    along = np.gradient(a, axis=0) + np.gradient(b, axis=0)
    across = b - a
    n = np.cross(across, along)
    # Near the tip the panel can pinch to nothing; borrow the neighbour's normal there.
    bad = np.linalg.norm(n, axis=1) < 1e-9
    for i in np.where(bad)[0][::-1]:
        n[i] = n[i - 1] if i > 0 else n[i + 1]
    return normalise(n)


def build_hull(mesh, count, hull_material="hull", bottom_material="hull_bottom"):
    ts, xyz = hull_grid(count)
    rows = xyz.shape[1]
    for j in range(rows - 1):
        a, b = xyz[:, j], xyz[:, j + 1]
        n = strip_normals(a, b)
        positions = np.concatenate([a, b])
        normals = np.concatenate([n, n])
        m = len(ts)
        tris = []
        for i in range(m - 1):
            # winding chosen so the faces point out of the hull
            tris.append((i, m + i, i + 1))
            tris.append((i + 1, m + i, m + i + 1))
        material = bottom_material if j < 3 else hull_material
        add_mirrored(mesh, material, positions, normals, np.array(tris))
    # Transom: a flat plate across the stern.
    ring = xyz[0]
    outline = np.concatenate([ring, ring[::-1][1:-1] * np.array([-1, 1, 1])])
    centre = outline.mean(axis=0)
    tri = np.array([(centre, outline[(k + 1) % len(outline)], outline[k]) for k in range(len(outline))])
    if np.cross(tri[0, 1] - tri[0, 0], tri[0, 2] - tri[0, 0])[2] > 0:
        tri = tri[:, ::-1]  # the transom faces aft
    mesh.add_flat(hull_material, tri)
    return ts, xyz


def hull_point(t, j0, j1, f):
    """A point on the right-hand side between section points j0 and j1, and the outward normal there."""
    eps = 1e-3
    def pt(tt):
        s = section(tt)
        p = s[j0] + (s[j1] - s[j0]) * f
        return np.array([p[0], p[1], z_of(tt)])
    p = pt(t)
    along = pt(min(1.0, t + eps)) - pt(max(0.0, t - eps))
    s = section(t)
    across = np.array([s[j1][0] - s[j0][0], s[j1][1] - s[j0][1], 0.0])
    n = normalise(np.cross(across, along))
    return p, n


# --- general shapes ---
def sweep(mesh, material, path, ups, outs, profile, closed_profile=True, caps=True, both=True, scales=None):
    """Sweep a 2D profile (in the local out/up plane) along a 3D path. Faces are turned outward."""
    path = np.asarray(path, dtype=float)
    ups = normalise(ups)
    outs = normalise(outs)
    profile = np.asarray(profile, dtype=float)
    k = len(profile)
    scales = np.ones(len(path)) if scales is None else np.asarray(scales, dtype=float)
    centre_line = path + (profile[:, 0].mean() * outs + profile[:, 1].mean() * ups) * scales[:, None]
    rings = path[:, None, :] + scales[:, None, None] * (
        profile[None, :, 0:1] * outs[:, None, :] + profile[None, :, 1:2] * ups[:, None, :])
    segs = k if closed_profile else k - 1
    faces, inside = [], []
    for i in range(len(path) - 1):
        mid = (centre_line[i] + centre_line[i + 1]) / 2
        for e in range(segs):
            a, b = rings[i, e], rings[i, (e + 1) % k]
            c, d = rings[i + 1, (e + 1) % k], rings[i + 1, e]
            faces += [(a, d, c), (a, c, b)]
            inside += [mid, mid]
    if caps and closed_profile:
        for ring, end, step in ((rings[0], 0, 1), (rings[-1], -1, -1)):
            centre = ring.mean(axis=0)
            ahead = centre_line[end] + (centre_line[end + step] - centre_line[end])
            for e in range(k):
                faces.append((centre, ring[e], ring[(e + 1) % k]))
                inside.append(ahead)
    faces = np.array(faces)
    normal = np.cross(faces[:, 1] - faces[:, 0], faces[:, 2] - faces[:, 0])
    flip = np.einsum("ij,ij->i", normal, faces.mean(axis=1) - np.array(inside)) < 0
    faces[flip] = faces[flip][:, ::-1]
    # Smooth along the path, sharp at the profile's corners: flat faces are fine at this size.
    mesh.add_flat(material, faces)
    if both:
        mirrored = faces.copy()
        mirrored[:, :, 0] *= -1
        mesh.add_flat(material, mirrored[:, ::-1])


def cylinder(mesh, material, centre, axis, radius, length, segments=24, cap_top=True, cap_bottom=True,
             radius_top=None, smooth_sides=True):
    """A cylinder (or cone) from centre along axis."""
    axis = normalise(axis)
    helper = np.array([1.0, 0, 0]) if abs(axis[0]) < 0.9 else np.array([0, 1.0, 0])
    u = normalise(np.cross(axis, helper))
    v = np.cross(axis, u)
    radius_top = radius if radius_top is None else radius_top
    angles = np.linspace(0, 2 * math.pi, segments, endpoint=False)
    ring_dirs = np.cos(angles)[:, None] * u + np.sin(angles)[:, None] * v
    base = np.asarray(centre) + ring_dirs * radius
    top = np.asarray(centre) + axis * length + ring_dirs * radius_top
    slope = (radius - radius_top) / max(length, 1e-9)
    side_normals = normalise(ring_dirs + axis * slope)
    positions = np.concatenate([base, top])
    normals = np.concatenate([side_normals, side_normals])
    tris = []
    for i in range(segments):
        j = (i + 1) % segments
        tris += [(i, j, segments + j), (i, segments + j, segments + i)]
    if smooth_sides:
        mesh.add(material, positions, normals, np.array(tris))
    else:
        mesh.add_flat(material, positions[np.array(tris)])
    faces = []
    if cap_bottom:
        c = np.asarray(centre)
        faces += [(c, base[(i + 1) % segments], base[i]) for i in range(segments)]
    if cap_top:
        c = np.asarray(centre) + axis * length
        faces += [(c, top[i], top[(i + 1) % segments]) for i in range(segments)]
    if faces:
        mesh.add_flat(material, faces)


def dome(mesh, material, centre, axis, radius, segments=24, rings=8, height=None):
    """A half sphere (or squashed dome) on centre, bulging along axis."""
    axis = normalise(axis)
    helper = np.array([1.0, 0, 0]) if abs(axis[0]) < 0.9 else np.array([0, 1.0, 0])
    u = normalise(np.cross(axis, helper))
    v = np.cross(axis, u)
    height = radius if height is None else height
    positions, normals = [], []
    for r in range(rings + 1):
        phi = (math.pi / 2) * r / rings
        for s in range(segments):
            th = 2 * math.pi * s / segments
            d = math.cos(phi) * (math.cos(th) * u + math.sin(th) * v)
            positions.append(np.asarray(centre) + d * radius + axis * math.sin(phi) * height)
            normals.append(normalise(d / radius + axis * math.sin(phi) / height))
    tris = []
    for r in range(rings):
        for s in range(segments):
            a = r * segments + s
            b = r * segments + (s + 1) % segments
            c = (r + 1) * segments + (s + 1) % segments
            d = (r + 1) * segments + s
            tris += [(a, b, c), (a, c, d)]
    mesh.add(material, positions, normals, np.array(tris))


def box(mesh, material, centre, size, rotation=None):
    """An axis-aligned box, optionally turned by a 3x3 rotation."""
    cx, cy, cz = centre
    sx, sy, sz = np.asarray(size) / 2
    corners = np.array([[x, y, z] for x in (-sx, sx) for y in (-sy, sy) for z in (-sz, sz)])
    if rotation is not None:
        corners = corners @ np.asarray(rotation).T
    corners += np.array(centre)
    quads = [(0, 1, 3, 2), (4, 6, 7, 5), (0, 4, 5, 1), (2, 3, 7, 6), (0, 2, 6, 4), (1, 5, 7, 3)]
    faces = []
    for a, b, c, d in quads:
        faces += [(corners[a], corners[b], corners[c]), (corners[a], corners[c], corners[d])]
    mesh.add_flat(material, faces)


def plate(mesh, material, centre, normal, along, half_size, lift=0.0):
    """A flat rectangle lying on a surface (for hatches and vents)."""
    n = normalise(normal)
    a = normalise(np.asarray(along) - np.dot(along, n) * n)
    b = np.cross(n, a)
    c = np.asarray(centre) + n * lift
    w, h = half_size
    p = [c - a * w - b * h, c + a * w - b * h, c + a * w + b * h, c - a * w + b * h]
    mesh.add_flat(material, [(p[0], p[1], p[2]), (p[0], p[2], p[3])])


def disc(mesh, material, centre, normal, radius, segments=24, lift=0.0):
    n = normalise(normal)
    helper = np.array([1.0, 0, 0]) if abs(n[0]) < 0.9 else np.array([0, 1.0, 0])
    u = normalise(np.cross(n, helper))
    v = np.cross(n, u)
    c = np.asarray(centre) + n * lift
    ring = [c + radius * (math.cos(a) * u + math.sin(a) * v) for a in np.linspace(0, 2 * math.pi, segments, endpoint=False)]
    mesh.add_flat(material, [(c, ring[i], ring[(i + 1) % segments]) for i in range(segments)])


def frame(mesh, material, centre, normal, along, half_size, width, lift=0.0):
    """A thin rectangular outline: the seam round a hatch."""
    n = normalise(normal)
    a = normalise(np.asarray(along) - np.dot(along, n) * n)
    b = np.cross(n, a)
    w, h = half_size
    for (cx, cy, hw, hh) in ((0, h - width / 2, w, width / 2), (0, -h + width / 2, w, width / 2),
                             (w - width / 2, 0, width / 2, h), (-w + width / 2, 0, width / 2, h)):
        plate(mesh, material, np.asarray(centre) + a * cx + b * cy, n, a, (hw, hh), lift)


def ring_torus(mesh, material, centre, axis, radius, tube, segments=20, sides=8):
    axis = normalise(axis)
    helper = np.array([1.0, 0, 0]) if abs(axis[0]) < 0.9 else np.array([0, 1.0, 0])
    u = normalise(np.cross(axis, helper))
    v = np.cross(axis, u)
    positions, normals = [], []
    for i in range(segments):
        a = 2 * math.pi * i / segments
        d = math.cos(a) * u + math.sin(a) * v
        for k in range(sides):
            b = 2 * math.pi * k / sides
            n = math.cos(b) * d + math.sin(b) * axis
            positions.append(np.asarray(centre) + d * radius + n * tube)
            normals.append(n)
    tris = []
    for i in range(segments):
        for k in range(sides):
            a = i * sides + k
            b = ((i + 1) % segments) * sides + k
            c = ((i + 1) % segments) * sides + (k + 1) % sides
            d = i * sides + (k + 1) % sides
            tris += [(a, b, c), (a, c, d)]
    mesh.add(material, positions, normals, np.array(tris))


# --- the whole boat ---
def deck_top_point(t, x=0.0):
    return np.array([x, float(top_y(t)), float(z_of(t))])


def t_of(z):
    return (z - STERN_Z) / LENGTH


def build_boat(detail=0):
    """detail 0: full model, 1: middle distance, 2: far away."""
    mesh = Mesh()
    stations_count = (90, 40, 16)[detail]
    ts, xyz = build_hull(mesh, stations_count)

    # Rubbing strake: a black rubber band along the sheer, round the bow.
    sheer = xyz[:, 5]
    ups = np.tile([0.0, 1.0, 0.0], (len(sheer), 1))
    outs = np.array([hull_point(t, 4, 5, 0.999)[1] for t in ts])
    outs[:, 1] = 0.0
    outs = normalise(outs + 1e-9)
    if detail < 2:
        rail = [(-0.004, -0.030), (0.020, -0.026), (0.028, 0.0), (0.020, 0.026), (-0.004, 0.030)]
    else:
        rail = [(-0.004, -0.030), (0.026, -0.030), (0.026, 0.030), (-0.004, 0.030)]
    sweep(mesh, "rubber", sheer[:-1], ups[:-1], outs[:-1], rail)
    # the band also runs across the transom
    stern_path = np.array([[x, sheer[0][1], STERN_Z] for x in np.linspace(sheer[0][0], -sheer[0][0], 12)])
    sweep(mesh, "rubber", stern_path, np.tile([0.0, 1, 0], (12, 1)), np.tile([0.0, 0, -1], (12, 1)), rail, both=False)

    if detail < 2:
        # Lifting strakes on the bow, the angled lines seen when it runs.
        for f_start, f_end in ((0.18, 0.40), (0.55, 0.78)):
            tt = np.linspace(0.50, 0.965, 26 if detail == 0 else 12)
            path, outs_s = [], []
            for i, t in enumerate(tt):
                f = f_start + (f_end - f_start) * i / (len(tt) - 1)
                j0, j1, ff = (3, 4, f / 0.55) if f < 0.55 else (4, 5, (f - 0.55) / 0.45)
                p, n = hull_point(t, j0, j1, ff)
                path.append(p)
                outs_s.append(n)
            path = np.array(path)
            outs_s = normalise(np.array(outs_s))
            along = np.gradient(path, axis=0)
            ups_s = normalise(np.cross(along, outs_s) * -1)
            fade = np.minimum(1.0, np.linspace(0, 6, len(tt))) * np.minimum(1.0, np.linspace(6, 0, len(tt)))
            prof = [(-0.004, -0.016), (0.014, -0.004), (-0.004, 0.014)]
            sweep(mesh, "hull", path, ups_s, outs_s, prof, scales=np.maximum(fade, 0.08))

    # Water-jet nozzle and steering bucket at the transom.
    jet_y = -0.17
    cylinder(mesh, "metal_dark", (0.0, jet_y, STERN_Z + 0.02), (0, 0, -1), 0.115, 0.10, segments=28 if detail == 0 else 12)
    cylinder(mesh, "metal_dark", (0.0, jet_y, STERN_Z - 0.08), (0, 0, -1), 0.100, 0.11, radius_top=0.080, segments=28 if detail == 0 else 12)
    if detail == 0:
        cylinder(mesh, "black", (0.0, jet_y, STERN_Z - 0.189), (0, 0, -1), 0.072, 0.002, segments=24)
        # steering bucket, raised clear of the nozzle, and its arms
        box(mesh, "metal_dark", (0.0, jet_y + 0.10, STERN_Z - 0.22), (0.19, 0.11, 0.025), rotation=rot_x(math.radians(-35)))
        for side in (-1, 1):
            box(mesh, "metal_dark", (side * 0.09, jet_y + 0.05, STERN_Z - 0.16), (0.012, 0.025, 0.13))
        # transom drain and tow eyes
        for side in (-1, 1):
            ring_torus(mesh, "metal", (side * 0.45, 0.16, STERN_Z - 0.03), (1, 0, 0), 0.03, 0.007)

    # --- deck fittings ---
    # Camera turret (gimbal) amidships, slightly forward.
    t_cam = 0.60
    base = deck_top_point(t_cam)
    seg = 32 if detail == 0 else 14
    cylinder(mesh, "hull", base + [0, -0.01, 0], (0, 1, 0), 0.11, 0.045, segments=seg, cap_bottom=False)
    cylinder(mesh, "hull", base + [0, 0.035, 0], (0, 1, 0), 0.060, 0.12, segments=seg, cap_bottom=False)
    head = base + [0, 0.15, 0]
    cylinder(mesh, "hull_light", head, (0, 1, 0), 0.105, 0.14, segments=seg, cap_top=False)
    dome(mesh, "hull_light", head + [0, 0.14, 0], (0, 1, 0), 0.105, segments=seg, rings=8 if detail == 0 else 4, height=0.085)
    cylinder(mesh, "hull_light", head, (0, -1, 0), 0.105, 0.0, segments=seg, cap_top=True, cap_bottom=False)
    if detail < 2:
        # sensor window on the front of the head
        lens_c = head + [0, 0.085, 0.104]
        disc(mesh, "glass", lens_c, (0, 0, 1), 0.042, segments=24, lift=0.004)
        ring_torus(mesh, "black", lens_c + [0, 0, 0.003], (0, 0, 1), 0.045, 0.006, segments=24, sides=6)
        if detail == 0:
            disc(mesh, "glass", lens_c + [0.0, -0.045, -0.004], (0, -0.2, 1), 0.016, segments=16, lift=0.006)
            disc(mesh, "glass", lens_c + [0.055, -0.010, -0.020], (0.45, 0, 0.9), 0.012, segments=16, lift=0.006)

    # Large flat hatch over the payload bay, aft of the camera.
    if detail < 2:
        z0, z1 = z_of(0.27), z_of(0.545)
        zc = (z0 + z1) / 2
        hatch_c = np.array([0.0, float(top_y(t_of(zc))), zc])
        half = (0.29, (z1 - z0) / 2)
        plate(mesh, "hull_light", hatch_c, (0, 1, 0), (1, 0, 0), half, lift=0.006)
        frame(mesh, "seam", hatch_c, (0, 1, 0), (1, 0, 0), (half[0] + 0.012, half[1] + 0.012), 0.014, lift=0.004)
        if detail == 0:
            for sx in (-1, 1):
                for sz in (-1, 1):
                    disc(mesh, "black", hatch_c + [sx * (half[0] - 0.04), 0, sz * (half[1] - 0.04)], (0, 1, 0), 0.012, segments=10, lift=0.008)

    # Small twin-lens camera box on the forward deck.
    t_box = 0.80
    box_c = deck_top_point(t_box) + [0.0, 0.03, 0.0]
    box(mesh, "hull_light", box_c, (0.16, 0.06, 0.08))
    if detail < 2:
        for sx in (-0.04, 0.04):
            disc(mesh, "glass", box_c + [sx, 0.0, 0.041], (0, 0, 1), 0.016, segments=16, lift=0.002)
            ring_torus(mesh, "black", box_c + [sx, 0.0, 0.043], (0, 0, 1), 0.018, 0.004, segments=16, sides=5)

    # Round hatch on the forward deck slope, left side, and a vent on the right.
    if detail < 2:
        p, n = hull_point(0.82, 6, 7, 0.55)
        p[0] *= -1
        n[0] *= -1
        disc(mesh, "black", p, n, 0.075, segments=28, lift=0.004)
        disc(mesh, "seam", p, n, 0.058, segments=28, lift=0.006)
        p, n = hull_point(0.70, 6, 7, 0.5)
        frame(mesh, "seam", p, n, (0, 0, 1), (0.11, 0.045), 0.008, lift=0.004)
        if detail == 0:
            for k in range(7):
                plate(mesh, "seam", p + np.array([0, 0, -0.075 + 0.025 * k]), n, (0, 0, 1), (0.004, 0.030), lift=0.005)

    # Flat satellite antenna on a short post at the stern.
    t_sat = 0.075
    sat_base = deck_top_point(t_sat, 0.10)
    cylinder(mesh, "hull", sat_base, (0, 1, 0), 0.045, 0.07, segments=16 if detail == 0 else 8, cap_bottom=False)
    sat_c = sat_base + [0, 0.07, 0]
    cylinder(mesh, "hull_light", sat_c, (0, 1, 0), 0.25, 0.035, radius_top=0.235, segments=48 if detail == 0 else 16)
    if detail == 0:
        dome(mesh, "hull_light", sat_c + [0, 0.035, 0], (0, 1, 0), 0.235, segments=48, rings=4, height=0.012)

    # GPS puck and a short whip aerial aft.
    if detail < 2:
        gps = deck_top_point(0.17, -0.24)
        dome(mesh, "white", gps, (0, 1, 0), 0.05, segments=16, rings=4, height=0.03)
        whip = deck_top_point(0.12, -0.30)
        cylinder(mesh, "black", whip, (0, 1, 0), 0.018, 0.05, segments=10)
        cylinder(mesh, "black", whip + [0, 0.05, 0], (0, 1, 0), 0.006, 0.55 if detail == 0 else 0.4, radius_top=0.003, segments=8)

    # Small black fittings on the bow, and the towing eye on the stem.
    if detail < 2:
        for side in (-1, 1):
            t = 0.90
            p = np.array([side * float(sheer_half_beam(t)) * 0.82, float(sheer_y(t)) + 0.065, float(z_of(t))])
            cylinder(mesh, "black", p, (0, 1, 0), 0.022, 0.03, segments=12)
            dome(mesh, "black", p + [0, 0.03, 0], (0, 1, 0), 0.022, segments=12, rings=3)
        stem = section(0.985)
        ring_torus(mesh, "metal", (0.0, float(stem[2][1]) + 0.02, float(z_of(0.985)) + 0.01), (1, 0, 0), 0.032, 0.008)

    return mesh


def rot_x(a):
    c, s = math.cos(a), math.sin(a)
    return np.array([[1, 0, 0], [0, c, -s], [0, s, c]])


# Wake effect points, used by the model's XML.
EFFECT_NODES = {
    "wakel": (0.45, 0.0, STERN_Z - 0.2),
    "waker": (-0.45, 0.0, STERN_Z - 0.2),
    "bwake": (0.0, 0.0, BOW_Z - 1.6),
}

MATERIALS = {
    # name: (linear base colour, metallic, roughness)
    "hull": ((0.235, 0.265, 0.295), 0.0, 0.52),
    "hull_light": ((0.265, 0.295, 0.325), 0.0, 0.48),
    "hull_bottom": ((0.20, 0.225, 0.25), 0.0, 0.62),
    "seam": ((0.055, 0.060, 0.066), 0.0, 0.7),
    "rubber": ((0.012, 0.012, 0.013), 0.0, 0.85),
    "black": ((0.02, 0.02, 0.022), 0.0, 0.6),
    "glass": ((0.006, 0.008, 0.012), 0.2, 0.06),
    "metal": ((0.55, 0.56, 0.58), 1.0, 0.32),
    "metal_dark": ((0.16, 0.17, 0.18), 0.8, 0.45),
    "white": ((0.80, 0.80, 0.78), 0.0, 0.45),
}
