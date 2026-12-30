"""Preview pictures of the drone boat, drawn in software (no MSFS needed).

    python render_usv.py [out_folder]
"""
import math
import os
import sys

import numpy as np
from PIL import Image

import usv_geometry as geo


def look_at(eye, target, up=(0, 1, 0)):
    f = geo.normalise(np.asarray(target, float) - eye)
    r = geo.normalise(np.cross(f, up))
    u = np.cross(r, f)
    return r, u, f


def linear_to_srgb(c):
    c = np.clip(c, 0, 1)
    return np.where(c <= 0.0031308, 12.92 * c, 1.055 * c ** (1 / 2.4) - 0.055)


def render(mesh, eye, target, size=(1280, 720), fov=32.0, water=False, background=(0.62, 0.64, 0.66), ss=2, cull=True, table=geo.MATERIALS):
    w, h = size[0] * ss, size[1] * ss
    eye = np.asarray(eye, float)
    r, u, f = look_at(eye, target)
    focal = 0.5 * h / math.tan(math.radians(fov) / 2)
    colour = np.zeros((h, w, 3))
    depth = np.full((h, w), np.inf)

    sun = geo.normalise(np.array([-0.45, 0.75, 0.50]))
    sky = np.array([0.55, 0.62, 0.72])

    # background: plain studio grey, or sea and sky
    ys, xs = np.mgrid[0:h, 0:w]
    rays = geo.normalise((xs[..., None] - w / 2) * r + (h / 2 - ys[..., None]) * u + focal * f)
    if water:
        t_hit = np.where(rays[..., 1] < -1e-6, -eye[1] / np.minimum(rays[..., 1], -1e-6), np.inf)
        sky_col = np.array([0.50, 0.60, 0.72]) * (0.8 + 0.2 * np.clip(rays[..., 1:2] * 4, 0, 1))
        hit = eye + rays * np.minimum(t_hit, 1e4)[..., None]
        ripple = 0.5 + 0.5 * np.sin(hit[..., 0] * 3.1 + np.sin(hit[..., 2] * 0.7) * 2) * np.sin(hit[..., 2] * 2.3 + hit[..., 0] * 0.4)
        fres = 0.04 + 0.96 * (1 - np.clip(-rays[..., 1], 0, 1)) ** 5
        sea_col = np.array([0.03, 0.07, 0.13]) * (0.75 + 0.5 * ripple[..., None]) + fres[..., None] * np.array([0.45, 0.52, 0.62]) * 0.6
        colour[:] = np.where(np.isfinite(t_hit)[..., None], sea_col, sky_col)
        depth = np.where(np.isfinite(t_hit), t_hit * np.einsum("ijk,k->ij", rays, f), np.inf)
    else:
        grad = 0.85 + 0.15 * (ys / h)
        colour[:] = np.array(background) ** 2.2 * grad[..., None]

    for material, (p, n, uv, tris) in mesh.merged().items():
        base, metal, rough = table[material]
        base = np.array(base)
        rel = p - eye
        cz = rel @ f
        sx = w / 2 + focal * (rel @ r) / np.maximum(cz, 1e-6)
        sy = h / 2 - focal * (rel @ u) / np.maximum(cz, 1e-6)
        # shade at vertices (Gouraud), good enough at this resolution with smooth normals
        view = geo.normalise(-rel)
        nn = geo.normalise(n)
        ndl = np.clip(nn @ sun, 0, 1)
        half = geo.normalise(view + sun)
        shin = 2.0 / max(rough ** 4, 1e-4)
        spec_strength = 0.04 + 0.96 * metal
        spec = spec_strength * np.clip(np.einsum("ij,ij->i", nn, half), 0, 1) ** min(shin, 2000) * (shin + 8) / 25
        hemi = 0.5 + 0.5 * nn[:, 1]
        diffuse_col = base * (1 - metal)
        fres = (1 - np.clip(np.einsum("ij,ij->i", nn, view), 0, 1)) ** 5
        refl = sky[None, :] * (0.04 + 0.96 * metal) * (0.4 + 0.6 * hemi[:, None]) * (1 - rough * 0.7) + fres[:, None] * sky * 0.25 * (1 - rough)
        vcol = (diffuse_col[None, :] * (2.6 * ndl[:, None] * np.array([1.0, 0.97, 0.92]) + sky[None, :] * (0.35 + 0.45 * hemi[:, None]))
                + spec[:, None] * np.array([1.0, 0.98, 0.94]) * 2.2 + refl * (0.6 if metal else 0.25))
        for a, b, c in tris:
            if cz[a] <= 0.05 or cz[b] <= 0.05 or cz[c] <= 0.05:
                continue
            x0, x1, x2 = sx[a], sx[b], sx[c]
            y0, y1, y2 = sy[a], sy[b], sy[c]
            area = (x1 - x0) * (y2 - y0) - (x2 - x0) * (y1 - y0)
            if abs(area) < 1e-9 or (cull and area > 0):
                continue  # back faces are hidden, as MSFS does
            minx = max(int(min(x0, x1, x2)), 0)
            maxx = min(int(max(x0, x1, x2)) + 1, w - 1)
            miny = max(int(min(y0, y1, y2)), 0)
            maxy = min(int(max(y0, y1, y2)) + 1, h - 1)
            if minx > maxx or miny > maxy:
                continue
            gx, gy = np.meshgrid(np.arange(minx, maxx + 1) + 0.5, np.arange(miny, maxy + 1) + 0.5)
            w0 = ((x1 - gx) * (y2 - gy) - (x2 - gx) * (y1 - gy)) / area
            w1 = ((x2 - gx) * (y0 - gy) - (x0 - gx) * (y2 - gy)) / area
            w2 = 1 - w0 - w1
            inside = (w0 >= -1e-6) & (w1 >= -1e-6) & (w2 >= -1e-6)
            if not inside.any():
                continue
            # perspective-correct depth
            iz = w0 / cz[a] + w1 / cz[b] + w2 / cz[c]
            z = 1 / iz
            region = depth[miny:maxy + 1, minx:maxx + 1]
            closer = inside & (z < region)
            if not closer.any():
                continue
            pa, pb, pc = w0 / cz[a] * z, w1 / cz[b] * z, w2 / cz[c] * z
            col = pa[..., None] * vcol[a] + pb[..., None] * vcol[b] + pc[..., None] * vcol[c]
            region[closer] = z[closer]
            colour[miny:maxy + 1, minx:maxx + 1][closer] = col[closer]

    img = linear_to_srgb(colour * 0.85)
    img = (img * 255).astype(np.uint8)
    pil = Image.fromarray(img).resize(size, Image.LANCZOS)
    return pil


def views(mesh):
    return {
        "usv_three_quarter": dict(eye=(4.6, 2.0, 5.2), target=(0, 0.15, 0.3)),
        "usv_side": dict(eye=(9.5, 0.9, 0.0), target=(0, 0.1, 0.0), fov=34),
        "usv_bow_high": dict(eye=(-2.6, 2.6, 5.6), target=(0, 0.25, 0.2)),
        "usv_at_sea": dict(eye=(7.5, 1.6, 3.5), target=(0, 0.2, 0.0), water=True),
        "usv_stern": dict(eye=(-3.6, 1.9, -5.0), target=(0, 0.2, -0.6)),
        "usv_top": dict(eye=(0.001, 10.5, 0.0), target=(0, 0, 0), fov=34),
    }


if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else "previews"
    os.makedirs(out, exist_ok=True)
    detail = int(sys.argv[2]) if len(sys.argv) > 2 else 0
    mesh = geo.build_boat(detail)
    for name, kw in views(mesh).items():
        render(mesh, **kw).save(os.path.join(out, f"{name}.png"))
        print("saved", name)
