"""Build the vASW drone boat as an MSFS package.

    python build_usv.py            builds ./vasw-usv-drone-boat
    python build_usv.py --install  also copies it into every MSFS Community folder found

The package holds one SimObject boat, "vASW USV Drone Boat", with three levels
of detail. MSFS loads it after a restart, and vASW lists it in its model browser.
"""
import json
import os
import shutil
import struct
import sys
import time
import uuid

import numpy as np

import usv_geometry as geo

HERE = os.path.dirname(os.path.abspath(__file__))
PACKAGE = "vasw-usv-drone-boat"
OBJECT = "vasw-usv"
TITLE = "vASW USV Drone Boat"
VERSION = "1.0.0"
LODS = ((0, 20), (1, 6), (2, 0))  # (detail, MinSize: percent of the screen the boat must fill)
# Wake effects from the Seafront Vessels Core library (small boat). Without it the boat just has no wake.
WAKE_FX = "{355F1A56-394A-44C6-8A02-14BBF85A4B10}"
BOW_WAKE_FX = "{B10F1A56-394A-44C6-8A02-14BBF85A4B10}"
MODEL_GUID = "{6f0c2a51-7d3e-4b8e-9a51-2c1d0e5a7b31}"


def write_gltf(mesh, folder, name, table=geo.MATERIALS, effects=geo.EFFECT_NODES, label="usv", extra=None):
    """A plain glTF 2.0 file and its .bin. Colours only, no textures.

    extra: more glTF settings for some materials, e.g. {"canopy": {"doubleSided": True}}."""
    blob = bytearray()
    accessors, views, primitives, materials = [], [], [], []

    def add_view(data, target):
        while len(blob) % 4:
            blob.append(0)
        views.append({"buffer": 0, "byteOffset": len(blob), "byteLength": len(data), "target": target})
        blob.extend(data)
        return len(views) - 1

    def add_accessor(array, kind, component, with_bounds=False):
        view = add_view(array.tobytes(), 34963 if kind == "SCALAR" else 34962)
        acc = {"bufferView": view, "componentType": component, "count": int(array.shape[0]), "type": kind}
        if with_bounds:
            acc["min"] = [float(v) for v in array.min(axis=0)]
            acc["max"] = [float(v) for v in array.max(axis=0)]
        accessors.append(acc)
        return len(accessors) - 1

    lo, hi = np.full(3, np.inf), np.full(3, -np.inf)
    for material, (p, n, uv, tris) in mesh.merged().items():
        base, metal, rough = table[material]
        materials.append({
            "name": f"{label}_{material}",
            "pbrMetallicRoughness": {
                "baseColorFactor": [float(base[0]), float(base[1]), float(base[2]), 1.0],
                "metallicFactor": float(metal),
                "roughnessFactor": float(rough),
            },
            **(extra or {}).get(material, {}),
        })
        p = p.astype(np.float32)
        # drop triangles with no area (where panels pinch to a point at the bow)
        corners = p[tris]
        area = np.linalg.norm(np.cross(corners[:, 1] - corners[:, 0], corners[:, 2] - corners[:, 0]), axis=1)
        tris = tris[area > 1e-10]
        length = np.linalg.norm(n, axis=1)
        n = np.where(length[:, None] > 1e-8, n / np.maximum(length, 1e-12)[:, None], [0.0, 1.0, 0.0]).astype(np.float32)
        lo, hi = np.minimum(lo, p.min(axis=0)), np.maximum(hi, p.max(axis=0))
        index_type = (np.uint16, 5123) if len(p) < 65535 else (np.uint32, 5125)
        primitives.append({
            "attributes": {
                "POSITION": add_accessor(p, "VEC3", 5126, True),
                "NORMAL": add_accessor(n, "VEC3", 5126),
                "TEXCOORD_0": add_accessor(uv.astype(np.float32), "VEC2", 5126),
            },
            "indices": add_accessor(tris.reshape(-1).astype(index_type[0]), "SCALAR", index_type[1]),
            "material": len(materials) - 1,
            "mode": 4,
        })

    nodes = [{"name": f"{label}_body", "mesh": 0}]
    for effect, position in effects.items():
        nodes.append({"name": effect, "translation": [float(v) for v in position]})
    gltf = {
        "asset": {"version": "2.0", "generator": "vASW usv_model/build_usv.py", "copyright": "vASW"},
        "scene": 0,
        "scenes": [{"name": "Scene", "nodes": list(range(len(nodes)))}],
        "nodes": nodes,
        "meshes": [{"name": label, "primitives": primitives}],
        "materials": materials,
        "accessors": accessors,
        "bufferViews": views,
        "buffers": [{"byteLength": len(blob), "uri": f"{name}.bin"}],
    }
    with open(os.path.join(folder, f"{name}.bin"), "wb") as f:
        f.write(blob)
    with open(os.path.join(folder, f"{name}.gltf"), "w", encoding="utf-8") as f:
        json.dump(gltf, f, indent=1)
    return lo, hi


def model_xml(lod_files):
    lods = "\n".join(f'\t\t<LOD MinSize="{size}" ModelFile="{file}"/>' for file, size in lod_files)
    wake = ""
    for component, node, fx in (("FX_WakeL", "wakel", WAKE_FX), ("FX_WakeR", "waker", WAKE_FX), ("FX_BWake", "bwake", BOW_WAKE_FX)):
        wake += f"""
		<Component ID="{component}">
			<OverrideTemplateParameters>
				<FX_GUID>{fx}</FX_GUID>
				<FX_CODE>(A:GROUND VELOCITY, knot) 6 &gt;</FX_CODE>
			</OverrideTemplateParameters>
			<Component ID="{component}_node" Node="{node}">
				<UseTemplate Name="ASOBO_GT_FX"/>
			</Component>
		</Component>"""
    return f"""<?xml version="1.0" ?>
<ModelInfo version="1.1" guid="{MODEL_GUID}">
	<LODS>
{lods}
	</LODS>
	<Behaviors>
		<Include ModelBehaviorFile="Asobo\\Generic\\FX.xml"/>{wake}
	</Behaviors>
</ModelInfo>
"""


SIM_CFG = f"""[fltsim.0]
title={TITLE}
model=
texture=

[General]
category=Boat
DistanceToNotAnimate=50

[contact_points]
static_pitch=0.0                //degrees, pitch when at rest on the ground (+=Up, -=Dn)
static_cg_height=0.0             //feet, altitude of CG when at rest on the ground

[DesignSpecs]
max_speed_mph = 56
acceleration_constants = 0.4, 0.5               //Time constant (effects responsiveness), and max acceleration (Gs)
deceleration_constants = 1.5, 0.5               //Time constant (effects responsiveness), and max acceleration (Gs)
SternPosition = 0

[Effects]
wake = fx_wake_s
"""


def filetime(path):
    return int(os.path.getmtime(path) * 10_000_000) + 116444736000000000


def write_layout(root):
    content = []
    for folder, _, files in os.walk(root):
        for name in sorted(files):
            full = os.path.join(folder, name)
            rel = os.path.relpath(full, root).replace(os.sep, "/")
            if rel in ("layout.json", "manifest.json"):
                continue
            content.append({"path": rel, "size": os.path.getsize(full), "date": filetime(full)})
    content.sort(key=lambda item: item["path"].lower())
    with open(os.path.join(root, "layout.json"), "w", encoding="utf-8") as f:
        json.dump({"content": content}, f, indent=2)


def build(out_dir):
    root = os.path.join(out_dir, PACKAGE)
    if os.path.isdir(root):
        shutil.rmtree(root)
    sim = os.path.join(root, "SimObjects", "Boats", OBJECT)
    model = os.path.join(sim, "model")
    os.makedirs(model)
    lod_files = []
    for detail, size in LODS:
        name = f"{OBJECT}_LOD{detail}"
        mesh = geo.build_boat(detail)
        lo, hi = write_gltf(mesh, model, name)
        lod_files.append((f"{name}.gltf", size))
        print(f"LOD{detail}: {mesh.triangle_count()} triangles, {hi - lo} m")
    with open(os.path.join(model, f"{OBJECT}.xml"), "w", encoding="utf-8") as f:
        f.write(model_xml(lod_files))
    with open(os.path.join(model, "model.cfg"), "w", encoding="utf-8") as f:
        f.write(f"[models]\nnormal={OBJECT}.xml\n")
    with open(os.path.join(sim, "sim.cfg"), "w", encoding="utf-8") as f:
        f.write(SIM_CFG)

    info = os.path.join(root, "ContentInfo", PACKAGE)
    os.makedirs(info)
    try:
        import render_usv
        shot = render_usv.render(geo.build_boat(0), eye=(7.5, 1.6, 3.5), target=(0, 0.2, 0.0), water=True, size=(412, 170), fov=22, ss=3)
        shot.convert("RGB").save(os.path.join(info, "Thumbnail.jpg"), quality=92)
    except Exception as exc:  # the picture is only for the MSFS content manager
        print(f"No thumbnail: {exc}")

    manifest = {
        "dependencies": [],
        "content_type": "MISC",
        "title": TITLE,
        "manufacturer": "vASW",
        "creator": "vASW",
        "package_version": VERSION,
        "minimum_game_version": "1.37.19",
        "release_notes": {"neutral": {"LastUpdate": "", "OlderHistory": ""}},
    }
    with open(os.path.join(root, "manifest.json"), "w", encoding="utf-8") as f:
        json.dump(manifest, f, indent=2)
    write_layout(root)
    return root


def install(root, package=PACKAGE):
    sys.path.insert(0, os.path.dirname(HERE))
    done = []
    for community in community_dirs():
        target = os.path.join(community, package)
        if os.path.isdir(target):
            shutil.rmtree(target)
        shutil.copytree(root, target)
        done.append(target)
    return done


def community_dirs():
    """The same search vASW uses (see msfs_community_dirs in vASW.py)."""
    import re
    found = []
    roots = []
    appdata, local = os.environ.get("APPDATA", ""), os.environ.get("LOCALAPPDATA", "")
    if appdata:
        roots += [os.path.join(appdata, "Microsoft Flight Simulator 2024"), os.path.join(appdata, "Microsoft Flight Simulator")]
    if local:
        roots += [os.path.join(local, "Packages", n, "LocalCache") for n in ("Microsoft.Limitless_8wekyb3d8bbwe", "Microsoft.FlightSimulator_8wekyb3d8bbwe")]
    for sim_root in roots:
        candidates = [os.path.join(sim_root, "Packages", "Community")]
        try:
            with open(os.path.join(sim_root, "UserCfg.opt"), encoding="utf-8", errors="ignore") as cfg:
                for line in cfg:
                    if line.strip().lower().startswith("installedpackagespath"):
                        path = line.split(None, 1)[1].strip().strip('"')
                        candidates.append(os.path.join(path, "Community"))
        except OSError:
            pass
        for c in candidates:
            if os.path.isdir(c) and c not in found:
                found.append(c)
    return found


if __name__ == "__main__":
    root = build(HERE)
    print("built", root)
    if "--install" in sys.argv:
        for target in install(root):
            print("installed", target)
