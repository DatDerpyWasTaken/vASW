"""Build the vASW sonobuoy as an MSFS package.

    python build_sonobuoy.py            builds ./vasw-sonobuoy and the previews
    python build_sonobuoy.py --install  also copies it into every MSFS Community folder found

MSFS loads it after a restart.
"""
import json
import os
import shutil
import sys
import uuid

import buoy_geometry as shapes  # also puts usv_model on the path
import build_usv as packer
import render_usv

HERE = os.path.dirname(os.path.abspath(__file__))
PACKAGE = "vasw-sonobuoy"
VERSION = "1.0.0"
LODS = ((0, 8), (1, 2), (2, 0))  # (detail, percent of the screen it must fill)


def build(out_dir):
    root = os.path.join(out_dir, PACKAGE)
    if os.path.isdir(root):
        shutil.rmtree(root)
    folder = os.path.join(root, "SimObjects", "Misc", PACKAGE)
    config = ""
    for index, (title, shape) in enumerate(shapes.SHAPES.items()):
        name = title.lower().replace(" ", "-")
        model = os.path.join(folder, f"model.{name}")
        os.makedirs(model)
        lods = ""
        for detail, size in LODS:
            mesh = shape(detail)
            packer.write_gltf(mesh, model, f"{name}_LOD{detail}", shapes.MATERIALS, {}, "sonobuoy", shapes.EXTRA)
            lods += f'\t\t<LOD MinSize="{size}" ModelFile="{name}_LOD{detail}.gltf"/>\n'
            print(f"{title} LOD{detail}: {mesh.triangle_count()} triangles")
        with open(os.path.join(model, f"{name}.xml"), "w", encoding="utf-8") as file:
            file.write(f'<?xml version="1.0" ?>\n<ModelInfo version="1.1" guid="{{{uuid.uuid5(uuid.NAMESPACE_URL, title)}}}">\n\t<LODS>\n{lods}\t</LODS>\n</ModelInfo>\n')
        with open(os.path.join(model, "model.cfg"), "w", encoding="utf-8") as file:
            file.write(f"[models]\nnormal={name}.xml\n")
        config += f"[fltsim.{index}]\ntitle={title}\nmodel={name}\ntexture=\n\n"
    with open(os.path.join(folder, "sim.cfg"), "w", encoding="utf-8") as file:
        file.write(f"[VERSION]\nMajor=1\nMinor=0\n\n{config}[General]\ncategory=StaticObject\nDistanceToNotAnimate=500\n")
    info = os.path.join(root, "ContentInfo", PACKAGE)
    os.makedirs(info)
    picture(shapes.parachute(0), (2.6, 0.3, 2.2), (0, 0.45, 0), (412, 170), 34).convert("RGB").save(os.path.join(info, "Thumbnail.jpg"), quality=92)
    with open(os.path.join(root, "manifest.json"), "w", encoding="utf-8") as file:
        json.dump({
            "dependencies": [], "content_type": "SCENERY", "title": "vASW Sonobuoy", "manufacturer": "vASW", "creator": "vASW", "package_version": VERSION,
            "minimum_game_version": "1.37.19", "release_notes": {"neutral": {"LastUpdate": "", "OlderHistory": ""}},
        }, file, indent=2)
    packer.write_layout(root)
    return root


def picture(mesh, eye, target, size=(640, 640), fov=32.0, water=False):
    return render_usv.render(mesh, eye, target, size, fov, water, background=(0.55, 0.66, 0.78), cull=False, table=shapes.MATERIALS)


def previews(folder):
    os.makedirs(folder, exist_ok=True)
    splash = shapes.spout(0)
    for part in (shapes.crown(0), shapes.foam(0, 1.5)):
        for material, (points, normals, uvs, triangles) in part.merged().items():
            splash.add(material, points, normals, triangles, uvs)
    floating = shapes.afloat(0)
    for name, mesh, view in (
        ("closed", shapes.closed(0), dict(eye=(1.3, 0.35, 1.3), target=(0, 0, 0))),
        ("opening", shapes.opening(0), dict(eye=(2.9, 0.4, 2.4), target=(0, 0.6, 0), fov=36)),
        ("parachute", shapes.parachute(0), dict(eye=(3.2, -0.1, 1.7), target=(0, 0.55, 0), fov=36)),
        ("splash", splash, dict(eye=(7.5, 1.9, 4.5), target=(0, 1.4, 0), water=True)),
        ("afloat", floating, dict(eye=(1.7, 0.75, 1.0), target=(0, 0.2, 0), water=True)),
        ("canopy_on_water", shapes.cloth(0), dict(eye=(1.7, 0.9, 1.0), target=(0, 0, 0), water=True)),
    ):
        picture(mesh, **view).save(os.path.join(folder, f"{name}.png"))


if __name__ == "__main__":
    package = build(HERE)
    print("built", package)
    previews(os.path.join(HERE, "previews"))
    if "--install" in sys.argv:
        for target in packer.install(package, PACKAGE):
            print("installed", target)
