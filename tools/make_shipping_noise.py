"""Make assets/shipping_noise.npz: how loud merchant ships are at each place in the world.

Source: World Bank / IMF "Global Shipping Traffic Density", all ships, AIS positions
2015-2021, CC BY 4.0. https://datacatalog.worldbank.org/search/dataset/0037580
Unpack shipdensity_global.tif (9.8 GB) from the zip, then from the repository run:

    python tools/make_shipping_noise.py path/to/shipdensity_global.tif

About 2% of the raster's cells hold the cell's number instead of a count, and most
cells in busy lanes do. Empty cells never do, so a number still says ships were there.
"""
import concurrent.futures
import json
import math
import os
import struct
import sys

import numpy as np

TILE = 128
BLOCK = 10  # raster cells in a block of 0.05 degrees
MAX_COUNT = 2000  # more is a cell number, or ships that lie still
STEP = 0.25  # degrees, of the finished map
RANGE_NM = 300.0
# vASW used 56 dB everywhere, balanced for flying around the UK, so that stays the middle
# level there. Sound in vASW loses 10 dB for ten times the distance, not about 17 as at sea,
# so differences are made smaller by as much: then ranges change as they would at sea.
USUAL_DB = 56.0
USUAL_BOX = (48.0, 62.0, -14.0, 3.0)  # south, north, west, east
SCALE = 10.0 / 17.0
# Wenz's light and heavy shipping are 20 dB apart, which is 12 on this scale.
LOWEST_DB, HIGHEST_DB = 50.0, 62.0


def read_layout(path):
    """(width, height, tile offsets, centre of the first cell). BigTIFF, not compressed, in tiles."""
    with open(path, "rb") as file:
        head = file.read(16)
        if head[:4] != b"II+\0":
            raise SystemExit("Not the BigTIFF this was written for.")
        file.seek(struct.unpack("<Q", head[8:])[0])
        tags = {}
        for _ in range(struct.unpack("<Q", file.read(8))[0]):
            entry = file.read(20)
            tag, kind, count = struct.unpack("<HHQ", entry[:12])
            tags[tag] = (count, struct.unpack("<H" if kind == 3 else "<I" if kind == 4 and count == 1 else "<Q", entry[12:12 + (2 if kind == 3 else 4 if kind == 4 and count == 1 else 8)])[0])
        if tags[259][1] != 1 or tags[322][1] != TILE:
            raise SystemExit("The raster is packed in another way than expected.")
        count, where = tags[324]
        file.seek(where)
        offsets = np.frombuffer(file.read(8 * count), "<u8").astype(np.int64)
        file.seek(tags[33922][1])
        tie = struct.unpack("<6d", file.read(48))
    return tags[256][1], tags[257][1], offsets, (tie[3], tie[4])


def read_blocks(job):
    """Traffic in each block of some rows of tiles."""
    path, width, height, offsets, first, last = job
    across = -(-width // TILE)
    data = np.memmap(path, "u1", "r")
    rows = [
        np.concatenate([data[at:at + TILE * TILE * 4] for at in offsets[r * across:(r + 1) * across]])
        .view("<i4").reshape(across, TILE, TILE).transpose(1, 0, 2).reshape(TILE, -1) for r in range(first, last)
    ]
    cells = np.vstack(rows)[:height - first * TILE, :360 * 200]
    cells = cells[:len(cells) // BLOCK * BLOCK]

    def total(values):
        return values.reshape(len(cells) // BLOCK, BLOCK, -1, BLOCK).sum(axis=(1, 3), dtype=np.int64)

    used = cells > 0
    real = used & (cells <= MAX_COUNT)
    return total(used), total(real), total(np.where(real, cells, 0))


def traffic(path):
    """(ships in each 0.05 degree block, latitude and longitude of its first corner)."""
    width, height, offsets, tie = read_layout(path)
    down = -(-height // TILE)
    jobs = [(path, width, height, offsets, r, min(down, r + 5)) for r in range(0, down, 5)]  # 640 rows: whole blocks
    with concurrent.futures.ProcessPoolExecutor() as pool:
        used, real, counts = (np.vstack(part) for part in zip(*pool.map(read_blocks, jobs)))
    share = used / BLOCK ** 2
    by_counts = share * counts / np.maximum(real, 1)
    by_empty = -np.log(np.maximum(1.0 - share, 0.5 / BLOCK ** 2))
    # A few cell numbers are small enough to pass for counts, so counts may only go so far.
    return np.where(real >= 3, np.clip(by_counts, by_empty, 20.0 * by_empty), by_empty) * BLOCK ** 2, tie


def coarse(blocks, tie):
    """Traffic per 0.25 degree cell, from 90 N and 180 W."""
    grid = np.zeros((int(180 / STEP), int(360 / STEP)))
    rows = np.floor((90.0 - tie[1] + (np.arange(blocks.shape[0]) + 0.5) * 0.05) / STEP).astype(int)
    cols = np.floor((tie[0] + 180.0 + (np.arange(blocks.shape[1]) + 0.5) * 0.05) / STEP).astype(int) % grid.shape[1]
    np.add.at(grid, (rows[:, None], cols[None, :]), blocks)
    return grid


def land_cells(path=os.path.join("assets", "land.geojson")):
    from PIL import Image, ImageDraw
    fine = 4
    image = Image.new("1", (int(360 / STEP) * fine, int(180 / STEP) * fine))
    draw = ImageDraw.Draw(image)
    for feature in json.load(open(path, encoding="utf-8"))["features"]:
        shape = feature["geometry"]
        for polygon in [shape["coordinates"]] if shape["type"] == "Polygon" else shape["coordinates"]:
            for ring, fill in zip(polygon, [1] + [0] * len(polygon)):
                draw.polygon([((lon + 180) / STEP * fine, (90 - lat) / STEP * fine) for lon, lat in ring], fill=fill)
    cells = np.array(image, dtype=np.float32).reshape(int(180 / STEP), fine, int(360 / STEP), fine).mean(axis=(1, 3))
    return cells > 0.75


def heard(ships, land):
    """Sound power from all ships around each cell. Goes out along bearings until it meets land."""
    height, width = ships.shape
    lats = 90.0 - (np.arange(height) + 0.5) * STEP
    area = (60.0 * STEP) ** 2 * np.maximum(np.cos(np.radians(lats)), 0.02)
    density = ships / area[:, None]  # ships in a square NM
    rows, cols = np.meshgrid(np.arange(height), np.arange(width), indexing="ij")
    power = np.zeros(ships.shape)
    edges = np.concatenate(([0.0, 5.0], np.arange(15.0, RANGE_NM + 1, 10.0)))
    bearings = 48
    for bearing in np.arange(bearings) * 2 * math.pi / bearings:
        clear = np.ones(ships.shape, dtype=bool)
        for near, far in zip(edges, edges[1:]):
            middle = (near + far) / 2
            r = np.rint(rows - middle * math.cos(bearing) / 60.0 / STEP).astype(int)
            east = middle * math.sin(bearing) / 60.0 / STEP / np.maximum(np.cos(np.radians(lats)), 0.02)
            c = np.rint(cols + east[:, None]).astype(int) % width
            inside = (r >= 0) & (r < height)
            r = np.clip(r, 0, height - 1)
            clear &= inside & (~land[r, c] | (middle < 10.0))
            metres = max(middle, 2.0) * 1852.0
            loss_db = 15.0 * math.log10(metres) + 0.003 * metres / 1000.0
            power += clear * density[r, c] * math.pi * (far ** 2 - near ** 2) / bearings * 10 ** (-loss_db / 10)
    return power


def finish(power, land):
    """dB on vASW's scale, with places on land given the level of the nearest sea."""
    from scipy.ndimage import distance_transform_edt
    level = 10.0 * np.log10(np.maximum(power, 1e-30))
    lats, lons = 90.0 - (np.arange(level.shape[0]) + 0.5) * STEP, -180.0 + (np.arange(level.shape[1]) + 0.5) * STEP
    south, north, west, east = USUAL_BOX
    box = ((lats > south) & (lats < north))[:, None] & ((lons > west) & (lons < east))[None, :] & ~land
    level = np.clip(USUAL_DB + SCALE * (level - np.median(level[box])), LOWEST_DB, HIGHEST_DB)
    rows, cols = distance_transform_edt(land, return_distances=False, return_indices=True)
    return level[rows, cols]


def main():
    ships = coarse(*traffic(sys.argv[1]))
    land = land_cells()
    level = finish(heard(ships, land), land)[::-1]  # from the south up
    np.savez_compressed(
        os.path.join("assets", "shipping_noise.npz"), db=np.rint(level * 4).astype(np.uint16),
        south=-90.0 + STEP / 2, west=-180.0 + STEP / 2, step=STEP
    )
    if len(sys.argv) > 2:
        np.savez(sys.argv[2], ships=ships, land=land)


if __name__ == "__main__":
    main()
