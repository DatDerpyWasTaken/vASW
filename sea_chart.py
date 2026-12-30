"""The picture behind the MAP page: a Mercator chart with solid land, shaded sea and smooth lines.

This is drawing only. Everywhere else vASW keeps a position as latitude and longitude, or as a
"world" position on a flat 8000 x 4000 picture (x is longitude, y is latitude). A "chart" position
has the same x, with y moved to where Mercator puts that latitude.
"""
import math
import threading
import time

import numpy as np
import pygame

WORLD_WIDTH, WORLD_HEIGHT = 8000.0, 4000.0
RADIUS = WORLD_WIDTH / (2 * math.pi)
MAX_LAT = 89.9  # the poles are infinitely far away on a Mercator chart
SMOOTH = 2  # drawn this many times larger, then shrunk, so edges are not jagged
SPARE = 0.25  # drawn this much wider on each side, so dragging the map rarely draws it again

# Metres of water, and the colour there. Dark enough for contacts to stand out.
DEPTHS = (0, 30, 60, 100, 150, 200, 500, 1000, 2000, 4000)
DEPTH_COLOURS = (
    (32, 70, 100), (27, 62, 92), (23, 54, 84), (19, 47, 76), (16, 41, 70),
    (14, 35, 64), (11, 27, 56), (9, 22, 51), (8, 18, 46), (8, 18, 46),
)


def chart_y(world_y):
    """World y (flat latitude) to chart y (Mercator)."""
    lat = max(-MAX_LAT, min(MAX_LAT, 90.0 - world_y * 180.0 / WORLD_HEIGHT))
    return WORLD_HEIGHT / 2 - RADIUS * math.asinh(math.tan(math.radians(lat)))


def world_y(chart_y_value):
    """The exact reverse of chart_y()."""
    lat = math.degrees(math.atan(math.sinh((WORLD_HEIGHT / 2 - chart_y_value) / RADIUS)))
    return (90.0 - lat) * WORLD_HEIGHT / 180.0


def to_chart(points):
    """An array of world positions to chart positions."""
    points = np.asarray(points, dtype=float)
    lat = np.clip(90.0 - points[:, 1] * 180.0 / WORLD_HEIGHT, -MAX_LAT, MAX_LAT)
    return np.column_stack((points[:, 0], WORLD_HEIGHT / 2 - RADIUS * np.arcsinh(np.tan(np.radians(lat)))))


def lonlat_to_chart(points):
    """An array of (longitude, latitude) to chart positions."""
    points = np.asarray(points, dtype=float)
    return to_chart(np.column_stack(((points[:, 0] + 180.0) * WORLD_WIDTH / 360.0, (90.0 - points[:, 1]) * WORLD_HEIGHT / 180.0)))


def clip_ring(ring, low, high):
    """The part of a closed outline inside a box."""
    for axis in (0, 1):
        for limit, sign in ((low[axis], 1.0), (high[axis], -1.0)):
            if len(ring) < 3:
                return ring[:0]
            room = sign * (ring[:, axis] - limit)
            inside = room >= 0
            if inside.all():
                continue
            following = np.roll(ring, -1, axis=0)
            crossing = np.nonzero(inside != np.roll(inside, -1))[0]
            share = room[crossing] / (room[crossing] - np.roll(room, -1)[crossing])
            joins = ring[crossing] + share[:, None] * (following[crossing] - ring[crossing])
            kept = np.nonzero(inside)[0]
            order = np.argsort(np.concatenate((kept * 2, crossing * 2 + 1)), kind="stable")
            ring = np.concatenate((ring[kept], joins))[order]
    return ring


def fill_ring(surface, colour, ring):
    """Fill an outline. Long ones are cut into bands: pygame looks at every point again for each row."""
    top, bottom = ring[:, 1].min(), ring[:, 1].max()
    if len(ring) > 150 and bottom - top > 24:
        middle = float(round((top + bottom) / 2))
        left, right = ring[:, 0].min() - 1, ring[:, 0].max() + 1
        for low, high in ((top - 1, middle), (middle, bottom + 1)):
            part = clip_ring(ring, (left, low), (right, high))
            if len(part) > 2:
                fill_ring(surface, colour, part)
    else:
        pygame.draw.polygon(surface, colour, ring)


class Land:
    """Land outlines, with less detail when zoomed out. (use up to this zoom, smallest detail)"""

    LEVELS = ((0.35, 1.4), (0.7, 0.7), (1.5, 0.33), (5.0, 0.1), (16.0, 0.03), (float("inf"), 0.0))

    def __init__(self, path):
        with np.load(path) as data:
            points, starts = np.cumsum(data["steps"], axis=0) / 5000.0, data["starts"].astype(int)
        self.points, self.starts = lonlat_to_chart(points), starts
        x, y = self.points[:, 0], self.points[:, 1]
        twice = np.append(x[:-1] * y[1:] - x[1:] * y[:-1], 0.0)
        twice[starts[1:] - 1] = 0.0  # no line from one outline to the next
        self.areas = np.add.reduceat(twice, starts[:-1])
        self.land_sign = np.sign(self.areas[np.argmax(np.abs(self.areas))])
        self.levels = {}
        for limit, _ in self.LEVELS:
            self.level(limit)  # now, not in the middle of a zoom

    def level(self, zoom):
        limit, detail = next(level for level in self.LEVELS if zoom <= level[0])
        if limit not in self.levels:
            low = np.minimum.reduceat(self.points, self.starts[:-1])
            high = np.maximum.reduceat(self.points, self.starts[:-1])
            keep = np.ones(len(self.points), dtype=bool)
            if detail > 0:
                cells = np.floor(self.points / detail)
                keep[1:] = np.any(cells[1:] != cells[:-1], axis=1)
                keep[self.starts[:-1]] = True
            rings = []
            for index in np.argsort(-np.abs(self.areas)):  # a lake after the land round it
                if max(high[index] - low[index]) < 2 * detail:
                    continue  # smaller than a pixel at this zoom
                part = slice(self.starts[index], self.starts[index + 1])
                ring = self.points[part][keep[part]]
                if len(ring) > 2:
                    rings.append((index, ring))
            order = [index for index, _ in rings]
            self.levels[limit] = [ring for _, ring in rings], low[order], high[order], np.sign(self.areas[order]) == self.land_sign
        return self.levels[limit]


class Seabed:
    """Shaded depth, on a grid with the same spacing both ways on the chart."""

    def __init__(self, heights, south, west, step, sea):
        self.sea = sea
        rows, columns = heights.shape
        self.cell = step * WORLD_WIDTH / 360.0
        corners = lonlat_to_chart([(west, south + (rows - 1) * step), (west, south)])
        self.left, self.top = corners[0]
        count = int((corners[1][1] - self.top) / self.cell) + 1
        lat = np.degrees(np.arctan(np.sinh((WORLD_HEIGHT / 2 - (self.top + np.arange(count) * self.cell)) / RADIUS)))
        row = np.clip((lat - south) / step, 0, rows - 1.001)
        first = row.astype(int)
        share = (row - first)[:, None].astype(np.float32)
        grid = heights[first] * (1 - share) + heights[first + 1] * share
        # Fade into plain sea at the edges of the area we know.
        down, across = np.arange(count), np.arange(columns)
        edge = np.minimum(np.minimum(down, down[::-1])[:, None], np.minimum(across, across[::-1])[None, :]) / 120.0
        strength = np.clip(edge, 0, 1).astype(np.float32)
        picture = np.empty((columns, count, 3), np.uint8)
        for channel in range(3):
            colour = np.interp(-grid, DEPTHS, [c[channel] for c in DEPTH_COLOURS])
            picture[:, :, channel] = (sea[channel] + (colour - sea[channel]) * strength).T
        self.surface = pygame.surfarray.make_surface(picture)

    def draw(self, target, corner, scale):
        """corner: chart position at the target's top left. scale: target pixels for each chart pixel."""
        cell = self.cell * scale
        origin = ((self.left - corner[0]) * scale, (self.top - corner[1]) * scale)
        spans = []
        for start, length, count in zip(origin, target.get_size(), self.surface.get_size()):
            first = max(0, int(math.floor(-start / cell)))
            last = min(count - 1, int(math.ceil((length - start) / cell)))
            if last <= first:
                return
            spans.append((first, last - first + 1, start + first * cell, (last - first) * cell))
        (x, wide, left, width), (y, tall, top, height) = spans
        size = (max(1, round(width)), max(1, round(height)))
        picture = pygame.transform.smoothscale(self.surface.subsurface((x, y, wide, tall)), size)
        picture.fill(self.sea, special_flags=pygame.BLEND_RGB_MAX)  # scaling rounds down; never darker than plain sea
        target.blit(picture, (round(left), round(top)))


class Chart:
    """Draws the picture in the background, so zooming never holds up the game.

    The picture is a bit larger than the map and slides while the map is dragged. After a zoom the
    old one is stretched until the new one is ready.
    """

    def __init__(self, coast_path, sea, land, coast, depth_line, depth_line_shaded, heights=None, depth_lines=()):
        self.sea, self.land_colour, self.coast_colour = sea, land, coast
        self.depth_line_colours = (depth_line, depth_line_shaded)
        self.depth_lines = depth_lines  # (points, low, high) in chart positions
        self.ready = None  # (key, centre, spare, picture): replaced all at once by the background thread
        self.job = None
        self.rested = 0.0
        self.failed = None  # the key of a picture that could not be drawn
        try:
            self.land = Land(coast_path)
        except (OSError, KeyError, ValueError) as exc:
            print(f"Coast not loaded: {exc}")
            self.land = None
        self.seabed = None
        if heights is not None:
            self.seabed = Seabed(heights["z"], heights["south"], heights["west"], heights["step"], sea)

    def draw(self, surface, centre, zoom, shaded, lines):
        """centre: the chart position in the middle of the surface. True once nothing better is on its way."""
        size = surface.get_size()
        centre = (float(centre[0]), float(centre[1]))
        key = (size, float(zoom), bool(shaded and self.seabed is not None), bool(lines))
        if self.ready is None:
            self.make(key, centre, (0, 0))
        finished = False
        if self.job is None or not self.job.is_alive():
            spare = self.wanted(key, centre)
            finished = spare is None or self.failed == key
            if not finished:
                self.job = threading.Thread(target=self.make, args=(key, centre, spare), daemon=True)
                self.job.start()
        if self.ready is None:
            surface.fill(self.sea)
            return finished
        old_key, old_centre, spare, picture = self.ready
        left, top = (centre[axis] - old_centre[axis] for axis in (0, 1))
        if old_key[:2] == key[:2]:
            left, top = round(left * zoom) + spare[0], round(top * zoom) + spare[1]
            if left < 0 or top < 0 or left > 2 * spare[0] or top > 2 * spare[1]:
                surface.fill(self.sea)
            surface.blit(picture, (-left, -top))
            return finished
        # The part of the old picture that is on the map now, stretched to fit.
        surface.fill(self.sea)
        shrink = old_key[1] / zoom
        width, height = picture.get_size()
        part = pygame.Rect(0, 0, max(1, round(size[0] * shrink)), max(1, round(size[1] * shrink)))
        part.center = (round(width / 2 + left * old_key[1]), round(height / 2 + top * old_key[1]))
        seen = part.clip(picture.get_rect())
        if seen.width and seen.height:
            fit = (max(1, round(seen.width / shrink)), max(1, round(seen.height / shrink)))
            surface.blit(pygame.transform.scale(picture.subsurface(seen), fit), (round((seen.x - part.x) / shrink), round((seen.y - part.y) / shrink)))
        return finished

    def wanted(self, key, centre):
        """The spare border for the next picture, or None if this one will do."""
        old_key, old_centre, spare, _ = self.ready or (None, None, None, None)
        if old_key != key:
            return 0, 0  # only what is on the map, which is quicker
        size, zoom = key[:2]
        # Draw the next one halfway to the edge, before the edge can be seen.
        if any(abs(centre[axis] - old_centre[axis]) * zoom > spare[axis] / 2 for axis in (0, 1)) or spare == (0, 0):
            return tuple(int(length * SPARE) for length in size)
        return None

    def make(self, key, centre, spare):
        size, zoom, shaded, lines = key
        try:
            picture = self.render((size[0] + 2 * spare[0], size[1] + 2 * spare[1]), centre, zoom, shaded, lines)
            self.ready, self.failed = (key, centre, spare, picture), None
        except (pygame.error, ValueError, MemoryError) as exc:
            print(f"Map not drawn: {exc}")
            self.failed = key

    def rest(self):
        """In the background, let the game go first every few milliseconds."""
        if threading.current_thread() is self.job and time.perf_counter() - self.rested > 0.004:
            time.sleep(0.002)
            self.rested = time.perf_counter()

    def render(self, size, centre, zoom, shaded, lines):
        big = pygame.Surface((size[0] * SMOOTH, size[1] * SMOOTH), 0, 32)
        big.fill(self.sea)
        scale = zoom * SMOOTH
        half = np.array(size, dtype=float) / 2 / zoom
        # Half a pixel in, so a line sits in the middle of the pixel a symbol would use.
        corner = np.array(centre) - half - 0.5 / zoom
        margin = 8 / zoom
        low, high = corner - margin, corner + 2 * half + 2 * margin
        if shaded:
            self.rest()
            self.seabed.draw(big, corner, scale)
            self.rest()
        if lines:
            colour = self.depth_line_colours[bool(shaded)]
            for points, first, last in self.depth_lines:
                if np.any(last < low) or np.any(first > high) or max(last - first) * zoom < 4:
                    continue
                pygame.draw.lines(big, colour, False, (points - corner) * scale, SMOOTH)
        if self.land is not None:
            rings, first, last, solid = self.land.level(zoom)
            whole = np.all((first >= low) & (last <= high), axis=1)
            for index in np.nonzero(np.all((last >= low) & (first <= high), axis=1))[0].tolist():
                ring = rings[index] if whole[index] else clip_ring(rings[index], low, high)
                self.rest()
                if len(ring) < 3:
                    continue
                ring = (ring - corner) * scale
                fill_ring(big, self.land_colour if solid[index] else self.sea, ring)
                pygame.draw.lines(big, self.coast_colour, True, ring, SMOOTH)
        return pygame.transform.smoothscale(big, size)
