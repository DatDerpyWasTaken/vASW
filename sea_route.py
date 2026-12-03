"""Finds a way round land for vASW submarines."""
import heapq
import math

import pygame

GRID_MAX = 360


class _Grid:
    def __init__(self, start, goal, polygons, spread):
        lon_shift = lambda lon: (lon - start[1] + 540) % 360 - 180  # relative, so the date line is no problem
        self.origin_lon = start[1]
        goal_x = lon_shift(goal[1])
        margin = spread * max(2.0, 0.35 * max(abs(goal_x), abs(goal[0] - start[0])))
        self.west, self.east = min(0, goal_x) - 1.6 * margin, max(0, goal_x) + 1.6 * margin
        self.south = max(-85.0, min(start[0], goal[0]) - margin)
        self.north = min(85.0, max(start[0], goal[0]) + margin)
        middle = math.radians((self.south + self.north) / 2)
        squeeze = max(0.15, math.cos(middle))
        size = max((self.east - self.west) * squeeze, self.north - self.south)
        self.step = size / GRID_MAX
        self.step_lon = self.step / squeeze
        self.width = int((self.east - self.west) / self.step_lon) + 1
        self.height = int((self.north - self.south) / self.step) + 1
        surface = pygame.Surface((self.width, self.height), 0, 8)
        for polygon in polygons:
            low_lat, high_lat, low_lon, high_lon = polygon["bounds"]
            if high_lat < self.south or low_lat > self.north:
                continue
            for turn in (-360, 0, 360):
                left = low_lon - self.origin_lon + turn
                right = high_lon - self.origin_lon + turn
                if right < self.west or left > self.east:
                    continue
                points = [
                    (round((lon - self.origin_lon + turn - self.west) / self.step_lon), round((self.north - lat) / self.step))
                    for lat, lon in polygon["points"]
                ]
                pygame.draw.polygon(surface, 1, points)
                pygame.draw.lines(surface, 1, True, points)
        data = pygame.surfarray.array2d(surface)
        self.land = data != 0

    def cell(self, lat, lon):
        x = ((lon - self.origin_lon + 540) % 360 - 180 - self.west) / self.step_lon
        return (max(0, min(self.width - 1, round(x))), max(0, min(self.height - 1, round((self.north - lat) / self.step))))

    def place(self, cell):
        lon = self.origin_lon + self.west + cell[0] * self.step_lon
        return self.north - cell[1] * self.step, (lon + 540) % 360 - 180

    def water_near(self, cell):
        """This cell, or the nearest water within a few cells."""
        best = None
        for dx in range(-12, 13):
            for dy in range(-12, 13):
                x, y = cell[0] + dx, cell[1] + dy
                if 0 <= x < self.width and 0 <= y < self.height and not self.land[x, y]:
                    distance = dx * dx + dy * dy
                    if best is None or distance < best[0]:
                        best = (distance, (x, y))
        return best[1] if best else None

    def clear(self, a, b):
        steps = max(1, 2 * max(abs(a[0] - b[0]), abs(a[1] - b[1])))
        return not any(
            self.land[round(a[0] + (b[0] - a[0]) * i / steps), round(a[1] + (b[1] - a[1]) * i / steps)]
            for i in range(steps + 1)
        )


def find_route(start, goal, polygons):
    """Points from start to goal round the land, or None if there is no way."""
    for spread in (1.0, 3.0, 8.0):  # look further out if the way round is long
        route = _search(_Grid(start, goal, polygons, spread), start, goal)
        if route:
            return route
    return None


def _search(grid, start, goal):
    first, last = grid.water_near(grid.cell(*start)), grid.water_near(grid.cell(*goal))
    if first is None or last is None:
        return None
    cost = {first: 0.0}
    came = {}
    queue = [(0.0, first)]
    done = set()
    while queue:
        _, cell = heapq.heappop(queue)
        if cell in done:
            continue
        if cell == last:
            break
        done.add(cell)
        for dx in (-1, 0, 1):
            for dy in (-1, 0, 1):
                x, y = cell[0] + dx, cell[1] + dy
                if (not dx and not dy) or not (0 <= x < grid.width and 0 <= y < grid.height) or grid.land[x, y]:
                    continue
                if dx and dy and (grid.land[cell[0], y] or grid.land[x, cell[1]]):
                    continue  # don't cut a corner of land
                value = cost[cell] + (1.414 if dx and dy else 1.0)
                if value < cost.get((x, y), 1e18):
                    cost[(x, y)] = value
                    came[(x, y)] = cell
                    heapq.heappush(queue, (value + math.hypot(x - last[0], y - last[1]), (x, y)))
    if last not in cost:
        return None
    path = [last]
    while path[-1] != first:
        path.append(came[path[-1]])
    path.reverse()
    # Keep only the corners.
    corners = [path[0]]
    index = 0
    while index < len(path) - 1:
        reach = len(path) - 1
        while reach > index + 1 and not grid.clear(path[index], path[reach]):
            reach = max(index + 1, reach - max(1, (reach - index) // 8))
        index = reach
        corners.append(path[index])
    route = [grid.place(cell) for cell in corners[1:]]
    if grid.land[grid.cell(*goal)]:
        return route
    return route[:-1] + [tuple(goal)] if route else [tuple(goal)]
