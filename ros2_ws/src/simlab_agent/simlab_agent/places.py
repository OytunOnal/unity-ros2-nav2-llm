"""
Named places the robot can be sent to, built from the furniture list and the saved map.

The LLM only ever chooses one of these names; coordinates come from here, never from the model.
A place is a pose in the map frame where the robot can stand: in front of a piece of furniture,
facing it, or in the open middle of a room.
"""
from dataclasses import asdict, dataclass
import json
import math
import os
from typing import Optional

import numpy as np
import yaml

# Furniture names in the Unity scene -> place id and how people talk about it.
FURNITURE_PLACES = {
    'Fridge': ('fridge', 'the fridge (refrigerator)'),
    'Stove': ('stove', 'the stove / cooker / oven'),
    'Sink': ('sink', 'the kitchen sink'),
    'Dining table': ('dining_table', 'the dining table with chairs, in the kitchen'),
    'TV stand': ('tv', 'the television on its stand'),   # the stand sticks out past the TV
    'Sofa': ('sofa', 'the sofa / couch, facing the TV'),
    'Armchair': ('armchair', 'the armchair'),
    'Coffee table': ('coffee_table', 'the coffee table between the sofa and the TV'),
    'Bookcase': ('bookcase', 'the bookcase / bookshelf'),
    'Bed': ('bed', 'the bed'),
    'Nightstand': ('nightstand', 'the nightstand / bedside table'),
    'Wardrobe': ('wardrobe', 'the wardrobe / closet'),
    'Front door': ('front_door', 'the front door / entrance'),
    'Coat rack': ('coat_rack', 'the coat rack'),
    'Hallway bench': ('hallway_bench', 'the bench in the hallway'),
}

ROOM_DESCRIPTIONS = {
    'kitchen': 'the kitchen (fridge, stove, sink, dining table)',
    'living room': 'the living room / lounge (sofa, TV, armchair, coffee table, bookcase)',
    'bedroom': 'the bedroom (bed, nightstand, wardrobe)',
    'hallway': 'the hallway / entrance (front door, coat rack, bench); the robot starts here',
}


@dataclass
class Place:
    id: str  # noqa: A003  (the field name in places.yaml)
    description: str
    room: str
    x: float
    y: float
    yaw: float


@dataclass
class PlaceRules:
    """Where a goal may go. Nav2 plans for the robot as a 0.22 m circle."""

    standoff: float = 0.40          # m from the furniture's edge to the goal
    min_clearance: float = 0.30     # m from the goal to any obstacle
    path_clearance: float = 0.25    # m half-width of the narrowest corridor on the way there
    start: tuple = (0.0, 0.0)       # where the robot starts, in the map frame


class OccupancyMap:
    """A saved nav2 map (yaml + pgm) with a clearance (distance to nearest obstacle) lookup."""

    def __init__(self, yaml_path: str):
        with open(yaml_path, encoding='utf-8') as f:
            meta = yaml.safe_load(f)
        image = os.path.join(os.path.dirname(yaml_path), meta['image'])
        pixels = read_pgm(image)
        self.resolution = float(meta['resolution'])
        self.origin = (float(meta['origin'][0]), float(meta['origin'][1]))
        # Image row 0 is the top (largest y); flip so row index grows with y.
        pixels = np.flipud(pixels)
        # map_saver's trinary images: 254 free, 0 occupied, 205 unknown.
        self.free = pixels > 250
        self.occupied = pixels < 50
        self.clearance = distance_to(self.occupied) * self.resolution
        self.reachable: Optional[np.ndarray] = None    # set by restrict_to_reachable()

    def cell(self, x: float, y: float):
        c = int((x - self.origin[0]) / self.resolution)
        r = int((y - self.origin[1]) / self.resolution)
        if 0 <= r < self.free.shape[0] and 0 <= c < self.free.shape[1]:
            return r, c
        return None

    def can_stand(self, x: float, y: float, min_clearance: float) -> bool:
        cell = self.cell(x, y)
        if cell is None or not self.free[cell] or self.clearance[cell] < min_clearance:
            return False
        return self.reachable is None or bool(self.reachable[cell])

    def restrict_to_reachable(self, start: tuple, path_clearance: float) -> int:
        """
        Only accept cells the robot can drive to from `start`.

        The route may not pass closer than `path_clearance` to an obstacle, so every corridor on
        it is at least twice that wide. Returns how many cells are reachable.
        """
        ok = self.free & (self.clearance >= path_clearance)
        first = self.cell(*start)
        reach = np.zeros_like(ok)
        if first is None or not ok[first]:
            self.reachable = reach
            return 0
        reach[first] = True
        stack = [first]
        rows, cols = ok.shape
        while stack:
            r, c = stack.pop()
            for n in ((r + 1, c), (r - 1, c), (r, c + 1), (r, c - 1)):
                if 0 <= n[0] < rows and 0 <= n[1] < cols and ok[n] and not reach[n]:
                    reach[n] = True
                    stack.append(n)
        self.reachable = reach
        return int(reach.sum())


def read_pgm(path: str) -> np.ndarray:
    data = open(path, 'rb').read()
    parts = data.split(maxsplit=4)
    width, height = int(parts[1]), int(parts[2])
    return np.frombuffer(parts[4], dtype=np.uint8)[:width * height].reshape(height, width)


def distance_to(mask: np.ndarray) -> np.ndarray:
    """Distance in cells from each cell to the nearest True cell (simple two-pass chamfer)."""
    inf = 1e9
    d = np.where(mask, 0.0, inf)
    rows, cols = d.shape
    diag = math.sqrt(2.0)
    for r in range(rows):
        for c in range(cols):
            if r > 0:
                d[r, c] = min(d[r, c], d[r - 1, c] + 1)
                if c > 0:
                    d[r, c] = min(d[r, c], d[r - 1, c - 1] + diag)
                if c < cols - 1:
                    d[r, c] = min(d[r, c], d[r - 1, c + 1] + diag)
            if c > 0:
                d[r, c] = min(d[r, c], d[r, c - 1] + 1)
    for r in range(rows - 1, -1, -1):
        for c in range(cols - 1, -1, -1):
            if r < rows - 1:
                d[r, c] = min(d[r, c], d[r + 1, c] + 1)
                if c > 0:
                    d[r, c] = min(d[r, c], d[r + 1, c - 1] + diag)
                if c < cols - 1:
                    d[r, c] = min(d[r, c], d[r + 1, c + 1] + diag)
            if c < cols - 1:
                d[r, c] = min(d[r, c], d[r, c + 1] + 1)
    return d


def approach_pose(item: dict, grid: OccupancyMap, rules: PlaceRules):
    """
    Find where to stand to "be at" a piece of furniture.

    Uses the side the furniture faces if the robot can stand there, `rules.standoff` from the
    footprint edge, sliding along that side if the middle is blocked. Otherwise it takes the most
    open of the other three sides: a spot squeezed between furniture let the robot arrive but not
    turn around to leave (the Waffle's corners swing 0.26 m from its axis). The robot faces the
    furniture. Returns (x, y, yaw) or None.
    """
    (x0, y0), (x1, y1) = item['min'], item['max']
    cx, cy = (x0 + x1) / 2, (y0 + y1) / 2
    hx, hy = (x1 - x0) / 2, (y1 - y0) / 2
    front = item['front_yaw']
    sides = sorted([0.0, math.pi / 2, math.pi, -math.pi / 2],
                   key=lambda a: abs(math.atan2(math.sin(a - front), math.cos(a - front))))
    best = None                                                       # (clearance, pose)
    for i, side in enumerate(sides):
        nx, ny = round(math.cos(side)), round(math.sin(side))      # outward normal, axis aligned
        half_along = hy if nx else hx
        for offset in sorted(np.arange(-half_along, half_along + 1e-6, 0.1), key=abs):
            px = cx + nx * (hx + rules.standoff) + (0 if nx else offset)
            py = cy + ny * (hy + rules.standoff) + (offset if nx else 0)
            if grid.can_stand(px, py, rules.min_clearance):
                pose = (px, py, math.atan2(-ny, -nx))                # face the furniture
                if i == 0:
                    return pose                                       # the front is free: use it
                clearance = float(grid.clearance[grid.cell(px, py)])
                if best is None or clearance > best[0]:
                    best = (clearance, pose)
                break                                                 # first spot on this side
    return best[1] if best else None


def room_pose(items: list, grid: OccupancyMap, rules: PlaceRules):
    """Return the most open free point in the area around a room's furniture `items`."""
    if not items:
        return None
    x0 = min(f['min'][0] for f in items) - 0.5
    y0 = min(f['min'][1] for f in items) - 0.5
    x1 = max(f['max'][0] for f in items) + 0.5
    y1 = max(f['max'][1] for f in items) + 0.5
    best, best_clear = None, rules.min_clearance
    for x in np.arange(x0, x1, grid.resolution * 2):
        for y in np.arange(y0, y1, grid.resolution * 2):
            cell = grid.cell(x, y)
            if grid.can_stand(x, y, rules.min_clearance) and grid.clearance[cell] > best_clear:
                best, best_clear = (float(x), float(y), 0.0), grid.clearance[cell]
    return best


def readable_name(name: str) -> str:
    """Turn a scene name into words: 'Living room plant 2' -> 'a potted plant'."""
    words = [w for w in name.split() if not w.isdigit()]
    text = ' '.join(words).lower()
    if 'plant' in text:
        return 'a potted plant'
    if 'lamp' in text:
        return 'the floor lamp'
    if text.startswith('dining chair'):
        return 'a dining chair'
    return 'the ' + text.replace('tv', 'TV')


def neighbors(item: dict, furniture: list, within: float = 0.5) -> list:
    """
    Name the furniture standing within `within` meters of `item`, in the same room.

    Lets the model resolve "the seat next to the floor lamp". Pieces that sit on or inside
    `item` (the TV on its stand) are left out; so is `item` itself.
    """
    (ax0, ay0), (ax1, ay1) = item['min'], item['max']
    names = []
    for other in furniture:
        if other is item or other['room'] != item['room']:
            continue
        (bx0, by0), (bx1, by1) = other['min'], other['max']
        bcx, bcy = (bx0 + bx1) / 2, (by0 + by1) / 2
        acx, acy = (ax0 + ax1) / 2, (ay0 + ay1) / 2
        if (ax0 <= bcx <= ax1 and ay0 <= bcy <= ay1) or (bx0 <= acx <= bx1 and by0 <= acy <= by1):
            continue                                                  # one stands on the other
        gap = math.hypot(max(0.0, bx0 - ax1, ax0 - bx1), max(0.0, by0 - ay1, ay0 - by1))
        name = readable_name(other['name'])
        if gap <= within and name not in names:
            names.append(name)
    return names


def join_names(names: list) -> str:
    return names[0] if len(names) == 1 else ', '.join(names[:-1]) + ' and ' + names[-1]


def build_places(furniture_json: str, map_yaml: str, rules: PlaceRules = PlaceRules()) -> tuple:
    """
    Return (places, missing).

    Every place keeps `rules.min_clearance` from obstacles and is reachable from `rules.start`
    along corridors at least 2 * `rules.path_clearance` wide, so the robot can get there; the
    check also keeps goals out of pockets it cannot drive into.
    Each furniture place's description names what stands next to it (see `neighbors`).
    """
    with open(furniture_json, encoding='utf-8') as f:
        furniture = json.load(f)['furniture']
    grid = OccupancyMap(map_yaml)
    grid.restrict_to_reachable(rules.start, rules.path_clearance)
    places, missing = [], []
    for item in furniture:
        if item['name'] not in FURNITURE_PLACES:
            continue
        pid, desc = FURNITURE_PLACES[item['name']]
        pose = approach_pose(item, grid, rules)
        if pose is None:
            missing.append(pid)
            continue
        near = neighbors(item, furniture)
        if near:
            desc = f'{desc}; next to {join_names(near)}'
        places.append(Place(pid, desc, item['room'], *[round(float(v), 3) for v in pose]))
    for room, desc in ROOM_DESCRIPTIONS.items():
        pose = room_pose([f for f in furniture if f['room'] == room], grid, rules)
        if pose is None:
            missing.append(room)
            continue
        place_id = room.replace(' ', '_')
        places.append(Place(place_id, desc, room, *[round(float(v), 3) for v in pose]))
    return places, missing


def save_places(places: list, path: str) -> None:
    with open(path, 'w', encoding='utf-8') as f:
        yaml.safe_dump({'frame': 'map', 'places': [asdict(p) for p in places]}, f, sort_keys=False)


def load_places(path: str) -> list:
    with open(path, encoding='utf-8') as f:
        return [Place(**p) for p in yaml.safe_load(f)['places']]


def find_place(places: list, place_id: str) -> Optional[Place]:
    return next((p for p in places if p.id == place_id), None)


def main():
    import argparse
    parser = argparse.ArgumentParser(
        description='Build places.yaml from furniture.json and a map.')
    parser.add_argument('furniture_json')
    parser.add_argument('map_yaml')
    parser.add_argument('output_yaml')
    args = parser.parse_args()
    places, missing = build_places(args.furniture_json, args.map_yaml)
    save_places(places, args.output_yaml)
    for p in places:
        print(f'{p.id:15s} {p.room:12s} x={p.x:6.2f} y={p.y:6.2f} '
              f'yaw={math.degrees(p.yaw):6.0f}')
    if missing:
        print('No free spot found for:', ', '.join(missing))


if __name__ == '__main__':
    main()
