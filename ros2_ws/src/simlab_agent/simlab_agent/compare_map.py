"""
Measure how far a SLAM map is from the true apartment, room by room.

    ros2 run simlab_agent compare_map <slam_map.yaml> <true_map.yaml>

The true map comes from Unity (SimLab > Export True Map): the scene's colliders at the lidar's
height, 1 cm cells. For every occupied cell of the SLAM map, the nearest truly occupied point is
found and the rigid shift and rotation that best line them up are fitted (a few rounds of ICP), for
the whole map and for each room. A perfect map gives 0 cm and 0 degrees everywhere; a map built
with drifting odometry shows a different shift in each room.
"""
import math
import os
import sys

import numpy as np
from simlab_agent.places import read_pgm
import yaml

# The apartment's rooms in the map frame (x0, x1, y0, y1), m: the walls ApartmentBuilder puts at
# x = 1.4 (kitchen | living room side) and y = 1.5 (hallway | bedroom side).
ROOMS = {
    'hallway': (-1.5, 1.4, -1.5, 1.5),
    'bedroom': (1.4, 4.5, -1.5, 1.5),
    'kitchen': (-1.5, 1.4, 1.5, 6.5),
    'living room': (1.4, 4.5, 1.5, 6.5),
}
ICP_ROUNDS = 15
MAX_PAIR_M = 0.15       # SLAM cells farther than this from any true wall are left out of the fit


class GridMap:
    """A map's occupied cells, with where each cell is in the map frame."""

    def __init__(self, yaml_path: str, cell_point: float):
        """`cell_point`: 0 to place a cell at its lower-left corner, 0.5 at its centre."""
        with open(yaml_path, encoding='utf-8') as f:
            meta = yaml.safe_load(f)
        image = read_pgm(os.path.join(os.path.dirname(yaml_path), meta['image']))
        self.occupied = image < 50
        self.res = float(meta['resolution'])
        self.origin = (float(meta['origin'][0]), float(meta['origin'][1]))
        self.height = image.shape[0]
        self.cell_point = cell_point

    def occupied_points(self) -> np.ndarray:
        rows, cols = np.nonzero(self.occupied)
        x = self.origin[0] + (cols + self.cell_point) * self.res
        y = self.origin[1] + (self.height - 1 - rows + self.cell_point) * self.res   # row 0 = top
        return np.column_stack([x, y])


class TrueWalls:
    """The true map, answering 'which truly occupied point is nearest to here?'."""

    def __init__(self, grid: GridMap):
        self.grid = grid
        self.near = nearest_occupied(grid.occupied, int(0.2 / grid.res))

    def nearest(self, points: np.ndarray) -> np.ndarray:
        g = self.grid
        cols = np.clip(((points[:, 0] - g.origin[0]) / g.res).astype(int), 0,
                       g.occupied.shape[1] - 1)
        rows = np.clip(g.height - 1 - ((points[:, 1] - g.origin[1]) / g.res).astype(int), 0,
                       g.occupied.shape[0] - 1)
        found = self.near[rows, cols]
        out = points + 1.0                                    # nothing near: far away
        ok = found[:, 0] >= 0
        out[ok, 0] = g.origin[0] + (found[ok, 1] + g.cell_point) * g.res
        out[ok, 1] = g.origin[1] + (g.height - 1 - found[ok, 0] + g.cell_point) * g.res
        return out


def nearest_occupied(occupied: np.ndarray, max_steps: int) -> np.ndarray:
    """For every cell, the (row, col) of a nearby occupied cell, grown outward (BFS), or -1."""
    near = np.full(occupied.shape + (2,), -1, dtype=np.int32)
    rows, cols = np.nonzero(occupied)
    near[rows, cols, 0], near[rows, cols, 1] = rows, cols
    for _ in range(max_steps):
        unset = near[:, :, 0] < 0
        if not unset.any():
            break
        for step in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            source = np.roll(near, step, axis=(0, 1))
            take = unset & (source[:, :, 0] >= 0)
            near[take] = source[take]
            unset &= ~take
    return near


def fit_rigid(a: np.ndarray, b: np.ndarray):
    """Least-squares rotation and translation taking points a onto points b."""
    ca, cb = a.mean(0), b.mean(0)
    u, _, vt = np.linalg.svd((a - ca).T @ (b - cb))
    r = (u @ vt).T
    if np.linalg.det(r) < 0:
        vt[-1] *= -1
        r = (u @ vt).T
    return r, cb - r @ ca


def icp(points: np.ndarray, walls: TrueWalls):
    """Fit `points` onto the true walls; return rotation, translation and leftover distances."""
    r_total, t_total, p = np.eye(2), np.zeros(2), points.copy()
    for _ in range(ICP_ROUNDS):
        q = walls.nearest(p)
        keep = np.linalg.norm(q - p, axis=1) < MAX_PAIR_M
        if keep.sum() < 20:
            break
        r, t = fit_rigid(p[keep], q[keep])
        p = p @ r.T + t
        r_total, t_total = r @ r_total, r @ t_total + t
    return r_total, t_total, np.linalg.norm(walls.nearest(p) - p, axis=1)


def in_box(points: np.ndarray, box) -> np.ndarray:
    x0, x1, y0, y1 = box
    return points[(points[:, 0] >= x0) & (points[:, 0] < x1)
                  & (points[:, 1] >= y0) & (points[:, 1] < y1)]


def report_line(name: str, points: np.ndarray, walls: TrueWalls) -> str:
    r, t, leftover = icp(points, walls)
    middle = points.mean(0)
    shift = (r @ middle + t) - middle               # what a robot in this region would feel
    rotation = math.degrees(math.atan2(r[1, 0], r[0, 0]))
    return (f'{name:12s} {len(points):6d}  {shift[0] * 100:+7.1f}cm {shift[1] * 100:+7.1f}cm '
            f'{rotation:+8.2f}°  {np.median(leftover) * 100:9.1f} / '
            f'{np.percentile(leftover, 90) * 100:4.1f} cm')


def main(argv=None):
    argv = argv if argv is not None else sys.argv[1:]
    if len(argv) != 2:
        sys.exit('usage: compare_map <slam_map.yaml> <true_map.yaml>')
    # A SLAM cell sits at its corner: with cell centres every room of a slam_toolbox map came out
    # shifted by the same half cell. The true map was sampled at each cell's centre.
    slam = GridMap(argv[0], cell_point=0.0)
    walls = TrueWalls(GridMap(argv[1], cell_point=0.5))
    points = slam.occupied_points()
    print(f'SLAM map: {len(points)} occupied cells at {slam.res * 100:.1f} cm; '
          f'truth at {walls.grid.res * 100:.0f} cm')
    print(f'{"region":12s} {"cells":>6s}  {"shift x":>8s} {"shift y":>8s} {"rotation":>9s}  '
          f'{"left over, median / 90%":>24s}')
    print(report_line('whole map', points, walls))
    for name, box in ROOMS.items():
        print(report_line(name, in_box(points, box), walls))
    print('Shift = how far the SLAM map must move to sit on the true walls there.')


if __name__ == '__main__':
    main()
