"""
Frontier detection on an occupancy grid. Pure numpy, no ROS, so it can be unit tested.

A frontier cell is a known-free cell next to an unknown cell: the edge of what the robot has
seen. Neighbouring frontier cells are grouped into frontiers; each one is a candidate place to
explore.

Grid convention (nav_msgs/OccupancyGrid): -1 unknown, 0..100 occupancy probability.
Row = y, column = x.
"""
from collections import deque
from dataclasses import dataclass
import math
from typing import Optional

import numpy as np

UNKNOWN = -1


@dataclass
class Frontier:
    cells: np.ndarray            # (N, 2) array of (row, col)
    centroid: tuple              # (row, col), float

    @property
    def size(self) -> int:
        return len(self.cells)


def fill_ray_gaps(grid: np.ndarray, free_threshold: int = 25, passes: int = 2,
                  min_free_neighbours: int = 4) -> np.ndarray:
    """
    Mark unknown cells that sit between free cells as free.

    A 2D lidar casts one ray per angle step, so far from the robot the free space it marks is a
    fan of thin spokes with unknown cells in between (at 1 degree steps, about one 5 cm cell
    apart at 3 m).
    Without this, every gap between two rays is a tiny "frontier". Each pass turns an unknown cell
    free when at least `min_free_neighbours` of its 8 neighbours are free; occupied cells are kept.
    """
    out = grid.copy()
    for _ in range(passes):
        free = ((out >= 0) & (out <= free_threshold)).astype(np.int8)
        padded = np.pad(free, 1)
        neighbours = sum(padded[1 + dr:1 + dr + free.shape[0], 1 + dc:1 + dc + free.shape[1]]
                         for dr in (-1, 0, 1) for dc in (-1, 0, 1) if (dr, dc) != (0, 0))
        out[(out == UNKNOWN) & (neighbours >= min_free_neighbours)] = 0
    return out


def frontier_mask(grid: np.ndarray, free_threshold: int = 25,
                  gap_fill_passes: int = 2) -> np.ndarray:
    """Boolean mask of frontier cells: free, next to unknown (after filling ray gaps)."""
    if gap_fill_passes > 0:
        grid = fill_ray_gaps(grid, free_threshold, gap_fill_passes)
    free = (grid >= 0) & (grid <= free_threshold)
    unknown = grid == UNKNOWN
    next_to_unknown = np.zeros_like(unknown)
    next_to_unknown[1:, :] |= unknown[:-1, :]
    next_to_unknown[:-1, :] |= unknown[1:, :]
    next_to_unknown[:, 1:] |= unknown[:, :-1]
    next_to_unknown[:, :-1] |= unknown[:, 1:]
    return free & next_to_unknown


def find_frontiers(grid: np.ndarray, min_size: int = 8, free_threshold: int = 25,
                   gap_fill_passes: int = 2) -> list:
    """Group frontier cells (8-connected) and drop groups smaller than min_size cells (noise)."""
    mask = frontier_mask(grid, free_threshold, gap_fill_passes)
    seen = np.zeros_like(mask)
    frontiers = []
    for start in zip(*np.nonzero(mask)):
        if seen[start]:
            continue
        seen[start] = True
        queue, cells = deque([start]), []
        while queue:
            r, c = queue.popleft()
            cells.append((r, c))
            for dr in (-1, 0, 1):
                for dc in (-1, 0, 1):
                    nr, nc = r + dr, c + dc
                    if (0 <= nr < mask.shape[0] and 0 <= nc < mask.shape[1]
                            and mask[nr, nc] and not seen[nr, nc]):
                        seen[nr, nc] = True
                        queue.append((nr, nc))
        if len(cells) >= min_size:
            arr = np.array(cells)
            frontiers.append(Frontier(arr, tuple(arr.mean(axis=0))))
    return frontiers


def split_frontiers(frontiers: list, segment_cells: int, min_size: int = 1) -> list:
    """
    Cut large frontiers into pieces about `segment_cells` cells across.

    One scan from the middle of a room leaves a frontier ring all around the robot; its centroid is
    the robot itself, which is useless as a goal. Splitting by a coarse grid turns the ring into
    one candidate per direction, each with its own centroid.
    """
    out = []
    for f in frontiers:
        buckets: dict = {}
        for r, c in f.cells:
            buckets.setdefault((r // segment_cells, c // segment_cells), []).append((r, c))
        for cells in buckets.values():
            if len(cells) >= min_size:
                arr = np.array(cells)
                out.append(Frontier(arr, tuple(arr.mean(axis=0))))
    return out


def goal_cell(frontier: Frontier, cost: Optional[np.ndarray] = None, cost_threshold: int = 50):
    """
    Pick the frontier cell closest to its centroid that the robot can stand on.

    `cost` is an optional costmap aligned with the grid (0..100, -1 unknown). Cells at or above
    cost_threshold (inflated around obstacles) are skipped. Returns (row, col) or None.
    """
    cells = frontier.cells
    if cost is not None:
        values = cost[cells[:, 0], cells[:, 1]]
        cells = cells[(values >= 0) & (values < cost_threshold)]
        if len(cells) == 0:
            return None
    d = np.hypot(cells[:, 0] - frontier.centroid[0], cells[:, 1] - frontier.centroid[1])
    r, c = cells[int(np.argmin(d))]
    return int(r), int(c)


def approach_cell(grid: np.ndarray, frontier: Frontier, cost: Optional[np.ndarray],
                  radius_cells: int, cost_threshold: int = 50, free_threshold: int = 25):
    """
    Pick a free cell near a frontier where the robot can stand, when the frontier itself cannot.

    Frontiers next to furniture lie inside the inflated costmap, but the robot does not have to
    stand on a frontier to map it: the lidar reaches several meters. Searches known-free cells
    within `radius_cells` of the frontier centroid whose cost is below `cost_threshold` and
    returns the one closest to the centroid as (row, col), or None.
    """
    cr, cc = frontier.centroid
    r0, r1 = max(int(cr) - radius_cells, 0), min(int(cr) + radius_cells + 1, grid.shape[0])
    c0, c1 = max(int(cc) - radius_cells, 0), min(int(cc) + radius_cells + 1, grid.shape[1])
    window = grid[r0:r1, c0:c1]
    ok = (window >= 0) & (window <= free_threshold)
    if cost is not None:
        cw = cost[r0:r1, c0:c1]
        ok &= (cw >= 0) & (cw < cost_threshold)
    rows, cols = np.nonzero(ok)
    if len(rows) == 0:
        return None
    rows, cols = rows + r0, cols + c0
    d = np.hypot(rows - cr, cols - cc)
    inside = d <= radius_cells
    if not inside.any():
        return None
    i = int(np.argmin(np.where(inside, d, np.inf)))
    return int(rows[i]), int(cols[i])


def score(frontier_size: int, distance: float,
          size_weight: float, distance_weight: float) -> float:
    """Bigger frontiers promise more new map; farther ones cost more driving."""
    return size_weight * frontier_size - distance_weight * distance


def near_any(point, others, radius: float) -> bool:
    return any(math.hypot(point[0] - o[0], point[1] - o[1]) < radius for o in others)
