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


def frontier_mask(grid: np.ndarray, free_threshold: int = 25) -> np.ndarray:
    """Boolean mask of frontier cells: free, with an unknown 4-neighbour."""
    free = (grid >= 0) & (grid <= free_threshold)
    unknown = grid == UNKNOWN
    next_to_unknown = np.zeros_like(unknown)
    next_to_unknown[1:, :] |= unknown[:-1, :]
    next_to_unknown[:-1, :] |= unknown[1:, :]
    next_to_unknown[:, 1:] |= unknown[:, :-1]
    next_to_unknown[:, :-1] |= unknown[:, 1:]
    return free & next_to_unknown


def find_frontiers(grid: np.ndarray, min_size: int = 8, free_threshold: int = 25) -> list:
    """Group frontier cells (8-connected) and drop groups smaller than min_size cells (noise)."""
    mask = frontier_mask(grid, free_threshold)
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


def score(frontier_size: int, distance: float,
          size_weight: float, distance_weight: float) -> float:
    """Bigger frontiers promise more new map; farther ones cost more driving."""
    return size_weight * frontier_size - distance_weight * distance


def near_any(point, others, radius: float) -> bool:
    return any(math.hypot(point[0] - o[0], point[1] - o[1]) < radius for o in others)
