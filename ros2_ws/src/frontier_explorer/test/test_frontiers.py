from frontier_explorer.frontiers import (find_frontiers, frontier_mask, goal_cell, near_any,
                                         score)
import numpy as np

U, F, W = -1, 0, 100   # unknown, free, wall (occupied)


def room_half_seen():
    """10 x 10 grid: walls around, left half seen (free), right half unknown."""
    g = np.full((10, 10), U, dtype=np.int16)
    g[0, :] = g[-1, :] = W
    g[:, 0] = W
    g[1:-1, 1:5] = F
    return g


def test_frontier_cells_are_free_cells_next_to_unknown():
    mask = frontier_mask(room_half_seen())
    assert mask[1:-1, 4].all()          # last free column touches the unknown half
    assert not mask[1:-1, 1:4].any()    # free cells further in are not frontiers
    assert not mask[:, 5:].any()        # unknown cells are never frontiers


def test_one_frontier_with_centroid_in_the_middle():
    frontiers = find_frontiers(room_half_seen(), min_size=3)
    assert len(frontiers) == 1
    f = frontiers[0]
    assert f.size == 8
    assert f.centroid == (4.5, 4.0)


def test_small_frontiers_are_dropped():
    g = np.full((5, 5), W, dtype=np.int16)
    g[2, 2] = F
    g[2, 3] = U                          # a single frontier cell: noise
    assert find_frontiers(g, min_size=2) == []


def test_fully_known_map_has_no_frontiers():
    g = np.full((6, 6), F, dtype=np.int16)
    g[0, :] = g[-1, :] = g[:, 0] = g[:, -1] = W
    assert find_frontiers(g, min_size=1) == []


def test_goal_cell_skips_cells_inside_the_inflated_costmap():
    f = find_frontiers(room_half_seen(), min_size=3)[0]
    cost = np.zeros((10, 10), dtype=np.int16)
    cost[1:7, 4] = 99                    # most of the frontier is too close to an obstacle
    assert goal_cell(f, cost, cost_threshold=50) == (7, 4)
    cost[:, 4] = 99
    assert goal_cell(f, cost, cost_threshold=50) is None


def test_score_prefers_big_and_near():
    assert score(40, 1.0, 1.0, 8.0) > score(40, 3.0, 1.0, 8.0)
    assert score(60, 2.0, 1.0, 8.0) > score(20, 2.0, 1.0, 8.0)


def test_near_any():
    assert near_any((1.0, 1.0), [(1.2, 1.1)], 0.5)
    assert not near_any((1.0, 1.0), [(2.0, 2.0)], 0.5)
