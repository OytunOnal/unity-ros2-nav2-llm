import math

from frontier_explorer.frontiers import (Detection, fill_ray_gaps, find_frontiers, Footing,
                                         frontier_mask, near_any, split_frontiers, Weights)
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
    frontiers = find_frontiers(room_half_seen(), Detection(min_size=3))
    assert len(frontiers) == 1
    f = frontiers[0]
    assert f.size == 8
    assert f.centroid == (4.5, 4.0)


def test_small_frontiers_are_dropped():
    g = np.full((5, 5), W, dtype=np.int16)
    g[2, 2] = F
    g[2, 3] = U                          # a single frontier cell: noise
    assert find_frontiers(g, Detection(min_size=2)) == []


def test_fully_known_map_has_no_frontiers():
    g = np.full((6, 6), F, dtype=np.int16)
    g[0, :] = g[-1, :] = g[:, 0] = g[:, -1] = W
    assert find_frontiers(g, Detection(min_size=1)) == []


def test_goal_cell_skips_cells_inside_the_inflated_costmap():
    f = find_frontiers(room_half_seen(), Detection(min_size=3))[0]
    cost = np.zeros((10, 10), dtype=np.int16)
    cost[1:7, 4] = 99                    # most of the frontier is too close to an obstacle
    assert Footing(room_half_seen(), cost, cost_threshold=50).goal_cell(f) == (7, 4)
    cost[:, 4] = 99
    assert Footing(room_half_seen(), cost, cost_threshold=50).goal_cell(f) is None


def test_score_prefers_big_and_near():
    assert Weights(1.0, 8.0).score(40, 1.0) > Weights(1.0, 8.0).score(40, 3.0)
    assert Weights(1.0, 8.0).score(60, 2.0) > Weights(1.0, 8.0).score(20, 2.0)


def test_near_any():
    assert near_any((1.0, 1.0), [(1.2, 1.1)], 0.5)
    assert not near_any((1.0, 1.0), [(2.0, 2.0)], 0.5)


def lidar_fan(size=81, radius=35, step_deg=2.0):
    """Build the map one lidar scan leaves: free spokes from the robot, unknown in between."""
    g = np.full((size, size), U, dtype=np.int16)
    c = size // 2
    a = 0.0
    while a < 360.0:
        for k in range(radius * 2 + 1):
            t = k / 2.0
            r = int(round(c + t * math.sin(math.radians(a))))
            col = int(round(c + t * math.cos(math.radians(a))))
            g[r, col] = F
        a += step_deg
    return g


def test_gaps_between_lidar_rays_are_not_frontiers():
    fan = lidar_fan()
    raw = find_frontiers(fan, Detection(min_size=8, gap_fill_passes=0))
    filled = find_frontiers(fan, Detection(min_size=8, gap_fill_passes=2))
    # Without filling, the far end of the fan breaks up into slivers between rays; with it,
    # the edge of the scan is one ring around the robot.
    assert len(filled) == 1
    assert filled[0].size > 100
    assert sum(f.size for f in raw) < filled[0].size or len(raw) != 1


def test_gap_filling_keeps_walls_and_open_unknown():
    g = np.full((5, 7), U, dtype=np.int16)
    g[:, :3] = F
    g[2, 3] = W                      # a wall cell between free and unknown stays a wall
    out = fill_ray_gaps(g, passes=2)
    assert out[2, 3] == W
    assert (out[:, 5:] == U).all()   # unknown beyond the edge stays unknown


def test_a_ring_around_the_robot_splits_into_goals_away_from_it():
    fan = lidar_fan()
    ring = find_frontiers(fan, Detection(min_size=8))
    assert len(ring) == 1
    centre = fan.shape[0] // 2
    # The whole ring's centroid is the robot itself: useless as a goal.
    assert math.dist(ring[0].centroid, (centre, centre)) < 3
    pieces = split_frontiers(ring, segment_cells=20, min_size=4)
    assert len(pieces) >= 4
    assert all(math.dist(p.centroid, (centre, centre)) > 15 for p in pieces)


def test_approach_cell_finds_a_safe_spot_near_a_frontier_by_a_wall():
    f = find_frontiers(room_half_seen(), Detection(min_size=3))[0]   # column 4, rows 1..8
    cost = np.zeros((10, 10), dtype=np.int16)
    cost[:, 3:5] = 99                                        # wall-side inflation covers it
    assert Footing(room_half_seen(), cost, cost_threshold=50).goal_cell(f) is None
    r, c = Footing(room_half_seen(), cost).approach_cell(f, 3)
    assert c <= 2 and cost[r, c] < 50                        # a free, low-cost cell nearby
    assert Footing(room_half_seen(), cost).approach_cell(f, 1) is None
