# frontier_explorer

Autonomous mapping for ROS 2: the robot keeps driving to the edge of what it has seen until the map is
complete, then saves the map and drives back to where it started.

Works with any robot that runs [slam_toolbox](https://github.com/SteveMacenski/slam_toolbox) (or another
SLAM node publishing `/map` and the `map -> base` TF) and [Nav2](https://docs.nav2.org/). Written for ROS 2
Lyrical, where `explore_lite` is not available.

## How it works

A frontier cell is a free cell next to an unknown cell. Once a second the node:

1. finds frontier cells in `/map` and groups neighbouring ones into frontiers (small groups are noise),
2. for each frontier, picks the cell closest to its centre that is outside the inflated area of the
   global costmap,
3. scores it: `size_weight * size - distance_weight * distance to the robot`,
4. sends the best one to Nav2 (`navigate_to_pose`), facing away from the robot,
5. drops the goal when the area around it has been mapped, skips goals it already reached or that are
   closer than `min_goal_distance` (the lidar cannot see right next to the robot, which looks like a
   frontier), and blacklists goals that fail or where the robot stops making progress.

When no frontier is left for a few checks in a row, it saves the map through `map_saver`
(`/map_saver/save_map`) and returns to the start pose.

The frontier logic (`frontier_explorer/frontiers.py`) is plain numpy with unit tests; the ROS node
(`frontier_explorer/explorer.py`) only wires it to topics, TF and the Nav2 action.

## Run

Start your robot, SLAM and Nav2 with the live map (for example `nav2_bringup` with `slam:=True`), then:

```bash
ros2 run frontier_explorer explorer --ros-args -p save_map_path:=$HOME/maps/my_map
```

Frontiers and the current goal are published as markers on `explore/frontiers` for rviz2.

## Parameters

| Name | Default | Meaning |
|---|---|---|
| `map_topic` | `/map` | SLAM occupancy grid |
| `costmap_topic` | `/global_costmap/costmap` | used to keep goals away from obstacles |
| `global_frame` / `robot_frame` | `map` / `base_footprint` | for the robot pose |
| `min_frontier_size` | `8` | cells; smaller frontiers are ignored |
| `free_threshold` | `25` | occupancy value up to which a cell counts as free |
| `cost_threshold` | `90` | costmap value (0..100, 99 = inscribed) from which a goal cell is rejected |
| `size_weight` / `distance_weight` | `1.0` / `8.0` | score = size * w1 - distance [m] * w2 |
| `blacklist_radius` | `0.5` | m around failed or already reached goals that are skipped |
| `min_goal_distance` | `0.5` | m; closer frontiers are ignored (the lidar's blind ring around the robot looks like one) |
| `progress_timeout` | `20.0` | s without moving 0.1 m before a goal is given up |
| `done_checks` | `5` | empty checks in a row before exploration ends |
| `give_up_checks` | `15` | same, when frontiers remain but none can be reached |
| `approach_radius` | `1.0` | m; a frontier inside the inflated costmap is observed from a safe cell this close |
| `segment_size` | `1.0` | m; large frontiers are cut into pieces of about this size |
| `gap_fill_passes` | `2` | passes that fill unknown cells between lidar rays |
| `cancel_settle` | `1.5` | s to wait after cancelling a goal before sending the next |
| `planner_frequency` | `1.0` | Hz |
| `save_map_path` | `''` | where to save the map (no extension); empty to skip |
| `return_to_start` | `true` | drive back to the start pose at the end |

## Test

```bash
colcon test --packages-select frontier_explorer && colcon test-result --verbose
```

## License

Apache-2.0
