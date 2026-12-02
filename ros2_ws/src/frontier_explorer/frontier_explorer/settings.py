"""The explorer's ROS parameters, declared in one place with their defaults and units."""
from dataclasses import dataclass, fields

from frontier_explorer.frontiers import Detection, Weights
from rclpy.node import Node


@dataclass
class Settings:
    global_frame: str = 'map'
    robot_frame: str = 'base_footprint'
    map_topic: str = '/map'
    costmap_topic: str = '/global_costmap/costmap'
    planner_frequency: float = 1.0      # Hz, how often to look for a new goal
    min_frontier_size: int = 8          # cells
    free_threshold: int = 25            # occupancy 0..100
    # Costmap 0..100: 99 is inscribed (robot centre touches an obstacle), 100 lethal. Nav2 can
    # stand anywhere below 99, so keep goals just under it.
    cost_threshold: int = 90
    size_weight: float = 1.0            # score per frontier cell
    distance_weight: float = 8.0        # score cost per meter
    blacklist_radius: float = 0.5       # m around a failed or reached goal
    min_goal_distance: float = 0.5      # m from the robot
    progress_timeout: float = 20.0      # s without moving 0.1 m before a goal is dropped
    done_checks: int = 5                # empty checks in a row before finishing
    give_up_checks: int = 15            # the same, when the frontiers left are out of reach
    segment_size: float = 1.0           # m, size of the pieces big frontiers are cut into
    gap_fill_passes: int = 2            # passes filling unknown gaps between lidar rays
    approach_radius: float = 1.0        # m around a frontier to look for a place to stand
    cancel_settle: float = 1.5          # s to wait after cancelling a goal
    save_map_path: str = ''             # '' = do not save
    return_to_start: bool = True

    @classmethod
    def declare(cls, node: Node) -> 'Settings':
        """Declare every field as a ROS parameter on `node` and read back its value."""
        defaults = cls()
        values = {f.name: node.declare_parameter(f.name, getattr(defaults, f.name)).value
                  for f in fields(cls)}
        return cls(**values)

    def detection(self) -> Detection:
        return Detection(self.min_frontier_size, self.free_threshold, self.gap_fill_passes)

    def weights(self) -> Weights:
        return Weights(self.size_weight, self.distance_weight)
