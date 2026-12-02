"""
Frontier exploration node: sends Nav2 to the best frontier until the map has none left.

Needs a SLAM node publishing /map and the map -> robot TF (e.g. slam_toolbox), and Nav2
running with that live map (navigate_to_pose action, global costmap). When exploration ends
it can save the map through nav2_map_server's map_saver and drive back to where it started.
Parameters: see settings.py.
"""
import math

from action_msgs.msg import GoalStatus
from frontier_explorer.frontiers import (find_frontiers, Footing, frontier_mask, near_any,
                                         split_frontiers)
from frontier_explorer.settings import Settings
from frontier_explorer.view import ExplorerView
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import SaveMap
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener


class Explorer(Node):

    def __init__(self):
        super().__init__('frontier_explorer')
        self.settings = Settings.declare(self)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.map = None
        self.costmap = None
        self.create_subscription(OccupancyGrid, self.settings.map_topic, self.on_map, latched)
        self.create_subscription(OccupancyGrid, self.settings.costmap_topic, self.on_costmap, latched)
        self.view = ExplorerView(self, self.settings.global_frame)
        self.tf = Buffer()
        self.tf_listener = TransformListener(self.tf, self)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.saver = self.create_client(SaveMap, '/map_saver/save_map')

        self.goal = None            # (x, y) currently being driven to
        self.target = None          # (x, y) of the frontier that goal is meant to map
        self.settle_until = 0.0     # after cancelling, wait before the next goal
        self.goal_handle = None
        self.goal_seq = 0           # ignores results of goals we have already replaced
        self.blacklist = []         # goals that failed or stalled
        self.visited = []           # goals reached: what can be seen from there has been seen
        self.start = None
        self.last_progress = (None, None)   # (position, time)
        self.empty_checks = 0
        self.finished = False
        self.create_timer(1.0 / self.settings.planner_frequency, self.tick)
        self.get_logger().info('Frontier explorer started; waiting for /map, TF and Nav2.')

    # ---------------------------------------------------------------- inputs
    def on_map(self, msg):
        self.map = msg

    def on_costmap(self, msg):
        self.costmap = msg

    def robot_xy(self):
        try:
            t = self.tf.lookup_transform(self.settings.global_frame, self.settings.robot_frame, Time())
        except TransformException:
            return None             # TF not there yet: the next tick tries again
        return t.transform.translation.x, t.transform.translation.y

    # ---------------------------------------------------------------- loop
    def tick(self):
        if self.finished or self.map is None or self.now() < self.settle_until:
            return
        robot = self.robot_xy()
        if robot is None or not self.nav.server_is_ready():
            return
        if self.start is None:
            self.start = robot
        grid = self.grid(self.map)
        frontiers = find_frontiers(grid, self.settings.detection())
        self.show(frontiers)
        if self.goal is not None:
            self.follow_goal(robot, grid)
        else:
            self.choose_next(robot, grid, frontiers)

    def follow_goal(self, robot, grid):
        """Drop the goal if the robot is stuck or the frontier it was for is already mapped."""
        if self.stalled(robot):
            self.get_logger().warning(
                f'No progress toward {self.fmt(self.goal)}; blacklisting it.')
            self.drop_goal(blacklist=True)
        elif not self.still_frontier(grid):
            self.get_logger().info('Current target has been mapped; choosing the next frontier.')
            # Cancel, then let Nav2 settle before the next goal: a new goal while the old one
            # still runs makes bt_navigator report two navigations at once.
            self.drop_goal(blacklist=False)

    def choose_next(self, robot, grid, frontiers):
        segment = max(2, int(round(self.settings.segment_size / self.map.info.resolution)))
        candidates = split_frontiers(frontiers, segment, max(3, self.settings.min_frontier_size // 2))
        best, rejected = self.best_target(grid, candidates, robot)
        if best is not None:
            self.empty_checks = 0
            self.send_goal(best[0], best[1], robot)
        else:
            self.count_empty_check(bool(candidates), rejected)

    def count_empty_check(self, any_candidates, rejected):
        """
        Finish when nothing is left to explore.

        Done when there are no frontiers at all, or every remaining one has been reached or has
        failed. Frontiers rejected for other reasons (too close, no safe spot nearby) may open up
        as the map changes, so wait longer for those, then give up: what is left is behind or
        under furniture, which a 2D lidar cannot see.
        """
        self.empty_checks += 1
        blocked = any_candidates and rejected['other'] > 0
        if blocked:
            self.get_logger().info(f'No usable frontier right now: {rejected}',
                                   throttle_duration_sec=5.0)
        if self.empty_checks >= (self.settings.give_up_checks if blocked else self.settings.done_checks):
            if blocked:
                self.get_logger().info(
                    f'{rejected["other"]} frontiers left that the robot cannot get to; stopping.')
            self.finish()

    def best_target(self, grid, frontiers, robot):
        """
        Choose where to go next.

        Returns ((goal_xy, frontier_xy), rejected) or (None, rejected), where rejected
        counts the candidates that were skipped and why.
        """
        footing = Footing(grid, self.aligned_costmap(), self.settings.cost_threshold,
                          self.settings.free_threshold)
        radius = max(1, int(round(self.settings.approach_radius / self.map.info.resolution)))
        weights = self.settings.weights()
        best, best_score = None, -math.inf
        rejected = {'costmap': 0, 'too_close': 0, 'done': 0, 'other': 0}
        for f in frontiers:
            # A frontier by a wall or furniture: observe it from nearby instead.
            cell = footing.goal_cell(f) or footing.approach_cell(f, radius)
            xy = None if cell is None else self.cell_to_world(cell)
            verdict = 'costmap' if xy is None else self.rejection(xy, robot)
            if verdict:
                rejected[verdict] += 1
                rejected['other'] += int(verdict != 'done')
                continue
            s = weights.score(f.size, math.dist(xy, robot))
            if s > best_score:
                centre = (int(round(f.centroid[0])), int(round(f.centroid[1])))
                best, best_score = (xy, self.cell_to_world(centre)), s
        return best, rejected

    def rejection(self, xy, robot):
        """Return why a place to stand cannot be the next goal, or '' if it can."""
        # The lidar has a minimum range, so a small ring around the robot itself stays unknown and
        # looks like a frontier. Skip anything that close, and places already reached or failed.
        if math.dist(xy, robot) < self.settings.min_goal_distance:
            return 'too_close'
        if near_any(xy, self.blacklist + self.visited, self.settings.blacklist_radius):
            return 'done'
        return ''

    # ---------------------------------------------------------------- goals
    def send_goal(self, xy, frontier_xy, robot):
        # Face the frontier; when standing on it, keep facing the way we came (toward unknown).
        dx, dy = frontier_xy[0] - xy[0], frontier_xy[1] - xy[1]
        if math.hypot(dx, dy) < 0.1:
            dx, dy = xy[0] - robot[0], xy[1] - robot[1]
        goal = NavigateToPose.Goal()
        goal.pose = self.pose(xy, math.atan2(dy, dx))
        self.target = frontier_xy
        self.goal_seq += 1
        seq = self.goal_seq
        self.goal = xy
        self.last_progress = (robot, self.now())
        self.get_logger().info(f'Exploring toward {self.fmt(xy)}')
        self.nav.send_goal_async(goal).add_done_callback(lambda f: self.on_goal_response(f, seq))

    def on_goal_response(self, future, seq):
        handle = future.result()
        if seq != self.goal_seq:
            return
        if not handle.accepted:
            self.get_logger().warning('Nav2 rejected the goal; blacklisting it.')
            self.drop_goal(blacklist=True, cancel=False)
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f: self.on_result(f, seq))

    def on_result(self, future, seq):
        if seq != self.goal_seq:
            return                  # an older goal we already replaced
        status = future.result().status
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.visited.append(self.goal)
        else:
            self.get_logger().warning(
                f'Goal {self.fmt(self.goal)} ended with status {status}; blacklisting it.')
            self.blacklist.append(self.goal)
        self.goal, self.goal_handle, self.target = None, None, None

    def drop_goal(self, blacklist, cancel=True):
        if blacklist and self.goal is not None:
            self.blacklist.append(self.goal)
        if cancel and self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.settle_until = self.now() + self.settings.cancel_settle
        self.target = None
        self.goal_seq += 1
        self.goal, self.goal_handle = None, None

    def stalled(self, robot):
        last_pos, last_time = self.last_progress
        if math.dist(robot, last_pos) > 0.1:
            self.last_progress = (robot, self.now())
            return False
        return (self.now() - last_time) > self.settings.progress_timeout

    def still_frontier(self, grid):
        """Check that the target frontier (or a cell within a few cells) is still one."""
        r, c = self.world_to_cell(self.target if self.target is not None else self.goal)
        mask = frontier_mask(grid, self.settings.detection())
        k = 3
        window = mask[max(r - k, 0):r + k + 1, max(c - k, 0):c + k + 1]
        return bool(window.any())

    # ---------------------------------------------------------------- end
    def finish(self):
        self.finished = True
        self.get_logger().info(
            f'No frontiers left: exploration finished ({len(self.blacklist)} blacklisted).')
        self.show([])
        if self.settings.save_map_path:
            self.save_map()
        if self.settings.return_to_start and self.start is not None:
            self.get_logger().info(f'Returning to the start {self.fmt(self.start)}.')
            # Arrive facing the way we drive: a fixed final heading makes planners that avoid
            # turning in place (State Lattice) loop around the start to line up.
            robot = self.robot_xy() or self.start
            goal = NavigateToPose.Goal()
            goal.pose = self.pose(self.start, math.atan2(self.start[1] - robot[1],
                                                         self.start[0] - robot[0]))
            self.nav.send_goal_async(goal)

    def save_map(self):
        if not self.saver.wait_for_service(timeout_sec=5.0):
            self.get_logger().error(
                'map_saver service /map_saver/save_map not available; map not saved.')
            return
        req = SaveMap.Request()
        req.map_topic = 'map'
        req.map_url = self.settings.save_map_path
        req.image_format = 'pgm'
        req.map_mode = 'trinary'
        req.free_thresh = 0.25
        req.occupied_thresh = 0.65
        self.saver.call_async(req).add_done_callback(
            lambda f: self.get_logger().info(
                f'Map saved to {self.settings.save_map_path}.yaml' if f.result() and f.result().result
                else 'Saving the map failed.'))

    # ---------------------------------------------------------------- helpers
    def show(self, frontiers):
        points = [[self.cell_to_world(cell) for cell in f.cells] for f in frontiers]
        self.view.publish(points, self.map.info.resolution if self.map else 0.05, self.goal)

    @staticmethod
    def grid(msg):
        return np.array(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)

    def aligned_costmap(self):
        """Return the global costmap as an array on the map's grid, or None if grids differ."""
        c, m = self.costmap, self.map
        if c is None or (c.info.width, c.info.height) != (m.info.width, m.info.height) \
                or abs(c.info.resolution - m.info.resolution) > 1e-6 \
                or abs(c.info.origin.position.x - m.info.origin.position.x) > 1e-3 \
                or abs(c.info.origin.position.y - m.info.origin.position.y) > 1e-3:
            return None
        return self.grid(c)

    def cell_to_world(self, cell):
        info = self.map.info
        r, c = cell
        return (info.origin.position.x + (c + 0.5) * info.resolution,
                info.origin.position.y + (r + 0.5) * info.resolution)

    def world_to_cell(self, xy):
        info = self.map.info
        c = int((xy[0] - info.origin.position.x) / info.resolution)
        r = int((xy[1] - info.origin.position.y) / info.resolution)
        return min(max(r, 0), info.height - 1), min(max(c, 0), info.width - 1)

    def pose(self, xy, yaw):
        ps = PoseStamped()
        ps.header.frame_id = self.settings.global_frame
        ps.header.stamp = self.get_clock().now().to_msg()
        ps.pose.position.x, ps.pose.position.y = float(xy[0]), float(xy[1])
        ps.pose.orientation.z = math.sin(yaw / 2.0)
        ps.pose.orientation.w = math.cos(yaw / 2.0)
        return ps

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    @staticmethod
    def fmt(xy):
        return f'({xy[0]:.2f}, {xy[1]:.2f})' if xy else '(none)'


def main():
    rclpy.init()
    node = Explorer()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass                    # Ctrl+C or the launch system shutting the node down
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
