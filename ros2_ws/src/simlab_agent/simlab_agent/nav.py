"""
Sending the robot to a place with Nav2, and watching where it really is.

Shared by the agent server (asynchronous, inside its own node) and the evaluations (one goal at a
time). Ground truth comes from Unity on /ground_truth/pose and is read here only, for evaluation:
the robot's own stack never sees it.
"""
from dataclasses import dataclass
import math
import time
from typing import Optional

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from simlab_agent.places import Place

RESULT_NAMES = {
    GoalStatus.STATUS_SUCCEEDED: 'succeeded',
    GoalStatus.STATUS_ABORTED: 'aborted',
    GoalStatus.STATUS_CANCELED: 'canceled',
}


def result_name(status: int) -> str:
    """Nav2's goal status code as the word the status topic and the results files use."""
    return RESULT_NAMES.get(status, str(status))


def goal_for(place: Place, node: Node) -> NavigateToPose.Goal:
    """Build a NavigateToPose goal at `place`, in the map frame, stamped now."""
    goal = NavigateToPose.Goal()
    goal.pose = PoseStamped()
    goal.pose.header.frame_id = 'map'
    goal.pose.header.stamp = node.get_clock().now().to_msg()
    goal.pose.pose.position.x, goal.pose.pose.position.y = place.x, place.y
    goal.pose.pose.orientation.z = math.sin(place.yaw / 2)    # a rotation about z only
    goal.pose.pose.orientation.w = math.cos(place.yaw / 2)
    return goal


@dataclass
class Drive:
    """How one goal went."""

    status: str                 # result_name(), 'rejected' or 'timeout'
    seconds: float
    recoveries: int             # spins, back-ups and waits Nav2 needed on the way


class Driver:
    """Blocking goals for scripts: send one, spin until it ends or times out."""

    def __init__(self, node: Node):
        self.node = node
        self.client = ActionClient(node, NavigateToPose, 'navigate_to_pose')

    def ready(self, timeout_s: float = 20.0) -> bool:
        return self.client.wait_for_server(timeout_sec=timeout_s)

    def drive(self, place: Place, timeout_s: float) -> Drive:
        recoveries = [0]

        def on_feedback(fb):
            recoveries[0] = max(recoveries[0], fb.feedback.number_of_recoveries)

        t0 = time.monotonic()
        goal = goal_for(place, self.node)
        sent = self.client.send_goal_async(goal, feedback_callback=on_feedback)
        rclpy.spin_until_future_complete(self.node, sent, timeout_sec=10.0)
        handle = sent.result()
        if handle is None or not handle.accepted:
            return Drive('rejected', time.monotonic() - t0, 0)
        done = handle.get_result_async()
        rclpy.spin_until_future_complete(self.node, done, timeout_sec=timeout_s)
        result = done.result() if done.done() else None
        if result is None:
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self.node, cancel, timeout_sec=5.0)
            return Drive('timeout', time.monotonic() - t0, recoveries[0])
        return Drive(result_name(result.status), time.monotonic() - t0, recoveries[0])


class TruthTracker:
    """
    The robot's true position (Unity) and its own estimate (AMCL), for scoring a run.

    `worst_error_m` is the largest gap between the two since the last `reset_worst()`.
    """

    def __init__(self, node: Node):
        self.truth: Optional[tuple] = None
        self.estimate: Optional[tuple] = None
        self.worst_error_m = 0.0
        node.create_subscription(PoseStamped, 'ground_truth/pose', self._on_truth, 10)
        node.create_subscription(PoseWithCovarianceStamped, 'amcl_pose', self._on_estimate, 10)

    def _on_truth(self, msg: PoseStamped):
        self.truth = (msg.pose.position.x, msg.pose.position.y)
        error = self.localization_error_m()
        if error is not None:
            self.worst_error_m = max(self.worst_error_m, error)

    def _on_estimate(self, msg: PoseWithCovarianceStamped):
        self.estimate = (msg.pose.pose.position.x, msg.pose.pose.position.y)

    def localization_error_m(self) -> Optional[float]:
        if self.truth is None or self.estimate is None:
            return None
        return math.dist(self.truth, self.estimate)

    def distance_to_m(self, place: Place) -> Optional[float]:
        return None if self.truth is None else math.dist(self.truth, (place.x, place.y))

    def reset_worst(self):
        self.worst_error_m = self.localization_error_m() or 0.0

    def scores(self, place: Optional[Place]) -> dict:
        """Return the truth-based fields of a results row; empty when Unity publishes no truth."""
        if self.truth is None:
            return {}
        row: dict = {'loc_err_max_m': round(self.worst_error_m, 3)}
        error = self.localization_error_m()
        row['loc_err_m'] = round(error, 3) if error is not None else None
        distance = self.distance_to_m(place) if place is not None else None
        if distance is not None:
            row['true_dist_m'] = round(distance, 3)
        return row
