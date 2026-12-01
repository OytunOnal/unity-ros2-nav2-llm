"""Smoke tests for the ROS node: exercise the goal bookkeeping and its log calls without Nav2."""
from types import SimpleNamespace

from action_msgs.msg import GoalStatus
from frontier_explorer.explorer import Explorer
import pytest
import rclpy


@pytest.fixture
def node():
    rclpy.init()
    n = Explorer()
    yield n
    n.destroy_node()
    rclpy.shutdown()


def result_future(status):
    return SimpleNamespace(result=lambda: SimpleNamespace(status=status))


def test_failed_goal_is_blacklisted(node):
    node.goal, node.goal_seq = (1.0, 2.0), 7
    node.on_result(result_future(GoalStatus.STATUS_ABORTED), 7)
    assert node.blacklist == [(1.0, 2.0)]
    assert node.goal is None


def test_reached_goal_is_remembered(node):
    node.goal, node.goal_seq = (3.0, 1.0), 2
    node.on_result(result_future(GoalStatus.STATUS_SUCCEEDED), 2)
    assert node.visited == [(3.0, 1.0)]
    assert node.blacklist == []


def test_result_of_a_replaced_goal_is_ignored(node):
    node.goal, node.goal_seq = (3.0, 1.0), 5
    node.on_result(result_future(GoalStatus.STATUS_ABORTED), 4)
    assert node.goal == (3.0, 1.0)
    assert node.blacklist == []


def test_dropping_a_goal_can_blacklist_it(node):
    node.goal, node.goal_seq = (0.5, 0.5), 1
    node.drop_goal(blacklist=True, cancel=True)
    assert node.blacklist == [(0.5, 0.5)]
    assert node.goal is None and node.goal_seq == 2


def test_tick_without_a_map_does_nothing(node):
    node.tick()
    assert node.goal is None and not node.finished
