"""
Command-line entry points.

    ros2 run simlab_agent ask "where do I keep the milk?"     # LLM only, no robot
    ros2 run simlab_agent go  "go to the kitchen table"       # LLM, then Nav2 drives there

`go` prints one JSON line at the end (command, chosen place, Nav2 status, times), so the evaluation
can run it many times and collect the results.
"""
import argparse
import json
import math
import os
import sys
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from simlab_agent.llm import OllamaClient, OpenAICompatibleClient
from simlab_agent.places import find, load_places

STATUS = {
    GoalStatus.STATUS_SUCCEEDED: 'succeeded',
    GoalStatus.STATUS_ABORTED: 'aborted',
    GoalStatus.STATUS_CANCELED: 'canceled',
}


def default_places_file() -> str:
    return os.path.join(get_package_share_directory('simlab_bringup'), 'config', 'places.yaml')


def make_client(args):
    if args.backend == 'openai':
        key = os.environ.get(args.api_key_env, '')
        if not key:
            sys.exit(f'Set {args.api_key_env} for the OpenAI-compatible backend.')
        return OpenAICompatibleClient(args.model, args.base_url, key)
    return OllamaClient(args.model, args.url)


def parse(argv):
    p = argparse.ArgumentParser()
    p.add_argument('command', help='what to tell the robot, in plain words')
    p.add_argument('--places', default='', help='places.yaml (default: simlab_bringup/config)')
    p.add_argument('--backend', choices=['ollama', 'openai'], default='ollama')
    p.add_argument('--model', default='qwen3.5:4b')
    p.add_argument('--url', default='',
                   help='Ollama URL (default: the Windows host on port 11434)')
    p.add_argument('--base-url', default='', help='OpenAI-compatible base URL, e.g. .../v1')
    p.add_argument('--api-key-env', default='LLM_API_KEY', help='env var holding the API key')
    p.add_argument('--timeout', type=float, default=180.0, help='seconds allowed for driving')
    return p.parse_args(argv)


def ask(argv=None):
    args = parse(argv if argv is not None else sys.argv[1:])
    places = load_places(args.places or default_places_file())
    choice = make_client(args).choose(args.command, places)
    print(json.dumps({'command': args.command, 'place': choice.place, 'reason': choice.reason,
                      'model': choice.model, 'llm_s': round(choice.latency_s, 2)}))


def go(argv=None):
    args = parse(argv if argv is not None else sys.argv[1:])
    places = load_places(args.places or default_places_file())
    choice = make_client(args).choose(args.command, places)
    result = {'command': args.command, 'place': choice.place, 'reason': choice.reason,
              'model': choice.model, 'llm_s': round(choice.latency_s, 2)}
    place = find(places, choice.place)
    if place is None:
        result['status'] = 'no_place'
        print(json.dumps(result))
        return

    rclpy.init()
    node = rclpy.create_node('simlab_agent')
    nav = ActionClient(node, NavigateToPose, 'navigate_to_pose')
    try:
        if not nav.wait_for_server(timeout_sec=10.0):
            result['status'] = 'nav2_unavailable'
            print(json.dumps(result))
            return
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = place.x, place.y
        goal.pose.pose.orientation.z = math.sin(place.yaw / 2)
        goal.pose.pose.orientation.w = math.cos(place.yaw / 2)
        node.get_logger().info(f'"{args.command}" -> {place.id} ({place.x:.2f}, {place.y:.2f})')

        t0 = time.monotonic()
        sent = nav.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, sent, timeout_sec=10.0)
        handle = sent.result()
        if handle is None or not handle.accepted:
            result['status'] = 'rejected'
            print(json.dumps(result))
            return
        done = handle.get_result_async()
        rclpy.spin_until_future_complete(node, done, timeout_sec=args.timeout)
        if not done.done():
            handle.cancel_goal_async()
            result['status'] = 'timeout'
        else:
            result['status'] = STATUS.get(done.result().status, str(done.result().status))
        result['drive_s'] = round(time.monotonic() - t0, 1)
        result['goal'] = [place.x, place.y, round(place.yaw, 3)]
        print(json.dumps(result))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    go()
