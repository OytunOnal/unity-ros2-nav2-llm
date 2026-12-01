"""
A long-running agent node that takes commands from ROS topics.

Commands can come from anywhere on ROS, for example the chat panel in Unity.

    ros2 run simlab_agent serve [--backend ... --model ...]

Topics:
    /agent/command  std_msgs/String  in   a command in plain words
    /agent/cancel   std_msgs/Empty   in   stop the current goal
    /agent/status   std_msgs/String  out  one JSON object per update:
        {"id": 3, "stage": "thinking", "command": "..."}
        {"id": 3, "stage": "driving", "place": "fridge", "reason": "...", "llm_s": 0.5,
         "remaining_m": 2.4}
        {"id": 3, "stage": "done", "status": "succeeded" | "aborted" | "canceled" | "no_place"}

A new command replaces the one in progress. The LLM call runs in a worker thread, so the node keeps
handling ROS traffic (and a cancel) while the model answers.
"""
import argparse
import json
import math
import sys
import threading
import time
from typing import Optional

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.action.client import ClientGoalHandle
from rclpy.node import Node
from simlab_agent.agent import default_places_file, make_client
from simlab_agent.places import find, load_places
from std_msgs.msg import Empty, String

STATUS = {
    GoalStatus.STATUS_SUCCEEDED: 'succeeded',
    GoalStatus.STATUS_ABORTED: 'aborted',
    GoalStatus.STATUS_CANCELED: 'canceled',
}


class AgentServer(Node):

    def __init__(self, args):
        super().__init__('simlab_agent')
        self.places = load_places(args.places or default_places_file())
        self.client = make_client(args)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.status_pub = self.create_publisher(String, 'agent/status', 10)
        self.create_subscription(String, 'agent/command', self.on_command, 10)
        self.create_subscription(Empty, 'agent/cancel', self.on_cancel, 10)
        self.lock = threading.Lock()
        self.current = 0          # id of the newest command; older results are ignored
        self.goal: Optional[ClientGoalHandle] = None    # Nav2 goal of the current command
        self.last_feedback = 0.0
        self.get_logger().info(f'Ready: {len(self.places)} places, model {args.model}. '
                               'Listening on /agent/command')

    def publish(self, **fields):
        self.status_pub.publish(String(data=json.dumps(fields)))

    def on_command(self, msg: String):
        text = msg.data.strip()
        if not text:
            return
        with self.lock:
            self.current += 1
            cid = self.current
        self.stop_driving()                                  # the new command replaces the old one
        self.publish(id=cid, stage='thinking', command=text)
        threading.Thread(target=self.interpret, args=(cid, text), daemon=True).start()

    def stop_driving(self) -> bool:
        with self.lock:
            handle, self.goal = self.goal, None
        if handle is not None:
            handle.cancel_goal_async()          # its result callback reports 'canceled'
        return handle is not None

    def on_cancel(self, _msg):
        with self.lock:
            cid = self.current
            self.current += 1                   # drop an answer the LLM is still writing
        if not self.stop_driving():
            self.publish(id=cid, stage='done', status='canceled')

    def interpret(self, cid: int, text: str):
        try:
            choice = self.client.choose(text, self.places)
        except Exception as e:                               # LLM down or timed out
            self.publish(id=cid, stage='done', status='llm_error', reason=str(e)[:200])
            return
        if cid != self.current:
            return                                           # a newer command arrived meanwhile
        place = find(self.places, choice.place)
        info = {'id': cid, 'command': text, 'place': choice.place, 'reason': choice.reason,
                'llm_s': round(choice.latency_s, 2)}
        if place is None:
            self.publish(stage='done', status='no_place', **info)
            return
        if not self.nav.wait_for_server(timeout_sec=5.0):
            self.publish(stage='done', status='nav2_unavailable', **info)
            return
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = place.x, place.y
        goal.pose.pose.orientation.z = math.sin(place.yaw / 2)
        goal.pose.pose.orientation.w = math.cos(place.yaw / 2)
        self.get_logger().info(f'"{text}" -> {place.id} ({place.x:.2f}, {place.y:.2f})')
        self.publish(stage='driving', **info)
        t0 = time.monotonic()
        future = self.nav.send_goal_async(
            goal, feedback_callback=lambda fb: self.on_feedback(cid, info, fb))
        future.add_done_callback(lambda f: self.on_accepted(cid, info, t0, f))

    def on_feedback(self, cid, info, fb):
        now = time.monotonic()
        if cid != self.current or now - self.last_feedback < 1.0:
            return
        self.last_feedback = now
        self.publish(stage='driving', remaining_m=round(fb.feedback.distance_remaining, 2), **info)

    def on_accepted(self, cid, info, t0, future):
        handle = future.result()
        if handle is None or not handle.accepted:
            self.publish(stage='done', status='rejected', **info)
            return
        with self.lock:
            if cid != self.current:                          # replaced before Nav2 accepted it
                handle.cancel_goal_async()
                return
            self.goal = handle
        handle.get_result_async().add_done_callback(lambda f: self.on_result(cid, info, t0, f))

    def on_result(self, cid, info, t0, future):
        with self.lock:
            if cid == self.current:
                self.goal = None
        status = STATUS.get(future.result().status, str(future.result().status))
        self.publish(stage='done', status=status, drive_s=round(time.monotonic() - t0, 1), **info)


def main(argv=None):
    p = argparse.ArgumentParser(description='Serve natural-language commands over ROS topics.')
    p.add_argument('--places', default='')
    p.add_argument('--backend', choices=['ollama', 'openai'], default='ollama')
    p.add_argument('--model', default='qwen3.5:4b')
    p.add_argument('--url', default='')
    p.add_argument('--base-url', default='')
    p.add_argument('--api-key-env', default='LLM_API_KEY')
    argv = rclpy.utilities.remove_ros_args(argv if argv is not None else sys.argv)
    args = p.parse_args(argv[1:])
    rclpy.init()
    node = AgentServer(args)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
