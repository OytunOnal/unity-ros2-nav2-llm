"""
A long-running agent node that takes commands from ROS topics.

Commands can come from anywhere on ROS, for example the chat panel in Unity.

    ros2 run simlab_agent serve [--backend ... --model ...]

Topics (this docstring is the protocol; Unity's CommandChat.cs reads the same names):
    /agent/command  std_msgs/String  in   a command in plain words
    /agent/cancel   std_msgs/Empty   in   stop the current goal
    /agent/status   std_msgs/String  out  one JSON object per update:
        {"id": 3, "stage": "thinking", "command": "..."}
        {"id": 3, "stage": "driving", "place": "fridge", "reason": "...", "llm_s": 0.5,
         "remaining_m": 2.4}
        {"id": 3, "stage": "done", "status": <status>, "drive_s": 12.3}
    where <status> is succeeded, aborted, canceled, rejected, no_place, nav2_unavailable or
    llm_error.

A new command replaces the one in progress. The model call runs in a worker thread, so the node
keeps handling ROS traffic (and a cancel) while the model answers.
"""
import argparse
from dataclasses import dataclass, field
import json
import sys
import threading
import time
from typing import Optional

from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.action.client import ClientGoalHandle
from rclpy.node import Node
from simlab_agent.agent import add_llm_arguments, default_places_file, make_client
from simlab_agent.nav import goal_for, result_name
from simlab_agent.places import find_place, load_places
from std_msgs.msg import Empty, String


@dataclass
class Command:
    """One command on its way through the model and Nav2."""

    id: int  # noqa: A003  (the field name on the status topic)
    text: str
    answer: dict = field(default_factory=dict)       # place, reason, llm_s: sent with each update
    started: float = 0.0                             # when the goal went to Nav2 (monotonic)

    def fields(self) -> dict:
        return {'id': self.id, 'command': self.text, **self.answer}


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

    def publish(self, command: Command, **fields):
        self.status_pub.publish(String(data=json.dumps({**command.fields(), **fields})))

    def on_command(self, msg: String):
        text = msg.data.strip()
        if not text:
            return
        with self.lock:
            self.current += 1
            command = Command(self.current, text)
        self.stop_driving()                                  # the new command replaces the old one
        self.publish(command, stage='thinking')
        threading.Thread(target=self.interpret, args=(command,), daemon=True).start()

    def stop_driving(self) -> bool:
        with self.lock:
            handle, self.goal = self.goal, None
        if handle is not None:
            handle.cancel_goal_async()          # its result callback reports 'canceled'
        return handle is not None

    def on_cancel(self, _msg):
        with self.lock:
            command = Command(self.current, '')
            self.current += 1                   # drop an answer the model is still writing
        if not self.stop_driving():
            self.publish(command, stage='done', status='canceled')

    def interpret(self, command: Command):
        try:
            choice = self.client.choose(command.text, self.places)
        except Exception as e:                               # model down or timed out
            self.publish(command, stage='done', status='llm_error', reason=str(e)[:200])
            return
        if command.id != self.current:
            return                                           # a newer command arrived meanwhile
        command.answer = {'place': choice.place, 'reason': choice.reason,
                          'llm_s': round(choice.latency_s, 2)}
        place = find_place(self.places, choice.place)
        if place is None:
            self.publish(command, stage='done', status='no_place')
            return
        if not self.nav.wait_for_server(timeout_sec=5.0):
            self.publish(command, stage='done', status='nav2_unavailable')
            return
        self.get_logger().info(f'"{command.text}" -> {place.id} ({place.x:.2f}, {place.y:.2f})')
        self.publish(command, stage='driving')
        command.started = time.monotonic()
        future = self.nav.send_goal_async(
            goal_for(place, self), feedback_callback=lambda fb: self.on_feedback(command, fb))
        future.add_done_callback(lambda f: self.on_accepted(command, f))

    def on_feedback(self, command: Command, fb):
        now = time.monotonic()
        if command.id != self.current or now - self.last_feedback < 1.0:
            return
        self.last_feedback = now
        self.publish(command, stage='driving',
                     remaining_m=round(fb.feedback.distance_remaining, 2))

    def on_accepted(self, command: Command, future):
        handle = future.result()
        if handle is None or not handle.accepted:
            self.publish(command, stage='done', status='rejected')
            return
        with self.lock:
            if command.id != self.current:                   # replaced before Nav2 accepted it
                handle.cancel_goal_async()
                return
            self.goal = handle
        handle.get_result_async().add_done_callback(lambda f: self.on_result(command, f))

    def on_result(self, command: Command, future):
        with self.lock:
            if command.id == self.current:
                self.goal = None
        self.publish(command, stage='done', status=result_name(future.result().status),
                     drive_s=round(time.monotonic() - command.started, 1))


def main(argv=None):
    parser = argparse.ArgumentParser(description='Serve plain-language commands over ROS topics.')
    add_llm_arguments(parser)
    argv = rclpy.utilities.remove_ros_args(argv if argv is not None else sys.argv)
    args = parser.parse_args(argv[1:])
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
