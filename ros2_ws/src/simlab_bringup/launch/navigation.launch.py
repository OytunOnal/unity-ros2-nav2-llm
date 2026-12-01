"""Nav2 on the saved map of the Unity room: map server, AMCL localization, planner, controller.

Run sim_bridge.launch.py first (bridge, TF, rviz2), press Play in Unity, then:

    ros2 launch simlab_bringup navigation.launch.py

The robot starts where the map was made (the map origin), so AMCL gets that as its initial pose
automatically (initial_pose:=false to set it by hand with "2D Pose Estimate" in rviz2).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription,
                            TimerAction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    here = get_package_share_directory('simlab_bringup')
    nav2 = get_package_share_directory('nav2_bringup')

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(here, 'maps', 'apartment.yaml')),
        DeclareLaunchArgument('params_file', default_value=os.path.join(here, 'config', 'nav2_params.yaml')),
        DeclareLaunchArgument('initial_pose', default_value='true',
                              description='Tell AMCL the robot starts at the map origin'),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'bringup_launch.py')),
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'params_file': LaunchConfiguration('params_file'),
                'use_sim_time': 'False',      # Unity stamps with wall-clock time (RosTime.cs)
                'autostart': 'True',
                'use_keepout_zones': 'False',  # no keepout or speed masks for this map
                'use_speed_zones': 'False',
            }.items(),
        ),

        # AMCL waits for a first pose before it localizes. Give it the map origin once Nav2 is up.
        TimerAction(period=12.0, actions=[ExecuteProcess(
            cmd=['ros2', 'topic', 'pub', '--once', '/initialpose',
                 'geometry_msgs/msg/PoseWithCovarianceStamped',
                 '{header: {frame_id: map}, pose: {pose: {orientation: {w: 1.0}}, '
                 'covariance: [0.05, 0, 0, 0, 0, 0, 0, 0.05, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, '
                 '0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.03]}}'],
            output='screen',
            condition=IfCondition(LaunchConfiguration('initial_pose')),
        )]),
    ])
