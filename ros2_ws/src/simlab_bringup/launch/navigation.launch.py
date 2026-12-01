"""Nav2 on the saved map of the Unity room: map server, AMCL localization, planner, controller.

Run sim_bridge.launch.py first (bridge, TF, rviz2), press Play in Unity, then:

    ros2 launch simlab_bringup navigation.launch.py

In rviz2: "2D Pose Estimate" to tell AMCL where the robot starts, then "2D Goal Pose" to send a goal.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    here = get_package_share_directory('simlab_bringup')
    nav2 = get_package_share_directory('nav2_bringup')

    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(here, 'maps', 'apartment.yaml')),
        DeclareLaunchArgument('params_file', default_value=os.path.join(here, 'config', 'nav2_params.yaml')),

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
    ])
