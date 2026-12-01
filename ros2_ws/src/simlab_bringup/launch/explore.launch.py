"""Map the Unity apartment on its own: SLAM + Nav2 + frontier_explorer.

Run sim_bridge.launch.py first (bridge, TF, rviz2), press Play in Unity, then:

    ros2 launch simlab_bringup explore.launch.py

The robot drives to frontiers until the map has none left, saves it as maps/apartment
(in this package's source folder) and returns to where it started.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    here = get_package_share_directory('simlab_bringup')
    nav2 = get_package_share_directory('nav2_bringup')
    default_save = os.path.expanduser('~/simlab_ws/src/simlab_bringup/maps/apartment')

    return LaunchDescription([
        DeclareLaunchArgument('params_file', default_value=os.path.join(here, 'config', 'nav2_params.yaml')),
        DeclareLaunchArgument('save_map', default_value=default_save,
                              description="Where to save the finished map (no extension); '' to skip"),

        # Nav2 on the live SLAM map: slam_toolbox instead of map_server + AMCL.
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav2, 'launch', 'bringup_launch.py')),
            launch_arguments={
                'slam': 'True',
                'params_file': LaunchConfiguration('params_file'),
                'use_sim_time': 'False',
                'autostart': 'True',
                'use_keepout_zones': 'False',
                'use_speed_zones': 'False',
            }.items(),
        ),

        Node(
            package='frontier_explorer',
            executable='explorer',
            output='screen',
            parameters=[{
                'save_map_path': LaunchConfiguration('save_map'),
                'return_to_start': True,
            }],
        ),
    ])
