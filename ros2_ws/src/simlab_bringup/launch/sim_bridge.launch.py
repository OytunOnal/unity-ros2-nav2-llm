"""Everything ROS needs to talk to the Unity simulation, in one command.

    ros2 launch simlab_bringup sim_bridge.launch.py            # with rviz2
    ros2 launch simlab_bringup sim_bridge.launch.py rviz:=false

Starts:
  ros_tcp_endpoint       TCP bridge to Unity (Unity connects to port 10000)
  robot_state_publisher  fixed TF frames from the TurtleBot3 Waffle URDF
                         (Unity publishes odom -> base_footprint and /joint_states)
  rviz2                  preconfigured: odom frame, TF, robot model, /scan
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    urdf_path = os.path.join(
        get_package_share_directory('nav2_minimal_tb3_sim'), 'urdf', 'turtlebot3_waffle.urdf')
    with open(urdf_path, encoding='utf-8') as f:
        robot_description = f.read()

    rviz_config = os.path.join(
        get_package_share_directory('simlab_bringup'), 'rviz', 'sim.rviz')

    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='true', description='Start rviz2'),
        DeclareLaunchArgument('tcp_port', default_value='10000', description='Port Unity connects to'),

        Node(
            package='ros_tcp_endpoint',
            executable='default_server_endpoint',
            # No name= here: the endpoint creates one node per topic (odom_RosPublisher, ...)
            # in the same process, and a launch name would rename all of them to the same name.
            parameters=[{
                'ROS_IP': '0.0.0.0',  # accept the connection from Windows
                'ROS_TCP_PORT': LaunchConfiguration('tcp_port'),
            }],
            output='screen',
        ),
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config],
            # WSLg: Qt must use X11, or Ogre cannot create its render window.
            additional_env={'QT_QPA_PLATFORM': 'xcb'},
            condition=IfCondition(LaunchConfiguration('rviz')),
        ),
    ])
