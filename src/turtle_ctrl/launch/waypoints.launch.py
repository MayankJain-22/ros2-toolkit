import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('turtle_ctrl')
    yaml_path = os.path.join(pkg_share, 'config', 'waypoint_follower.yaml')

    return LaunchDescription([
        Node(
            package='turtlesim',
            executable='turtlesim_node',
            name='turtlesim',
        ),
        Node(
            package='turtle_ctrl',
            executable='plant_lag',
            name='plant_lag',
        ),
        Node(
            package='turtle_ctrl',
            executable='waypoint_follower',
            name='waypoint_follower',
            parameters=[yaml_path],
            remappings=[('/turtle1/cmd_vel', '/cmd_vel_raw')],
        ),
    ])
