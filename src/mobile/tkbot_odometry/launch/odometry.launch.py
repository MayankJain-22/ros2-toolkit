# Copyright 2026 Mayank Jain
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

"""Launch sensor_noise, wheel_odom, and robot_localization EKF."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Build launch description for the P4 odometry and EKF stack."""
    pkg_share = get_package_share_directory('tkbot_odometry')
    ekf_config = os.path.join(pkg_share, 'config', 'ekf.yaml')

    seed_arg = DeclareLaunchArgument(
        'seed',
        default_value='42',
        description='Random seed for deterministic wheel and IMU noise.',
    )

    sensor_noise = Node(
        package='tkbot_odometry',
        executable='sensor_noise',
        parameters=[{
            'use_sim_time': True,
            'seed': LaunchConfiguration('seed'),
        }],
        output='screen',
    )

    wheel_odom = Node(
        package='tkbot_odometry',
        executable='wheel_odom',
        parameters=[{
            'use_sim_time': True,
            'joint_states_topic': '/joint_states/noisy',
        }],
        output='screen',
    )

    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        parameters=[ekf_config, {'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        seed_arg,
        sensor_noise,
        wheel_odom,
        ekf_node,
    ])
