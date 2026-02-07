#!/usr/bin/env python3
"""
Balance Controller Launch File

Launches MPC or PID balance controller for self-balancing robot.

Author: Barath Kumar JK
Date: 2025
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    # Package directory
    mpc_pkg = get_package_share_directory('balance_mpc')
    
    # Launch arguments
    controller_arg = DeclareLaunchArgument(
        'controller',
        default_value='mpc',
        description='Controller type: mpc or pid'
    )
    
    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=os.path.join(mpc_pkg, 'config', 'mpc_params.yaml'),
        description='Path to parameters file'
    )
    
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time'
    )
    
    # Balance controller node
    balance_controller = Node(
        package='balance_mpc',
        executable='balance_node',
        name='balance_controller',
        output='screen',
        parameters=[
            LaunchConfiguration('params_file'),
            {
                'controller_type': LaunchConfiguration('controller'),
                'use_sim_time': LaunchConfiguration('use_sim_time'),
            }
        ],
        remappings=[
            ('imu/data', '/imu/data'),
            ('odom', '/odom'),
            ('cmd_vel', '/cmd_vel'),
            ('balance/torque_cmd', '/balance/torque_cmd'),
        ]
    )
    
    return LaunchDescription([
        controller_arg,
        params_file_arg,
        use_sim_time_arg,
        balance_controller,
    ])
