#!/usr/bin/env python3
"""
Cartographer SLAM Launch File for Self-Balancing Robot

Launches Google Cartographer for real-time SLAM:
- 2D lidar-based mapping
- Odometry integration
- Loop closure detection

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
    nav_pkg = get_package_share_directory('balance_navigation')
    
    # Cartographer configuration
    cartographer_config_dir = os.path.join(nav_pkg, 'config')
    configuration_basename = 'cartographer.lua'
    
    # Launch arguments
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time'
    )
    
    resolution_arg = DeclareLaunchArgument(
        'resolution',
        default_value='0.05',
        description='Map resolution in meters'
    )
    
    publish_period_arg = DeclareLaunchArgument(
        'publish_period_sec',
        default_value='1.0',
        description='Map publish period in seconds'
    )
    
    # Cartographer node
    cartographer_node = Node(
        package='cartographer_ros',
        executable='cartographer_node',
        name='cartographer_node',
        output='screen',
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        arguments=[
            '-configuration_directory', cartographer_config_dir,
            '-configuration_basename', configuration_basename
        ],
        remappings=[
            ('scan', '/scan'),
            ('odom', '/odom'),
            ('imu', '/imu/data'),
        ]
    )
    
    # Occupancy grid node (map publisher)
    occupancy_grid_node = Node(
        package='cartographer_ros',
        executable='cartographer_occupancy_grid_node',
        name='cartographer_occupancy_grid_node',
        output='screen',
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        arguments=[
            '-resolution', LaunchConfiguration('resolution'),
            '-publish_period_sec', LaunchConfiguration('publish_period_sec')
        ]
    )
    
    # RViz2 for visualization
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2_slam',
        output='screen',
        arguments=['-d', os.path.join(nav_pkg, 'config', 'slam_view.rviz')]
        if os.path.exists(os.path.join(nav_pkg, 'config', 'slam_view.rviz')) else []
    )
    
    return LaunchDescription([
        use_sim_time_arg,
        resolution_arg,
        publish_period_arg,
        cartographer_node,
        occupancy_grid_node,
        rviz_node,
    ])
