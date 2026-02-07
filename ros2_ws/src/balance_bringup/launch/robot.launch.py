#!/usr/bin/env python3
"""
Robot Bringup Launch File for Self-Balancing Robot

Launches complete robot system:
- Robot description (URDF)
- micro-ROS agent
- MPC balance controller
- RPLiDAR driver
- Joint state publisher

Author: Barath Kumar JK
Date: 2025
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess
from launch.conditions import IfCondition, UnlessCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    # Package directories
    bringup_pkg = get_package_share_directory('balance_bringup')
    description_pkg = get_package_share_directory('balance_description')
    mpc_pkg = get_package_share_directory('balance_mpc')
    
    # Launch arguments
    controller_arg = DeclareLaunchArgument(
        'controller',
        default_value='mpc',
        description='Balance controller type: mpc or pid'
    )
    
    serial_port_arg = DeclareLaunchArgument(
        'serial_port',
        default_value='/dev/ttyACM0',
        description='Serial port for micro-ROS agent'
    )
    
    baud_rate_arg = DeclareLaunchArgument(
        'baud_rate',
        default_value='921600',
        description='Baud rate for micro-ROS serial'
    )
    
    lidar_port_arg = DeclareLaunchArgument(
        'lidar_port',
        default_value='/dev/ttyUSB0',
        description='Serial port for RPLiDAR'
    )
    
    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time',
        default_value='false',
        description='Use simulation time'
    )
    
    enable_rviz_arg = DeclareLaunchArgument(
        'enable_rviz',
        default_value='false',
        description='Launch RViz2'
    )
    
    # Robot description
    urdf_file = os.path.join(description_pkg, 'urdf', 'balance_robot.urdf.xacro')
    robot_description = ParameterValue(
        Command(['xacro ', urdf_file]),
        value_type=str
    )
    
    # Robot state publisher
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': LaunchConfiguration('use_sim_time'),
        }]
    )
    
    # Joint state publisher (for visualization)
    joint_state_publisher = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        name='joint_state_publisher',
        output='screen',
        parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}]
    )
    
    # micro-ROS agent
    micro_ros_agent = ExecuteProcess(
        cmd=[
            'ros2', 'run', 'micro_ros_agent', 'micro_ros_agent',
            'serial', '--dev', LaunchConfiguration('serial_port'),
            '-b', LaunchConfiguration('baud_rate')
        ],
        output='screen'
    )
    
    # MPC balance controller
    mpc_params_file = os.path.join(mpc_pkg, 'config', 'mpc_params.yaml')
    balance_controller = Node(
        package='balance_mpc',
        executable='balance_node',
        name='balance_controller',
        output='screen',
        parameters=[
            mpc_params_file,
            {'controller_type': LaunchConfiguration('controller')}
        ]
    )
    
    # RPLiDAR driver
    rplidar_node = Node(
        package='rplidar_ros',
        executable='rplidar_composition',
        name='rplidar_node',
        output='screen',
        parameters=[{
            'serial_port': LaunchConfiguration('lidar_port'),
            'serial_baudrate': 115200,
            'frame_id': 'laser_link',
            'inverted': False,
            'angle_compensate': True,
        }]
    )
    
    # Static transform: base_link -> laser_link
    laser_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='laser_tf_publisher',
        arguments=['0', '0', '0.15', '0', '0', '0', 'base_link', 'laser_link']
    )
    
    # Static transform: base_link -> imu_link
    imu_tf = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='imu_tf_publisher',
        arguments=['0', '0', '0.1', '0', '0', '0', 'base_link', 'imu_link']
    )
    
    # RViz2 (optional)
    rviz_config = os.path.join(bringup_pkg, 'config', 'robot_view.rviz')
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        output='screen',
        arguments=['-d', rviz_config] if os.path.exists(rviz_config) else [],
        condition=IfCondition(LaunchConfiguration('enable_rviz'))
    )
    
    return LaunchDescription([
        controller_arg,
        serial_port_arg,
        baud_rate_arg,
        lidar_port_arg,
        use_sim_time_arg,
        enable_rviz_arg,
        robot_state_publisher,
        joint_state_publisher,
        micro_ros_agent,
        balance_controller,
        rplidar_node,
        laser_tf,
        imu_tf,
        rviz_node,
    ])
