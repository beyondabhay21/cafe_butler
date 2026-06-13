#!/usr/bin/env python3
"""
SLAM launch: Our cafe world + TurtleBot3 spawn + SLAM Toolbox.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (IncludeLaunchDescription, SetEnvironmentVariable,
                             TimerAction, ExecuteProcess)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node


def generate_launch_description():
    pkg        = get_package_share_directory('cafe_butler')
    tb3_gazebo = get_package_share_directory('turtlebot3_gazebo')
    world_file = os.path.join(pkg, 'worlds', 'cafe.world')

    # Read URDF
    urdf_file = os.path.join(tb3_gazebo, 'urdf', 'turtlebot3_burger.urdf')
    with open(urdf_file, 'r') as f:
        robot_desc = f.read()

    return LaunchDescription([
        SetEnvironmentVariable('TURTLEBOT3_MODEL', 'burger'),

        # 1. Launch Gazebo with OUR cafe world
        ExecuteProcess(
            cmd=[
                'gazebo', '--verbose', world_file,
                '-s', 'libgazebo_ros_init.so',
                '-s', 'libgazebo_ros_factory.so'
            ],
            output='screen'
        ),

        # 2. Robot state publisher
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{
                'robot_description': robot_desc,
                'use_sim_time': True
            }]
        ),

        # 3. Spawn TurtleBot3 at home position (delayed)
        TimerAction(period=5.0, actions=[
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                name='spawn_turtlebot',
                arguments=[
                    '-entity', 'burger',
                    '-file', os.path.join(
                        tb3_gazebo, 'models',
                        'turtlebot3_burger', 'model.sdf'),
                    '-x', '0.0',
                    '-y', '0.0',
                    '-z', '0.01'
                ],
                output='screen'
            )
        ]),

        # 4. SLAM Toolbox (delayed more to let robot spawn first)
        TimerAction(period=8.0, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(
                        get_package_share_directory('slam_toolbox'),
                        'launch', 'online_async_launch.py')),
                launch_arguments={'use_sim_time': 'True'}.items(),
            )
        ]),
    ])
