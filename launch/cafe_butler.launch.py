#!/usr/bin/env python3
"""
Main launch file for Cafe Butler simulation.
Launches Gazebo, TurtleBot3, Nav2 and Butler node.
"""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (IncludeLaunchDescription, DeclareLaunchArgument,
                             SetEnvironmentVariable, TimerAction)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():

    pkg = get_package_share_directory('cafe_butler')
    tb3_gazebo = get_package_share_directory('turtlebot3_gazebo')
    nav2_bringup = get_package_share_directory('nav2_bringup')

    # World file
    world_file = os.path.join(pkg, 'worlds', 'cafe.world')
    nav2_params = os.path.join(pkg, 'config', 'nav2_params.yaml')

    # TurtleBot3 model
    tb3_model = SetEnvironmentVariable('TURTLEBOT3_MODEL', 'burger')

    # Gazebo launch
    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(tb3_gazebo, 'launch', 'turtlebot3_world.launch.py')
        ]),
        launch_arguments={'world': world_file}.items()
    )

    # Nav2 launch
    nav2 = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(nav2_bringup, 'launch', 'navigation_launch.py')
        ]),
        launch_arguments={
            'use_sim_time': 'True',
            'params_file': nav2_params,
        }.items()
    )

    # Butler node (delayed to let Nav2 start)
    butler = TimerAction(
        period=5.0,
        actions=[
            Node(
                package='cafe_butler',
                executable='butler_node',
                name='butler_node',
                output='screen',
                parameters=[{'use_sim_time': True}]
            )
        ]
    )

    return LaunchDescription([
        tb3_model,
        gazebo,
        nav2,
        butler,
    ])
