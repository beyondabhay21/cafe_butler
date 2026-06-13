#!/usr/bin/env python3
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (IncludeLaunchDescription, SetEnvironmentVariable,
                             TimerAction, DeclareLaunchArgument, ExecuteProcess)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg          = get_package_share_directory('cafe_butler')
    tb3_gazebo   = get_package_share_directory('turtlebot3_gazebo')
    nav2_bringup = get_package_share_directory('nav2_bringup')

    world_file  = os.path.join(pkg, 'worlds', 'cafe.world')
    nav2_params = os.path.join(pkg, 'config', 'nav2_params.yaml')
    map_file    = os.path.join(pkg, 'maps', 'cafe_map.yaml')

    urdf_file = os.path.join(tb3_gazebo, 'urdf', 'turtlebot3_burger.urdf')
    with open(urdf_file, 'r') as f:
        robot_desc = f.read()

    return LaunchDescription([
        SetEnvironmentVariable('TURTLEBOT3_MODEL', 'burger'),

        # 1. Gazebo
        ExecuteProcess(
            cmd=['gazebo', '--verbose', world_file,
                 '-s', 'libgazebo_ros_init.so',
                 '-s', 'libgazebo_ros_factory.so'],
            output='screen'
        ),

        # 2. Robot state publisher
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': robot_desc, 'use_sim_time': True}]
        ),

        # 3. Spawn robot at t=5
        TimerAction(period=5.0, actions=[
            Node(
                package='gazebo_ros',
                executable='spawn_entity.py',
                name='spawn_turtlebot',
                arguments=['-entity', 'burger',
                           '-file', os.path.join(tb3_gazebo, 'models',
                                                 'turtlebot3_burger', 'model.sdf'),
                           '-x', '0.0', '-y', '0.0', '-z', '0.01'],
                output='screen'
            )
        ]),

        # 4. Nav2 localization only (AMCL + map server) at t=8
        TimerAction(period=8.0, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav2_bringup, 'launch', 'localization_launch.py')),
                launch_arguments={
                    'use_sim_time': 'True',
                    'params_file':  nav2_params,
                    'map':          map_file,
                }.items(),
            )
        ]),

        # 5. Nav2 navigation (bt_navigator, planners etc) at t=15
        TimerAction(period=15.0, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(nav2_bringup, 'launch', 'navigation_launch.py')),
                launch_arguments={
                    'use_sim_time': 'True',
                    'params_file':  nav2_params,
                }.items(),
            )
        ]),

        # 6. Butler node at t=25
        TimerAction(period=25.0, actions=[
            Node(
                package='cafe_butler',
                executable='butler_node',
                name='butler_node',
                output='screen',
                parameters=[{'use_sim_time': True}],
            )
        ]),
    ])
