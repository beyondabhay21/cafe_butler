#!/usr/bin/env python3
"""Launch SLAM to generate map of cafe world."""

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():

    tb3_gazebo = get_package_share_directory('turtlebot3_gazebo')
    pkg = get_package_share_directory('cafe_butler')
    world_file = os.path.join(pkg, 'worlds', 'cafe.world')

    tb3_model = SetEnvironmentVariable('TURTLEBOT3_MODEL', 'burger')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(tb3_gazebo, 'launch', 'turtlebot3_world.launch.py')
        ]),
        launch_arguments={'world': world_file}.items()
    )

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource([
            os.path.join(
                get_package_share_directory('turtlebot3_navigation2'),
                'launch', 'slam.launch.py'
            )
        ]),
        launch_arguments={'use_sim_time': 'True'}.items()
    )

    return LaunchDescription([tb3_model, gazebo, slam])
