# Copyright 2021 Debby Nirwan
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
"""Launch Webots with the e-puck, the mappers, and optionally RViz."""

import os
from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    epuck_dir = get_package_share_directory('webots_ros2_epuck')
    rviz_config = os.path.join(get_package_share_directory('mapping_controller'),
                               'resource', 'configs.rviz')

    use_sim_time = {'use_sim_time': LaunchConfiguration('use_sim_time')}
    fill_map = {'fill_map': LaunchConfiguration('fill_map')}

    # Webots, it also starts the simple mapper and the navigation
    webots_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(epuck_dir, 'launch', 'robot_launch.py')
        ),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'use_sim_time': LaunchConfiguration('use_sim_time'),
            'mapper': LaunchConfiguration('mapper'),
            'fill_map': LaunchConfiguration('fill_map'),
            'nav': LaunchConfiguration('nav'),
            # Launch arguments are inherited, without this webots_ros2_epuck
            # would open a second RViz, which doesn't show the probability map.
            'rviz': 'false',
        }.items()
    )

    return LaunchDescription([
        DeclareLaunchArgument('probability', default_value='false',
                              description='Create the probability map'),
        DeclareLaunchArgument('mapper', default_value='false',
                              description='Create the simple map of webots_ros2_epuck'),
        DeclareLaunchArgument('mapping_time', default_value='5',
                              description='Time for the robot to bounce, in minutes'),
        DeclareLaunchArgument('path', default_value=str(Path.home()),
                              description='Existing directory to save the maps to'),
        DeclareLaunchArgument('rviz', default_value='false',
                              description='Open RViz'),
        DeclareLaunchArgument('nav', default_value='false',
                              description='Start Navigation2, if it is installed'),
        DeclareLaunchArgument('fill_map', default_value='true',
                              description='Update the maps with the scan readings'),
        DeclareLaunchArgument('use_sim_time', default_value='true',
                              description='Use the clock of the simulator'),
        DeclareLaunchArgument('world', default_value='epuck_world.wbt',
                              description='World file of webots_ros2_epuck'),
        # Must come before webots_launch, which sets rviz to false
        Node(
            package='rviz2',
            executable='rviz2',
            output='log',
            arguments=['--display-config=' + rviz_config],
            parameters=[use_sim_time],
            condition=IfCondition(LaunchConfiguration('rviz'))
        ),
        webots_launch,
        Node(
            package='mapping_controller',
            executable='random_bounce',
            output='log',
            parameters=[use_sim_time]
        ),
        Node(
            package='mapping_controller',
            executable='mission_controller',
            output='screen',
            parameters=[use_sim_time,
                        {'use_probability': LaunchConfiguration('probability'),
                         'mapping_time': LaunchConfiguration('mapping_time'),
                         'mapper': LaunchConfiguration('mapper'),
                         'path': LaunchConfiguration('path')}]
        ),
        Node(
            package='mapping_controller',
            executable='probability_mapper',
            output='log',
            parameters=[use_sim_time, fill_map],
            condition=IfCondition(LaunchConfiguration('probability'))
        ),
    ])
