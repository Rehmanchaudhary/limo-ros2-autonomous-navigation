"""Simulation + SLAM + Nav2 in one command.

Mapping and navigation run together: slam_toolbox publishes the map and
the map->odom transform while Nav2 plans on the live costmaps, so goals
can be sent before a map is saved. For repeatable runs on a saved map,
launch simulation, then navigation with AMCL via nav2_bringup instead.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    navigation_share = get_package_share_directory('limo_navigation')

    def include(name):
        return IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(navigation_share, 'launch', name)))

    return LaunchDescription([
        include('simulation.launch.py'),
        # Give Gazebo time to spawn the robot before SLAM starts listening.
        TimerAction(period=5.0, actions=[include('slam.launch.py')]),
        TimerAction(period=8.0, actions=[include('navigation.launch.py')]),
    ])
