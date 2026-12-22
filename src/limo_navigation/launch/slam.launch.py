"""Online asynchronous SLAM mapping with slam_toolbox."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    navigation_share = get_package_share_directory('limo_navigation')
    slam_share = get_package_share_directory('slam_toolbox')
    default_params = os.path.join(
        navigation_share, 'config', 'slam_toolbox.yaml')

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('slam_params_file',
                              default_value=default_params),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                slam_share, 'launch', 'online_async_launch.py')),
            launch_arguments={
                'use_sim_time': LaunchConfiguration('use_sim_time'),
                'slam_params_file': LaunchConfiguration('slam_params_file'),
            }.items(),
        ),
    ])
