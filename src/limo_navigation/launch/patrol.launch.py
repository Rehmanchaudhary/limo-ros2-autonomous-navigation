"""Waypoint patrol on top of a running Nav2 stack."""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'waypoints',
            default_value='dock,0.0,0.0,0; north,2.0,1.5,90; '
                          'east,3.5,-1.0,180; south,1.0,-2.0,-90',
            description='Semicolon-separated name,x,y,yaw_deg goals'),
        DeclareLaunchArgument('loop', default_value='true'),
        Node(
            package='limo_navigation',
            executable='waypoint_patrol',
            parameters=[{
                'use_sim_time': True,
                'waypoints': LaunchConfiguration('waypoints'),
                'loop': LaunchConfiguration('loop'),
            }],
            output='screen',
        ),
    ])
