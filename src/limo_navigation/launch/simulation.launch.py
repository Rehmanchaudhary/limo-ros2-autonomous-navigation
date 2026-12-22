"""Launch Gazebo with the LIMO robot in the indoor test world."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    description_share = get_package_share_directory('limo_description')
    navigation_share = get_package_share_directory('limo_navigation')
    gazebo_share = get_package_share_directory('gazebo_ros')

    urdf_path = os.path.join(description_share, 'urdf', 'limo.urdf.xacro')
    robot_description = xacro.process_file(urdf_path).toxml()
    default_world = os.path.join(
        navigation_share, 'worlds', 'indoor_room.world')

    world_arg = DeclareLaunchArgument(
        'world', default_value=default_world,
        description='Gazebo world file')
    gui_arg = DeclareLaunchArgument(
        'gui', default_value='true',
        description='Start the Gazebo GUI client')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(gazebo_share, 'launch', 'gazebo.launch.py')),
        launch_arguments={
            'world': LaunchConfiguration('world'),
            'gui': LaunchConfiguration('gui'),
        }.items(),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True,
        }],
    )

    spawn_robot = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        arguments=[
            '-topic', 'robot_description',
            '-entity', 'limo',
            '-x', '0.0', '-y', '0.0', '-z', '0.05',
        ],
        output='screen',
    )

    safety_monitor = Node(
        package='limo_navigation',
        executable='safety_monitor',
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    return LaunchDescription([
        world_arg,
        gui_arg,
        gazebo,
        robot_state_publisher,
        spawn_robot,
        safety_monitor,
    ])
