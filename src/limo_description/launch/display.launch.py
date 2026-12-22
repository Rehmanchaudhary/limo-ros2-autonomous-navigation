"""Display the LIMO model in RViz with joint sliders."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    description_share = get_package_share_directory('limo_description')
    urdf_path = os.path.join(description_share, 'urdf', 'limo.urdf.xacro')
    robot_description = xacro.process_file(urdf_path).toxml()
    rviz_config = os.path.join(description_share, 'rviz', 'display.rviz')

    return LaunchDescription([
        Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            parameters=[{'robot_description': robot_description}],
        ),
        Node(
            package='joint_state_publisher_gui',
            executable='joint_state_publisher_gui',
        ),
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', rviz_config],
        ),
    ])
