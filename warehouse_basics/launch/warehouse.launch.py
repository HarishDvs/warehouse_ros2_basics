"""Start the pretend robot and the dispatcher, both reading config/warehouse.yaml."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(
        get_package_share_directory('warehouse_basics'), 'config', 'warehouse.yaml')

    return LaunchDescription([
        Node(
            package='warehouse_basics',
            executable='amr_node',
            name='amr_node',
            parameters=[params],
            output='screen',
        ),
        Node(
            package='warehouse_basics',
            executable='task_dispatcher',
            name='task_dispatcher',
            parameters=[params],
            output='screen',
        ),
    ])
