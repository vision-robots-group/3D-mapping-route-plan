from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    slam_config = (Path(get_package_share_directory('slam_toolbox'))/'config'/'mapper_params_online_async.yaml')
    return LaunchDescription([
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[str(slam_config), {
                'use_sim_time': True,
                'scan_topic': '/scan',
                'odom_frame': 'odom',
                'base_frame': 'base_footprint',
                'transform_publish_period': 0.0,
            }],
        ),
    ])
