from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def launch_mapper(context):
    config = Path(LaunchConfiguration('config').perform(context)).expanduser()
    settings = yaml.safe_load(config.read_text())['mapping']['slam_toolbox']
    slam_config = Path(get_package_share_directory('slam_toolbox')) / 'config' / 'mapper_params_online_async.yaml'
    return [
        Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[str(slam_config), settings],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='config.yaml'),
        OpaqueFunction(function=launch_mapper),
    ])
