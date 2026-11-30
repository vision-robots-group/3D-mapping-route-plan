from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import yaml


def launch_navigation(context):
    config = Path(LaunchConfiguration('config').perform(context)).expanduser().resolve()
    project = yaml.safe_load(config.read_text())
    settings = project['navigation']
    override = LaunchConfiguration('map').perform(context)
    map_path = (Path(override).expanduser().resolve() if override
                else config.parent / 'maps' / '2D' / project['experiments']['exp_name'] / 'maze.yaml')
    rover_launch = Path(get_package_share_directory('ugv_nav')) / 'launch' / 'nav.launch.py'
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(rover_launch)),
            launch_arguments={
                'map': str(map_path),
                'use_localization': settings['use_localization'],
                'use_localplan': settings['use_localplan'],
                'use_sim_time': str(settings['use_sim_time']).lower(),
                'use_rviz': str(settings['use_rviz']).lower(),
            }.items(),
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='config.yaml'),
        DeclareLaunchArgument('map', default_value='', description='Override the saved map YAML path'),
        OpaqueFunction(function=launch_navigation),
    ])
