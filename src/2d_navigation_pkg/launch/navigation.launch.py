from pathlib import Path

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    rover_launch = Path(get_package_share_directory('ugv_nav')) / 'launch' / 'nav.launch.py'
    return LaunchDescription([
        DeclareLaunchArgument('map', description='Absolute path to the saved map YAML'),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(rover_launch)),
            launch_arguments={
                'map': LaunchConfiguration('map'),
                'use_localization': 'amcl',
                'use_localplan': 'dwa',
                'use_sim_time': 'false',
                'use_rviz': 'false',
            }.items(),
        ),
    ])
