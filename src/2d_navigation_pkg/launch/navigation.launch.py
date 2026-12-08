import math
from pathlib import Path
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.event_handlers import OnShutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
import yaml


def launch_navigation(context):
    config = Path(LaunchConfiguration('config').perform(context)).expanduser().resolve()
    project = yaml.safe_load(config.read_text())
    settings = project['navigation']
    override = LaunchConfiguration('map').perform(context)
    planning_thresholds = LaunchConfiguration('planning_thresholds').perform(context) == 'true'
    map_path = (Path(override).expanduser().resolve() if override
                else config.parent / 'maps' / '2D' / project['experiments']['exp_name'] / 'maze.yaml')
    actions = []
    if planning_thresholds:
        if not override:
            map_path = config.parent / project['route_planning']['map']
        metadata = yaml.safe_load(map_path.read_text())
        metadata['image'] = str(map_path.parent / Path(metadata['image']).expanduser())
        metadata.update(project['route_planning']['map_thresholds'])
        temporary = TemporaryDirectory(prefix='maze-navigation-')
        map_path = Path(temporary.name) / 'maze.yaml'
        map_path.write_text(yaml.safe_dump(metadata))
        actions.append(RegisterEventHandler(OnShutdown(
            on_shutdown=[OpaqueFunction(function=lambda _: temporary.cleanup())],
        )))
    rover_launch = Path(get_package_share_directory('ugv_nav')) / 'launch' / 'nav.launch.py'
    x, y, yaw = settings['initial_pose'][0], settings['initial_pose'][1], math.radians(settings['initial_pose'][2])
    return actions + [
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
        TimerAction(period=15.0, actions=[ExecuteProcess(cmd=[
            'ros2', 'topic', 'pub', '--times', '5', '-r', '1', '/initialpose',
            'geometry_msgs/msg/PoseWithCovarianceStamped',
            f"{{header: {{frame_id: map}}, pose: {{pose: {{position: {{x: {x}, y: {y}}}, "
            f"orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}}}, "
            f"covariance: [0.01,0,0,0,0,0, 0,0.01,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0, 0,0,0,0,0,0.02]}}}}",
        ])]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='config.yaml'),
        DeclareLaunchArgument('map', default_value='', description='Override the saved map YAML path'),
        DeclareLaunchArgument('planning_thresholds', default_value='false',
                              choices=['true', 'false'], description='Use the route planning map and thresholds'),
        OpaqueFunction(function=launch_navigation),
    ])
