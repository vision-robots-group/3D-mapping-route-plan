from pathlib import Path
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml


def launch_planners(context):
    config = Path(LaunchConfiguration('config').perform(context)).expanduser().resolve()
    project = yaml.safe_load(config.read_text())
    settings = project['route_planning']
    override = LaunchConfiguration('map').perform(context)
    source_map = (Path(override).expanduser().resolve() if override
                  else config.parent / 'maps' / '2D' / project['experiments']['exp_name'] / 'maze.yaml')
    map_metadata = yaml.safe_load(source_map.read_text())
    map_metadata['image'] = str(source_map.parent / Path(map_metadata['image']).expanduser())
    map_metadata.update(settings['map_thresholds'])

    template = Path(get_package_share_directory('route_planning_pkg')) / 'config' / 'navfn.yaml'
    parameters = yaml.safe_load(template.read_text())
    navfn = settings['navfn']
    parameters['planner_server']['ros__parameters']['GridBased']['tolerance'] = float(navfn['goal_tolerance'])
    costmap = parameters['global_costmap']['global_costmap']['ros__parameters']
    costmap['robot_radius'] = float(settings['robot_width_m']) / 2
    costmap['inflation_layer'].update({
        'inflation_radius': float(navfn['inflation_radius']),
        'cost_scaling_factor': float(navfn['cost_scaling_factor']),
    })

    temporary = TemporaryDirectory(prefix='maze-planning-')
    map_yaml = Path(temporary.name) / 'map.yaml'
    params_yaml = Path(temporary.name) / 'navfn.yaml'
    map_yaml.write_text(yaml.safe_dump(map_metadata))
    params_yaml.write_text(yaml.safe_dump(parameters))
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=lambda _: temporary.cleanup())])),
        Node(
            package='nav2_map_server', executable='map_server', name='map_server', output='screen',
            parameters=[{'yaml_filename': str(map_yaml)}],
        ),
        Node(
            package='nav2_planner', executable='planner_server', name='planner_server', output='screen',
            parameters=[str(params_yaml)],
        ),
        Node(
            package='tf2_ros', executable='static_transform_publisher',
            arguments=['--frame-id', 'map', '--child-frame-id', 'base_footprint'],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='config.yaml'),
        DeclareLaunchArgument('map', default_value='', description='Override the saved map YAML path'),
        OpaqueFunction(function=launch_planners),
    ])
