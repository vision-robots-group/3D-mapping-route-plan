from pathlib import Path
from tempfile import TemporaryDirectory

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, RegisterEventHandler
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
    planning = project['route_planning']
    bounds = planning.get('maze_bounds') if planning_thresholds else None
    map_path = (Path(override).expanduser().resolve() if override
                else config.parent / 'maps' / '2D' / project['experiments']['exp_name'] / 'maze.yaml')
    temporary = TemporaryDirectory(prefix='maze-navigation-')
    actions = [RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=lambda _: temporary.cleanup())]))]
    if planning_thresholds:
        if not override:
            map_path = config.parent / planning['map']
            if bounds is not None:
                map_path = map_path.with_name('maze_bounded.yaml')
                if not map_path.is_file():
                    raise FileNotFoundError('Copy maze_bounded.yaml and maze_bounded.png from plan_route.py.')
        metadata = yaml.safe_load(map_path.read_text())
        if bounds is not None and metadata.get('maze_bounds') != bounds:
            raise ValueError('The map bounds changed. Run plan_route.py and copy the new bounded map.')
        metadata['image'] = str(map_path.parent / Path(metadata['image']).expanduser())
        metadata.update(planning['map_thresholds'])
        map_path = Path(temporary.name) / 'maze.yaml'
        map_path.write_text(yaml.safe_dump(metadata))

    # Nav2 settings from the repo, with the speeds from config.yaml.
    # On the rover the launch file is copied next to nav2_params.yaml. In the repo it is under params/.
    here = Path(__file__).resolve().parent
    params_source = next((p for p in (here / 'nav2_params.yaml', here.parent / 'params' / 'nav2_params.yaml')
                          if p.is_file()), None)
    if params_source is None:
        raise FileNotFoundError(f'nav2_params.yaml not found beside {here} or in {here.parent / "params"}')
    print(f'Using Nav2 parameters from {params_source}', flush=True)
    params = yaml.safe_load(params_source.read_text())
    if bounds is not None:
        local = params['local_costmap']['local_costmap']['ros__parameters']
        local['plugins'] = ['obstacle_layer', 'static_layer', 'inflation_layer']
        local['use_maximum'] = True
        local['static_layer']['map_topic'] = '/map'
        local['robot_radius'] = float(planning['robot_width_m']) / 2
    linear, angular = float(settings['speed']['linear']), float(settings['speed']['angular'])
    follow = params['controller_server']['ros__parameters']['FollowPath']
    follow['desired_linear_vel'] = linear
    follow['rotate_to_heading_angular_vel'] = angular
    smoother = params['velocity_smoother']['ros__parameters']
    smoother['max_velocity'] = [linear, 0.0, angular]
    smoother['min_velocity'] = [-linear, 0.0, -angular]
    params_path = Path(temporary.name) / 'nav2_params.yaml'
    params_path.write_text(yaml.safe_dump(params))

    use_sim_time = str(settings['use_sim_time']).lower()
    share = get_package_share_directory
    return actions + [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(Path(share('ugv_bringup')) / 'launch' / 'bringup_lidar.launch.py')),
            launch_arguments={'use_rviz': str(settings['use_rviz']).lower(), 'rviz_config': 'nav_2d'}.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(str(Path(share('nav2_bringup')) / 'launch' / 'bringup_launch.py')),
            launch_arguments={'map': str(map_path), 'params_file': str(params_path),
                              'use_sim_time': use_sim_time}.items(),
        ),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            str(Path(share('robot_pose_publisher')) / 'launch' / 'robot_pose_publisher_launch.py'))),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value='config.yaml'),
        DeclareLaunchArgument('map', default_value='', description='Override the saved map YAML path'),
        DeclareLaunchArgument('planning_thresholds', default_value='false',
                              choices=['true', 'false'], description='Use the route planning map and thresholds'),
        OpaqueFunction(function=launch_navigation),
    ])
