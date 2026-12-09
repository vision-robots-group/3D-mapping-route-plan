#!/usr/bin/env python3
import argparse
from hashlib import sha256
import math
from pathlib import Path
import signal
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from nav2_msgs.action import FollowPath
from nav_msgs.msg import Path as PathMsg
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from rclpy.utilities import remove_ros_args
from tf2_ros import Buffer, TransformException, TransformListener
import yaml


def load_points(config):
    settings = yaml.safe_load(config.read_text())['route_planning']
    map_path = config.parent / settings['map']
    metadata = yaml.safe_load(map_path.read_text())
    image_path = map_path.parent / metadata['image']
    route_path = map_path.with_name('planned_route.yaml')
    if not route_path.is_file():
        raise ValueError('Run plan_route.py to generate the route first.')
    route = yaml.safe_load(route_path.read_text())
    digest = sha256(map_path.read_bytes() + image_path.read_bytes()).hexdigest()
    if route['settings'] != settings or route['map_digest'] != digest:
        raise ValueError('The map or planning settings changed. Run plan_route.py again.')
    points = []
    for coordinates in route['points']:
        x, y = map(float, coordinates)
        point = x, y
        if not all(map(math.isfinite, point)):
            raise ValueError('Saved route must contain finite coordinates.')
        if not points or math.dist(points[-1], point) > 1e-6:
            points.append(point)
    if len(points) < 2:
        raise ValueError('The route must contain at least two distinct points.')
    return points


def densify(points, spacing=0.025):
    # Regulated Pure Pursuit prunes the path to its closest pose and picks the carrot from the
    # remaining poses, so long straight segments stored as two endpoints must be resampled.
    dense = [points[0]]
    for start, end in zip(points, points[1:]):
        steps = max(1, math.ceil(math.dist(start, end) / spacing))
        dense.extend((start[0] + (end[0] - start[0]) * k / steps,
                      start[1] + (end[1] - start[1]) * k / steps) for k in range(1, steps + 1))
    return dense


def make_path(points, stamp):
    points = densify(points)
    path = PathMsg()
    path.header.frame_id = 'map'
    path.header.stamp = stamp
    for i, (x, y) in enumerate(points):
        start, end = points[i:i + 2] if i + 1 < len(points) else points[-2:]
        yaw = math.atan2(end[1] - start[1], end[0] - start[0])
        pose = PoseStamped(header=path.header)
        pose.pose.position.x, pose.pose.position.y = x, y
        pose.pose.orientation.z = math.sin(yaw / 2)
        pose.pose.orientation.w = math.cos(yaw / 2)
        path.poses.append(pose)
    return path


def set_start_pose(node, pose):
    publisher = node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
    deadline = time.monotonic() + 5.0
    while publisher.get_subscription_count() == 0 and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    message = PoseWithCovarianceStamped()
    message.header.frame_id = 'map'
    message.pose.pose.position.x, message.pose.pose.position.y = float(pose[0]), float(pose[1])
    message.pose.pose.orientation.z = math.sin(math.radians(pose[2]) / 2)
    message.pose.pose.orientation.w = math.cos(math.radians(pose[2]) / 2)
    message.pose.covariance[0] = message.pose.covariance[7] = 0.01
    message.pose.covariance[35] = 0.02
    for _ in range(3):
        message.header.stamp = node.get_clock().now().to_msg()
        publisher.publish(message)
        end = time.monotonic() + 0.5
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
    print(f'Set AMCL start pose to {pose}.', flush=True)


def check_start(node, start, tolerance):
    buffer = Buffer()
    listener = TransformListener(buffer, node)
    try:
        deadline = time.monotonic() + 8.0
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.2)
            try:
                transform = buffer.lookup_transform('map', 'base_footprint', Time())
            except TransformException:
                continue
            age = (node.get_clock().now() - Time.from_msg(transform.header.stamp)).nanoseconds / 1e9
            if not -1.0 <= age <= 2.0:
                continue
            position = transform.transform.translation
            error = math.dist(start, (position.x, position.y))
            if error > tolerance:
                raise RuntimeError(f'Rover is {error:.2f} m from the route start. Move it to the start and relocalize.')
            return
        raise RuntimeError('No fresh map-to-base_footprint transform. Check AMCL and system clocks.')
    finally:
        listener.unregister()


def follow(node, path, controller_id, goal_checker_id):
    client = ActionClient(node, FollowPath, '/follow_path')
    if not client.wait_for_server(timeout_sec=10.0):
        raise RuntimeError('No /follow_path action server. Check that the rover controller is active.')
    request = FollowPath.Goal(path=path, controller_id=controller_id, goal_checker_id=goal_checker_id)
    interrupted = False

    def request_stop(_signal, _frame):
        nonlocal interrupted
        interrupted = True

    previous_handler = signal.signal(signal.SIGINT, request_stop)
    try:
        pending = client.send_goal_async(request)
        while not pending.done() and not interrupted:
            rclpy.spin_once(node, timeout_sec=0.1)
        if interrupted and not pending.done():
            rclpy.spin_until_future_complete(node, pending, timeout_sec=3.0)
        if not pending.done():
            print('Goal acceptance was not confirmed. Check the rover immediately.')
            return 130
        goal = pending.result()
        if not goal.accepted:
            raise RuntimeError('Nav2 rejected the saved path.')
        print('Nav2 accepted the path. Press Ctrl+C to cancel.', flush=True)
        result = goal.get_result_async()
        while not result.done() and not interrupted:
            rclpy.spin_once(node, timeout_sec=0.1)
        if interrupted and not result.done():
            cancel = goal.cancel_goal_async()
            rclpy.spin_until_future_complete(node, cancel, timeout_sec=3.0)
            if cancel.done() and cancel.result().goals_canceling:
                print('Nav2 acknowledged cancellation.')
            else:
                print('Cancellation was not confirmed. Check the rover immediately.')
            return 130
        status = result.result().status
        if status != GoalStatus.STATUS_SUCCEEDED:
            raise RuntimeError(f'FollowPath ended with status {status}. Check the rover controller logs.')
        print('Nav2 reported success.')
        return 0
    finally:
        signal.signal(signal.SIGINT, previous_handler)


def main():
    parser = argparse.ArgumentParser(description='Preview or follow the saved smoothed Dijkstra route.')
    parser.add_argument('--config', type=Path, default=Path('config.yaml'))
    parser.add_argument('--execute', action='store_true', help='Send a live FollowPath goal')
    parser.add_argument('--start-tolerance', type=float, default=0.08, help='Maximum start position error (m)')
    parser.add_argument('--keep-pose', action='store_true', help='Do not reset AMCL to navigation.initial_pose')
    parser.add_argument('--controller-id', default='FollowPath')
    parser.add_argument('--goal-checker-id', default='')
    args = parser.parse_args(remove_ros_args()[1:])
    if not math.isfinite(args.start_tolerance) or args.start_tolerance <= 0:
        parser.error('--start-tolerance must be positive and finite.')
    try:
        points = load_points(args.config.expanduser().resolve())
    except (OSError, ValueError, KeyError, TypeError, yaml.YAMLError) as error:
        parser.error(str(error))

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('follow_path')
    try:
        if args.execute:
            if not args.keep_pose:
                set_start_pose(node, yaml.safe_load(args.config.read_text())['navigation']['initial_pose'])
            check_start(node, points[0], args.start_tolerance)
        path = make_path(points, node.get_clock().now().to_msg())
        publisher = node.create_publisher(PathMsg, '/planned_route', QoSProfile(
            depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        publisher.publish(path)
        print(f'{len(points)} poses from {points[0]} to {points[-1]} in map (m).', flush=True)
        if args.execute:
            return follow(node, path, args.controller_id, args.goal_checker_id)
        else:
            print('Preview on /planned_route. Press Ctrl+C to exit.', flush=True)
            rclpy.spin(node)
    except KeyboardInterrupt:
        return 130
    except RuntimeError as error:
        node.get_logger().error(str(error))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
