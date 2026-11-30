#!/usr/bin/env python3
import argparse
import csv
import math
from pathlib import Path

from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import OccupancyGrid, Path as PathMsg
from PIL import Image, ImageDraw, ImageOps
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.utilities import remove_ros_args
import yaml


class PathRecorder(Node):
    def __init__(self, settings, output):
        super().__init__('maze_path_recorder')
        self.output = output
        self.frame = settings['frame']
        self.grid = None
        self.plans = []
        self.trajectory = []
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(OccupancyGrid, settings['map_topic'], self.on_map, latched)
        self.create_subscription(PathMsg, settings['plan_topic'], self.on_plan, 10)
        self.create_subscription(PoseWithCovarianceStamped, settings['pose_topic'], self.on_pose, latched)

    def on_map(self, message):
        if message.header.frame_id == self.frame:
            self.grid = message

    def on_plan(self, message):
        if message.header.frame_id == self.frame and message.poses:
            points = [(pose.pose.position.x, pose.pose.position.y) for pose in message.poses]
            self.plans.append((self.timestamp(message), points))

    def on_pose(self, message):
        if message.header.frame_id == self.frame:
            point = message.pose.pose.position
            self.trajectory.append((self.timestamp(message), point.x, point.y))

    @staticmethod
    def timestamp(message):
        stamp = message.header.stamp
        return stamp.sec * 1_000_000_000 + stamp.nanosec

    def save(self):
        if self.grid is None or not self.plans:
            print('Opps.. map and Nav2 plan are required to save the run')
            return

        info = self.grid.info
        pixels = [205 if value < 0 else round(255 * (1 - value / 100)) for value in self.grid.data]
        grid = Image.frombytes('L', (info.width, info.height), bytes(pixels))
        scale = 2
        legend_height = 22
        size = (scale * info.width, scale * info.height)
        grid = ImageOps.flip(grid).resize(size, Image.NEAREST)
        image = Image.new('RGB', (max(size[0], 230), size[1] + legend_height), 'white')
        image.paste(grid, (0, legend_height))
        draw = ImageDraw.Draw(image)
        origin = info.origin.position
        q = info.origin.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        cosine, sine = math.cos(yaw), math.sin(yaw)

        def pixel(point):
            dx, dy = point[0] - origin.x, point[1] - origin.y
            x = (cosine * dx + sine * dy) / info.resolution
            y = (-sine * dx + cosine * dy) / info.resolution
            return scale * x, legend_height + scale * (info.height - y)

        def draw_path(points, color, width):
            coords = [pixel(point) for point in points]
            if len(coords) > 1:
                draw.line(coords, fill=color, width=width)
            elif coords:
                x, y = coords[0]
                draw.ellipse((x - 2, y - 2, x + 2, y + 2), fill=color)

        for _, points in self.plans:
            draw_path(points, '#2769b0', 2)
        draw_path([(x, y) for _, x, y in self.trajectory], '#b54110', 3)
        draw.text((8, 5), 'Nav2 plans', fill='#2769b0')
        draw.text((100, 5), 'AMCL trajectory', fill='#b54110')

        self.output.parent.mkdir(parents=True, exist_ok=True)
        image.save(self.output)
        csv_path = self.output.with_suffix('.csv')
        with csv_path.open('w', newline='') as file:
            writer = csv.writer(file)
            writer.writerow(['kind', 'plan_id', 'stamp_ns', 'x_m', 'y_m'])
            for plan_id, (stamp, points) in enumerate(self.plans):
                writer.writerows(('plan', plan_id, stamp, x, y) for x, y in points)
            writer.writerows(('amcl', '', stamp, x, y) for stamp, x, y in self.trajectory)
        print(f'Saved {self.output} and {csv_path}')


def main():
    parser = argparse.ArgumentParser(description='Record the rover path and localization estimates.')
    parser.add_argument('--config', type=Path, default=Path('config.yaml'))
    args = parser.parse_args(remove_ros_args()[1:])
    config = args.config.expanduser().resolve()
    project = yaml.safe_load(config.read_text())
    settings = project['navigation']['recorder']
    name = project['experiments']['exp_name']
    if not isinstance(name, str) or not name or Path(name).name != name or name in ('.', '..'):
        parser.error('experiments.exp_name must be a single folder name.')
    output = config.parent / 'maps' / '2D' / name / 'maze_path.png'

    rclpy.init()
    node = PathRecorder(settings, output)
    try:
        print(f"Recording {settings['plan_topic']} and {settings['pose_topic']}. Press Ctrl+C to save.")
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        node.save()
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
