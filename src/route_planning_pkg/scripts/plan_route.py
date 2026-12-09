#!/usr/bin/env python3
import argparse
from hashlib import sha256
import math
from pathlib import Path

import numpy as np
from PIL import Image
from scipy.ndimage import distance_transform_edt
import yaml

from grid_planning import (
    clearance_mask, smooth_soft_cost_clearance_dijkstra, soft_cost_clearance_dijkstra,
)


def plan_route(free, occupied, origin, resolution, settings):
    cells = []
    height, width = free.shape
    for label in ('start', 'goal'):
        x, y = (float(value) for value in settings[label])
        col = math.floor((x - origin[0]) / resolution)
        row = math.floor((y - origin[1]) / resolution)
        if not (0 <= col < width and 0 <= row < height and free[row, col]):
            raise ValueError(f'The {label} must be inside known free space.')
        cells.append((col, row))
    start, goal = cells
    if start == goal:
        raise ValueError('Start and goal must be in different map cells.')

    robot_width = float(settings['robot_width_m'])
    clearance = float(settings['clearance_m'])
    weight = float(settings['soft_cost_weight'])
    trim = float(settings['smoothing_trim_m'])
    inflation = float(settings['navfn']['inflation_radius'])
    decay = float(settings['navfn']['cost_scaling_factor'])
    if not all(map(math.isfinite, (robot_width, clearance, weight, trim, inflation, decay))):
        raise ValueError('Planner settings must be finite.')
    if robot_width <= 0 or trim <= 0 or min(clearance, weight, inflation, decay) < 0:
        raise ValueError('Robot width and smoothing trim must be positive. Other costs must be nonnegative.')

    safe = clearance_mask(free, resolution, robot_width, clearance)
    if not (safe[start[1], start[0]] and safe[goal[1], goal[0]]):
        raise ValueError('The start or goal cell is excluded by the configured clearance.')

    # Apply the Nav2 inflation cost formula to distances from occupied cells.
    costs = np.zeros(free.shape, dtype=np.uint8)
    if inflation > 0 and occupied.any():
        distances = distance_transform_edt(~occupied) * resolution
        radius = robot_width / 2
        near = distances <= math.ceil(inflation / resolution) * resolution
        costs[near] = 252 * np.exp(-decay * np.maximum(distances[near] - radius, 0))
    cells = soft_cost_clearance_dijkstra(safe, start, goal, costs, weight)
    if not cells:
        raise ValueError('No route satisfies the configured clearance.')
    smoothed = smooth_soft_cost_clearance_dijkstra(cells, safe, resolution, trim)
    return [[float(origin[0] + (x + 0.5) * resolution),
             float(origin[1] + (y + 0.5) * resolution)] for x, y in smoothed]


def main():
    parser = argparse.ArgumentParser(description='Plan a smoothed Dijkstra route from the saved maze.')
    parser.add_argument('--config', type=Path, default=Path('config.yaml'))
    args = parser.parse_args()
    try:
        config = args.config.expanduser().resolve()
        settings = yaml.safe_load(config.read_text())['route_planning']
        map_path = config.parent / settings['map']
        metadata = yaml.safe_load(map_path.read_text())
        ox, oy, yaw = metadata['origin']
        resolution = float(metadata['resolution'])
        if not math.isfinite(resolution) or resolution <= 0:
            raise ValueError('The map resolution must be positive and finite.')
        if yaw != 0 or metadata.get('mode', 'trinary') != 'trinary':
            raise ValueError('The saved map must be axis-aligned and trinary.')
        image_path = map_path.parent / metadata['image']
        with Image.open(image_path) as image:
            pixels = np.array(image.convert('L'))[::-1]
        bounds = settings.get('maze_bounds')
        if bounds is not None:
            min_x, min_y, max_x, max_y = map(float, bounds)
            if not all(map(math.isfinite, (min_x, min_y, max_x, max_y))) or not (
                    min_x < max_x and min_y < max_y):
                raise ValueError('maze_bounds must be finite and ordered [min_x, min_y, max_x, max_y].')
            h, w = pixels.shape
            x = ox + (np.arange(w) + 0.5) * resolution
            y = oy + (np.arange(h) + 0.5) * resolution
            inside = ((y >= min_y) & (y <= max_y))[:, None] & ((x >= min_x) & (x <= max_x))
            pixels[~inside] = 255 if metadata['negate'] else 0
        gray = pixels / 255.0
        occupancy = gray if metadata['negate'] else 1 - gray
        thresholds = settings['map_thresholds']
        free = occupancy < thresholds['free_thresh']
        occupied = occupancy > thresholds['occupied_thresh']
        points = plan_route(free, occupied, (ox, oy), resolution, settings)
        if bounds is not None:
            bounded_image = map_path.with_name('maze_bounded.png')
            Image.fromarray(pixels[::-1]).save(bounded_image)
            bounded_metadata = dict(metadata, image=bounded_image.name, maze_bounds=bounds)
            bounded_metadata.update(thresholds)
            map_path.with_name('maze_bounded.yaml').write_text(yaml.safe_dump(bounded_metadata))
        output = map_path.with_name('planned_route.yaml')
        output.write_text(yaml.safe_dump({
            'settings': settings,
            'map_digest': sha256(map_path.read_bytes() + image_path.read_bytes()).hexdigest(),
            'points': points,
        }))
    except (OSError, KeyError, TypeError, ValueError, yaml.YAMLError) as error:
        parser.error(str(error))
    length = sum(math.dist(a, b) for a, b in zip(points, points[1:]))
    print(f'Saved {len(points)} poses ({length:.2f} m) to {output}')
    print(f'Start {points[0]}, goal {points[-1]} in map (m).')


if __name__ == '__main__':
    main()
