#!/usr/bin/env python3
import argparse
import csv
import heapq
import math
from pathlib import Path
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from nav2_msgs.action import ComputePathToPose
from nav2_msgs.srv import GetCostmap
from nav_msgs.msg import OccupancyGrid
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.utilities import remove_ros_args
from scipy.ndimage import binary_dilation
import yaml


def dijkstra(free, start, goal, entry_costs=None):
    if not free[start[1], start[0]] or not free[goal[1], goal[0]]:
        return []

    height, width = free.shape
    distances = {start: 0}
    previous = {}
    queue = [(0, start)]

    while queue:
        distance, cell = heapq.heappop(queue)
        if distance != distances[cell]:
            continue
        if cell == goal:
            path = [goal]
            while path[-1] != start:
                path.append(previous[path[-1]])
            return path[::-1]

        x, y = cell
        for nx, ny in ((x - 1, y), (x + 1, y), (x, y - 1), (x, y + 1)):
            if not (0 <= nx < width and 0 <= ny < height and free[ny, nx]):
                continue
            neighbour = (nx, ny)
            step_cost = 1 if entry_costs is None else entry_costs[ny, nx]
            candidate = distance + step_cost
            if candidate < distances.get(neighbour, math.inf):
                distances[neighbour] = candidate
                previous[neighbour] = cell
                heapq.heappush(queue, (candidate, neighbour))
    return []


def clearance_dijkstra(free, start, goal, resolution, robot_width_m, clearance_m):
    # we take the free cells, check in which cells the robot cannot fit and remove them
    clearance = robot_width_m / 2 + clearance_m
    radius_cells = math.ceil(clearance / resolution + 0.5)
    offsets = np.arange(-radius_cells, radius_cells + 1)
    
    # a blocked cell is a square extending half a cell from its centre
    edge_distances = np.maximum(np.abs(offsets) - 0.5, 0) * resolution
    footprint = np.hypot(edge_distances[:, None], edge_distances[None, :]) <= clearance
    safe_free = ~binary_dilation(~free, structure=footprint, border_value=1)
    return dijkstra(safe_free, start, goal), safe_free


def soft_cost_clearance_dijkstra(safe_free, start, goal, costmap, weight):
    # soft cost let us measure whether a small increase in route length buys more clearance
    entry_costs = 1 + weight * (np.minimum(costmap, 252) / 252)
    return dijkstra(safe_free, start, goal, entry_costs)


def smooth_soft_cost_clearance_dijkstra(cells, safe_free, resolution, trim_m):
    if len(cells) < 3:
        return cells

    def clear_segment(start, end):
        delta = end - start
        crossings = [0.0, 1.0]
        for a, b, step in zip(start + 0.5, end + 0.5, delta):
            if step:
                boundaries = np.arange(math.floor(min(a, b)) + 1, math.ceil(max(a, b)))
                crossings.extend((boundaries - a) / step)
        cuts = np.sort(crossings)
        midpoints = (cuts[:-1] + cuts[1:]) / 2
        x, y = np.floor(start + midpoints[:, None] * delta + 0.5).astype(int).T
        return safe_free[y, x].all()

    def simplify(points):
        if len(points) <= 2:
            return points
        delta = points[-1] - points[0]
        offsets = points[1:-1] - points[0]
        along = np.clip(offsets @ delta / (delta @ delta), 0, 1)
        deviations = np.linalg.norm(offsets - along[:, None] * delta, axis=1)
        split = int(deviations.argmax()) + 1
        if deviations[split - 1] <= trim_m / resolution and clear_segment(points[0], points[-1]):
            return points[[0, -1]]
        return np.concatenate((simplify(points[:split + 1])[:-1], simplify(points[split:])))

    points = np.asarray(cells, dtype=float)
    # Collapse grid staircases before rounding the remaining, larger bends.
    corners = simplify(points)
    smooth = [tuple(corners[0])]
    t = np.linspace(0, 1, 17)[:, None]
    for before, corner, after in zip(corners, corners[1:], corners[2:]):
        incoming, outgoing = corner - before, after - corner
        length_in, length_out = np.linalg.norm(incoming), np.linalg.norm(outgoing)
        incoming /= length_in
        outgoing /= length_out
        trim = min(trim_m / resolution, length_in / 2, length_out / 2)
        while True:
            entry, exit = corner - trim * incoming, corner + trim * outgoing
            curve = (1 - t)**2 * entry + 2 * t * (1 - t) * corner + t**2 * exit
            if all(clear_segment(a, b) for a, b in zip(curve, curve[1:])):
                break
            trim /= 2
        smooth.extend(map(tuple, curve))
    smooth.append(tuple(corners[-1]))
    return smooth


def wait_for_result(node, future):
    rclpy.spin_until_future_complete(node, future, timeout_sec=15.0)
    if not future.done():
        raise RuntimeError('Timed out waiting for Nav2')
    return future.result()


def plan_with_navfn(node, start, goal):
    def pose(point):
        stamped = PoseStamped()
        stamped.header.frame_id = 'map'
        stamped.header.stamp = node.get_clock().now().to_msg()
        stamped.pose.position.x, stamped.pose.position.y = point
        stamped.pose.orientation.w = 1.0
        return stamped

    client = ActionClient(node, ComputePathToPose, '/compute_path_to_pose')
    if not client.wait_for_server(timeout_sec=10.0):
        raise RuntimeError('Nav2 planning action is unavailable')
    request = ComputePathToPose.Goal(start=pose(start), goal=pose(goal),
                                    use_start=True, planner_id='GridBased')
    handle = wait_for_result(node, client.send_goal_async(request))
    if not handle.accepted:
        return []
    result = wait_for_result(node, handle.get_result_async())
    if result.status != GoalStatus.STATUS_SUCCEEDED:
        return []
    return [(p.pose.position.x, p.pose.position.y) for p in result.result.path.poses]


def evaluate(path, costmap, origin, resolution):
    if not path:
        return None, None, None

    length = sum(math.dist(a, b) for a, b in zip(path, path[1:]))
    score = 0.0
    blocked = 0.0
    height, width = costmap.shape

    def cost_at(x, y):
        col = math.floor((x - origin[0]) / resolution)
        row = math.floor((y - origin[1]) / resolution)
        return int(costmap[row, col]) if 0 <= row < height and 0 <= col < width else 255

    for (ax, ay), (bx, by) in zip(path, path[1:]):
        metres = math.hypot(bx - ax, by - ay)
        count = max(1, math.ceil(metres / (resolution / 2)))
        step = metres / count
        for i in range(count):
            fraction = (i + 0.5) / count
            cost = cost_at(ax + fraction * (bx - ax), ay + fraction * (by - ay))
            if cost >= 253:
                blocked += step
            else:
                score += step * (1 + cost / 252)
    invalid = blocked > 0 or cost_at(*path[0]) >= 253 or cost_at(*path[-1]) >= 253
    return length, math.inf if invalid else score, blocked


def max_heading_change(path):
    if not path:
        return None
    
    steps = np.diff(np.asarray(path), axis=0)
    lengths = np.linalg.norm(steps, axis=1)
    valid = lengths > 1e-6
    
    if np.count_nonzero(valid) < 2:
        return 0.0
    
    directions = steps[valid] / lengths[valid, None]
    cosines = np.sum(directions[:-1] * directions[1:], axis=1)
    
    return math.degrees(math.acos(float(np.clip(cosines.min(), -1, 1))))


def plot(output, occupancy, safe_free, costmap, paths, scores, start, goal, origin, resolution):
    height, width = occupancy.shape
    ox, oy = origin
    extent = (ox, ox + width * resolution, oy, oy + height * resolution)
    free = occupancy == 0
    grayscale = np.where(free, 255, np.where(occupancy < 0, 221, 45)).astype(np.uint8)
    base = np.repeat(grayscale[:, :, None], 3, axis=2)
    inflated = free & (costmap > 0) & (costmap <= 252)
    strength = costmap[inflated, None] / 252
    inflation_colors = 255 - strength * np.array([3, 54, 95])
    excluded = free & ~safe_free
    clearance_color = (241, 229, 174)

    figure = Figure(figsize=(17, 12))
    FigureCanvasAgg(figure)
    panels = figure.subplots(2, 3, sharex=True, sharey=True)
    figure.subplots_adjust(left=0.075, right=0.98, top=0.93, bottom=0.14, wspace=0.10, hspace=0.18)
    figure.suptitle('Maze route comparison', fontsize=23, fontweight='bold')
    styles = {
        'dijkstra': ('Plain Dijkstra', '#965100'),
        'clearance_dijkstra': ('Clearance Dijkstra', '#08783d'),
        'soft_cost_clearance_dijkstra': ('Soft-cost clearance Dijkstra', '#1458b0'),
        'smooth_soft_cost_clearance_dijkstra': ('Smoothed soft-cost Dijkstra', '#cd245c'),
        'navfn': ('NavFn Dijkstra', '#683293'),
    }
    points = np.asarray([start, goal, *(point for path in paths.values() for point in path)])
    low, high = points.min(axis=0) - 0.8, points.max(axis=0) + 0.8
    
    for axes, name in zip(panels.flat, (*styles, None)):
        pixels = base.copy()
        if name in ('soft_cost_clearance_dijkstra', 'smooth_soft_cost_clearance_dijkstra', 'navfn'):
            pixels[inflated] = inflation_colors
        if name in ('clearance_dijkstra', 'soft_cost_clearance_dijkstra', 'smooth_soft_cost_clearance_dijkstra'):
            pixels[excluded] = clearance_color
        axes.imshow(pixels, extent=extent, origin='lower', interpolation='nearest')
        title = 'All routes'
        if name:
            score = scores[name]
            cost = 'N/A' if score is None else '∞' if math.isinf(score) else f'{score:.2f}'
            title = f'{styles[name][0]} | cost = {cost}'
        axes.set_title(title, fontsize=15, fontweight='bold', wrap=True)
        axes.set_xlim(max(extent[0], low[0]), min(extent[1], high[0]))
        axes.set_ylim(max(extent[2], low[1]), min(extent[3], high[1]))
        
        for planner in ([name] if name else styles):
            path = paths[planner]
            if path:
                axes.plot(*zip(*path), color=styles[planner][1], linewidth=2,
                          alpha=1 if name else 0.8, solid_capstyle='round')
            elif name:
                axes.text(0.5, 0.92, 'No route', transform=axes.transAxes, ha='center')
        axes.scatter(*start, color='black', edgecolors='white', marker='o', zorder=4)
        axes.scatter(*goal, color='black', edgecolors='white', marker='X', zorder=4)
    
    for axes in panels[-1]:
        axes.set_xlabel('Map x (m)')
    for axes in panels[:, 0]:
        axes.set_ylabel('Map y (m)')

    handles = [Line2D([], [], color=color, linewidth=2, label=label) for label, color in styles.values()]
    handles.extend([Line2D([], [], color='black', marker='o', linestyle='none', label='Start'),
                    Line2D([], [], color='black', marker='X', linestyle='none', label='Goal'),
                    Patch(color='#ddd', label='Unknown'),
                    Patch(color='#fcc9a0', label='Inflation cost'),
                    Patch(color='#f1e5ae', label='Excluded by clearance')])
    figure.legend(handles=handles, loc='lower center', ncol=5, frameon=False,
                  bbox_to_anchor=(0.5, 0.025), prop={'size': 12, 'weight': 'bold'})
    figure.savefig(output, dpi=240)


def main():
    parser = argparse.ArgumentParser(description='Compare four versions of grid Dijkstra with NavFn.')
    parser.add_argument('--config', type=Path, default=Path('config.yaml'))
    parser.add_argument('--start', type=float, nargs=2, metavar=('X', 'Y'))
    parser.add_argument('--goal', type=float, nargs=2, metavar=('X', 'Y'))
    args = parser.parse_args(remove_ros_args()[1:])
    config = args.config.expanduser().resolve()
    config_text = config.read_text()
    project = yaml.safe_load(config_text)
    settings = project['route_planning']
    start = tuple(map(float, args.start or settings['start']))
    goal = tuple(map(float, args.goal or settings['goal']))
    if len(start) != 2 or len(goal) != 2:
        parser.error('Start and goal must each have two coordinates in metres.')
    width = float(settings['robot_width_m'])
    clearance = float(settings['clearance_m'])
    if not (math.isfinite(width) and math.isfinite(clearance) and width > 0 and clearance >= 0):
        parser.error('robot_width_m must be positive and clearance_m must be nonnegative and finite.')
    weight = float(settings['soft_cost_weight'])
    trim_m = float(settings['smoothing_trim_m'])
    if not (math.isfinite(weight) and math.isfinite(trim_m) and weight >= 0 and trim_m > 0):
        parser.error('soft_cost_weight must be nonnegative and smoothing_trim_m must be positive and finite.')
    name = project['experiments']['exp_name']
    if not isinstance(name, str) or not name or Path(name).name != name or name in ('.', '..'):
        parser.error('experiments.exp_name must be a single folder name.')
    output_dir = config.parent / 'maps' / '2D' / name

    rclpy.init()
    node = rclpy.create_node('route_comparison')
    
    
    try:
        maps = []
        node.create_subscription(OccupancyGrid, '/map', maps.append,
                                 QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        deadline = time.monotonic() + 10.0
        while not maps and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.25)
        if not maps:
            raise RuntimeError('No occupancy grid received. Activate map_server first.')
        grid = maps[0]
        size = (grid.info.height, grid.info.width)
        origin = (grid.info.origin.position.x, grid.info.origin.position.y)
        resolution = grid.info.resolution
        orientation = grid.info.origin.orientation
        if any((orientation.x, orientation.y, orientation.z)):
            raise RuntimeError('This comparison expects an axis-aligned map.')
        occupancy = np.asarray(grid.data).reshape(size)

        def cell(point):
            x, y = (math.floor((p - o) / resolution) for p, o in zip(point, origin))
            if not (0 <= y < size[0] and 0 <= x < size[1] and occupancy[y, x] == 0):
                raise ValueError(f'{point} must be in known free space.')
            return x, y

        def world_centres(cells):
            return [(origin[0] + (x + 0.5) * resolution, origin[1] + (y + 0.5) * resolution)
                    for x, y in cells]

        free = occupancy == 0
        start_cell, goal_cell = cell(start), cell(goal)
        cells = dijkstra(free, start_cell, goal_cell)
        baseline = [start, *world_centres(cells), goal] if cells else []
        if len(cells) == 1:
            baseline = [start, goal]
        clearance_cells, safe_free = clearance_dijkstra(free, start_cell, goal_cell, resolution, width, clearance)
        for label, (x, y) in (('start', start_cell), ('goal', goal_cell)):
            if not safe_free[y, x]:
                print(f'Clearance mask excludes the {label} cell.')

        client = node.create_client(GetCostmap, '/global_costmap/get_costmap')
        if not client.wait_for_service(timeout_sec=10.0):
            raise RuntimeError('The global costmap service is unavailable.')
        costmap = wait_for_result(node, client.call_async(GetCostmap.Request())).map
        meta = costmap.metadata
        if ((meta.size_y, meta.size_x) != size or not math.isclose(meta.resolution, resolution)
                or not np.allclose((meta.origin.position.x, meta.origin.position.y), origin)):
            raise RuntimeError('The global costmap and occupancy grid are not aligned.')
        
        costs = np.asarray(costmap.data).reshape(size)
        soft_cells = soft_cost_clearance_dijkstra(safe_free, start_cell, goal_cell, costs, weight)
        smooth_cells = smooth_soft_cost_clearance_dijkstra(soft_cells, safe_free, resolution, trim_m)
        paths = {
            'dijkstra': baseline,
            'clearance_dijkstra': world_centres(clearance_cells),
            'soft_cost_clearance_dijkstra': world_centres(soft_cells),
            'smooth_soft_cost_clearance_dijkstra': world_centres(smooth_cells),
            'navfn': plan_with_navfn(node, start, goal),
        }
    
    finally:
        # cleanupp
        node.destroy_node()
        rclpy.try_shutdown()

    output_dir.mkdir(parents=True, exist_ok=True)
    if args.start is not None or args.goal is not None:
        settings.update(start=list(start), goal=list(goal))
        config_text = yaml.safe_dump(project, sort_keys=False)
    (output_dir / 'config.yaml').write_text(config_text)
    
    with (output_dir / 'route_paths.csv').open('w', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(['planner', 'point_index', 'x_m', 'y_m'])
        for name, path in paths.items():
            writer.writerows((name, i, x, y) for i, (x, y) in enumerate(path))

    scores = {}
    with (output_dir / 'route_metrics.csv').open('w', newline='') as file:
        writer = csv.writer(file)
        writer.writerow(['planner', 'found', 'length_m', 'shared_cost', 'blocked_length_m',
                         'goal_error_m', 'max_heading_change_deg'])
        for name, path in paths.items():
            length, score, blocked = evaluate(path, costs, origin, resolution)
            scores[name] = score
            error = math.dist(path[-1], goal) if path else None
            writer.writerow([name, bool(path), length, score, blocked, error, max_heading_change(path)])
            if path:
                print(f'{name}: {length:.2f} m, shared cost {score:.2f}, blocked {blocked:.2f} m')
            else:
                print(f'{name}: no path')

    plot(output_dir / 'route_comparison.png', occupancy, safe_free, costs, paths, scores, start, goal, origin, resolution)
    print(f'Saved comparison in {output_dir}')


if __name__ == '__main__':
    main()
