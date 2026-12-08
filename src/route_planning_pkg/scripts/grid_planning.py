import heapq
import math

import numpy as np
from scipy.ndimage import binary_dilation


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
    safe_free = clearance_mask(free, resolution, robot_width_m, clearance_m)
    return dijkstra(safe_free, start, goal), safe_free


def clearance_mask(free, resolution, robot_width_m, clearance_m):
    # we take the free cells, check in which cells the robot cannot fit and remove them
    clearance = robot_width_m / 2 + clearance_m
    radius_cells = math.ceil(clearance / resolution + 0.5)
    offsets = np.arange(-radius_cells, radius_cells + 1)
    
    # a blocked cell is a square extending half a cell from its centre
    edge_distances = np.maximum(np.abs(offsets) - 0.5, 0) * resolution
    footprint = np.hypot(edge_distances[:, None], edge_distances[None, :]) <= clearance
    return ~binary_dilation(~free, structure=footprint, border_value=1)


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
