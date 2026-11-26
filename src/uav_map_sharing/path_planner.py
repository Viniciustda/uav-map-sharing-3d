from __future__ import annotations

from bisect import bisect_left
from collections import deque
from dataclasses import dataclass
from heapq import heappop, heappush
from itertools import count
from math import ceil, floor, isfinite

from .voxel_map import Cell3D, Point3D, VoxelMap

AXIS_STEPS: tuple[Cell3D, ...] = (
    (1, 0, 0), (-1, 0, 0),
    (0, 1, 0), (0, -1, 0),
    (0, 0, 1), (0, 0, -1),
)


@dataclass(frozen=True)
class BoxClearance:
    """Conservative axis-aligned extent around a UAV center."""

    horizontal: float
    vertical: float

    def __post_init__(self) -> None:
        """Validate the measured extents."""
        if any(not isfinite(value) or value < 0
               for value in (self.horizontal, self.vertical)):
            raise ValueError("body clearances must be finite and nonnegative")


Clearance = float | BoxClearance


def _clearance_extent(clearance: Clearance) -> float:
    """Return a bound for nearby-voxel search."""
    if isinstance(clearance, BoxClearance):
        return max(clearance.horizontal, clearance.vertical)
    return clearance


def _valid_clearance(clearance: Clearance) -> bool:
    """Check one obstacle clearance value."""
    if isinstance(clearance, BoxClearance):
        return True
    return isinstance(clearance, (int, float)) and isfinite(clearance) and clearance >= 0


def _heuristic(cell: Cell3D, goal: Cell3D) -> int:
    """Estimate remaining steps on a six-connected voxel grid."""
    return sum(abs(last - first) for first, last in zip(cell, goal))


class _ObstacleRows:
    """Occupied x coordinates grouped by height and row for one plan."""

    def __init__(
        self, clearances: dict[Cell3D, Clearance], resolution: float,
    ) -> None:
        """Index occupied rows for repeated center-clearance tests."""
        self.clearances = clearances
        self.resolution = resolution
        self.layers: dict[int, dict[int, list[int]]] = {}
        maximum = max(map(_clearance_extent, clearances.values()), default=0)
        self.radius = ceil(maximum / resolution + 0.5)
        for x, y, z in clearances:
            self.layers.setdefault(z, {}).setdefault(y, []).append(x)
        for layer in self.layers.values():
            for row in layer.values():
                row.sort()

    def allows(self, cell: Cell3D) -> bool:
        """Test the center against occupied voxels in nearby rows."""
        cx, cy, cz = cell
        radius = self.radius
        resolution = self.resolution
        for z in range(cz - radius, cz + radius + 1):
            layer = self.layers.get(z)
            if layer is None:
                continue
            for y in range(cy - radius, cy + radius + 1):
                row = layer.get(y)
                if row is None:
                    continue
                index = bisect_left(row, cx - radius)
                while index < len(row) and row[index] <= cx + radius:
                    x = row[index]
                    clearance = self.clearances[x, y, z]
                    dx = max(abs(cx - x) * resolution - resolution / 2, 0) ** 2
                    dy = max(abs(cy - y) * resolution - resolution / 2, 0) ** 2
                    dz = max(abs(cz - z) * resolution - resolution / 2, 0) ** 2
                    if isinstance(clearance, BoxClearance):
                        if (max(dx, dy) <= clearance.horizontal ** 2
                                and dz <= clearance.vertical ** 2):
                            return False
                    elif sum((dx, dy, dz)) <= clearance ** 2:
                        return False
                    index += 1
        return True


def plan_known_route(
    voxel_map: VoxelMap,
    start: Point3D,
    goal: Point3D,
    clearance_meters: float,
    minimum_altitude: float | None = None,
) -> list[Point3D] | None:
    """Find a route using only confirmed free voxels."""
    if not isfinite(clearance_meters) or clearance_meters < 0:
        raise ValueError("clearance_meters must be finite and nonnegative")

    obstacle_clearances = {
        cell: clearance_meters for cell in voxel_map.occupied_cells
    }
    return plan_with_clearances(
        voxel_map, start, goal, obstacle_clearances, minimum_altitude
    )


def plan_with_clearances(
    voxel_map: VoxelMap,
    start: Point3D,
    goal: Point3D,
    obstacle_clearances: dict[Cell3D, Clearance],
    minimum_altitude: float | None = None,
) -> list[Point3D] | None:
    """Find a known-space route with obstacle-specific margins."""
    if set(obstacle_clearances) != voxel_map.occupied_cells:
        raise ValueError("each occupied voxel needs one clearance")
    if any(not _valid_clearance(clearance)
           for clearance in obstacle_clearances.values()):
        raise ValueError("obstacle clearances must be finite and nonnegative")
    if minimum_altitude is not None and not isfinite(minimum_altitude):
        raise ValueError("minimum_altitude must be finite")
    start_cell = voxel_map.cell_at(start)
    goal_cell = voxel_map.cell_at(goal)
    free_cells = voxel_map.free_cells
    if start_cell not in free_cells or goal_cell not in free_cells:
        return None
    if minimum_altitude is not None and any(
        voxel_map.center_of(cell)[2] < minimum_altitude
        for cell in (start_cell, goal_cell)
    ):
        return None
    obstacle_rows = _ObstacleRows(obstacle_clearances, voxel_map.resolution)
    if not obstacle_rows.allows(start_cell):
        return None
    if not obstacle_rows.allows(goal_cell):
        return None

    sequence = count()
    queue = [(_heuristic(start_cell, goal_cell), next(sequence), start_cell)]
    best_distance: dict[Cell3D, int] = {start_cell: 0}
    predecessor: dict[Cell3D, Cell3D] = {}

    while queue:
        priority, _, current = heappop(queue)
        distance = best_distance[current]
        if priority != distance + _heuristic(current, goal_cell):
            continue
        if current == goal_cell:
            route = [current]
            while route[-1] != start_cell:
                route.append(predecessor[route[-1]])
            route.reverse()
            return [voxel_map.center_of(cell) for cell in route]

        for displacement in AXIS_STEPS:
            neighbor = tuple(
                axis + step for axis, step in zip(current, displacement)
            )
            if neighbor not in free_cells:
                continue
            if (minimum_altitude is not None
                    and voxel_map.center_of(neighbor)[2] < minimum_altitude):
                continue
            new_distance = distance + 1
            if new_distance >= best_distance.get(neighbor, float("inf")):
                continue
            if not obstacle_rows.allows(neighbor):
                continue
            best_distance[neighbor] = new_distance
            predecessor[neighbor] = current
            heappush(
                queue,
                (
                    new_distance + _heuristic(neighbor, goal_cell),
                    next(sequence),
                    neighbor,
                ),
            )
    return None


def plan_to_frontier(
    voxel_map: VoxelMap,
    start: Point3D,
    goal: Point3D,
    obstacle_clearances: dict[Cell3D, Clearance],
    minimum_altitude: float | None = None,
) -> list[Point3D] | None:
    """Find a reachable known-free cell beside unknown space."""
    if set(obstacle_clearances) != voxel_map.occupied_cells:
        raise ValueError("each occupied voxel needs one clearance")
    if any(not _valid_clearance(clearance)
           for clearance in obstacle_clearances.values()):
        raise ValueError("obstacle clearances must be finite and nonnegative")
    if minimum_altitude is not None and not isfinite(minimum_altitude):
        raise ValueError("minimum_altitude must be finite")
    start_cell = voxel_map.cell_at(start)
    if start_cell not in voxel_map.free_cells:
        return None
    if (minimum_altitude is not None
            and voxel_map.center_of(start_cell)[2] < minimum_altitude):
        return None
    obstacle_rows = _ObstacleRows(obstacle_clearances, voxel_map.resolution)
    if not obstacle_rows.allows(start_cell):
        return None

    queue = deque([start_cell])
    known_cells = voxel_map.free_cells | voxel_map.occupied_cells
    distance = {start_cell: 0}
    predecessor: dict[Cell3D, Cell3D] = {}
    best_frontier = None
    best_score = None
    while queue:
        current = queue.popleft()
        if current != start_cell and any(
            tuple(axis + step for axis, step in zip(current, displacement))
            not in known_cells
            for displacement in AXIS_STEPS
        ):
            center = voxel_map.center_of(current)
            score = (
                sum((axis - destination) ** 2 for axis, destination in zip(center, goal)),
                distance[current],
            )
            if best_score is None or score < best_score:
                best_score = score
                best_frontier = current
        for displacement in AXIS_STEPS:
            neighbor = tuple(
                axis + step for axis, step in zip(current, displacement)
            )
            if neighbor in distance or neighbor not in voxel_map.free_cells:
                continue
            if (minimum_altitude is not None
                    and voxel_map.center_of(neighbor)[2] < minimum_altitude):
                continue
            if not obstacle_rows.allows(neighbor):
                continue
            distance[neighbor] = distance[current] + 1
            predecessor[neighbor] = current
            queue.append(neighbor)

    if best_frontier is None:
        return None
    route = [best_frontier]
    while route[-1] != start_cell:
        route.append(predecessor[route[-1]])
    route.reverse()
    return [voxel_map.center_of(cell) for cell in route]


def segment_is_safe(
    voxel_map: VoxelMap,
    start: Point3D,
    end: Point3D,
    obstacle_clearances: dict[Cell3D, Clearance],
    minimum_altitude: float | None = None,
) -> bool:
    """Check free cells and physical clearance along a motion segment."""
    if set(obstacle_clearances) != voxel_map.occupied_cells:
        raise ValueError("each occupied voxel needs one clearance")
    if any(not _valid_clearance(value)
           for value in obstacle_clearances.values()):
        raise ValueError("obstacle clearances must be finite and nonnegative")
    if minimum_altitude is not None and not isfinite(minimum_altitude):
        raise ValueError("minimum_altitude must be finite")
    if minimum_altitude is not None and min(start[2], end[2]) < minimum_altitude:
        return False
    for cell in voxel_map._ray_cells(start, end):
        if cell not in voxel_map.free_cells:
            return False
        if (minimum_altitude is not None
                and voxel_map.center_of(cell)[2] < minimum_altitude):
            return False
    resolution = voxel_map.resolution
    maximum_clearance = max(
        (_clearance_extent(value) for value in obstacle_clearances.values()),
        default=0,
    )
    bounds = [
        range(
            floor((min(first, last) - maximum_clearance) / resolution) - 1,
            floor((max(first, last) + maximum_clearance) / resolution) + 1,
        )
        for first, last in zip(start, end)
    ]
    for x in bounds[0]:
        for y in bounds[1]:
            for z in bounds[2]:
                obstacle = (x, y, z)
                clearance = obstacle_clearances.get(obstacle)
                if clearance is None:
                    continue
                if obstacle_intersects_segment(
                    start, end, obstacle, resolution, clearance,
                ):
                    return False
    return True


def obstacle_intersects_segment(
    start: Point3D, end: Point3D, cell: Cell3D,
    resolution: float, clearance: Clearance,
) -> bool:
    """Check whether one occupied voxel blocks a swept centerline."""
    if isinstance(clearance, BoxClearance):
        return _segment_intersects_inflated_box(
            start, end, cell, resolution, clearance,
        )
    return _segment_box_distance_squared(
        start, end, cell, resolution,
    ) <= clearance ** 2


def _segment_intersects_inflated_box(
    start: Point3D, end: Point3D, cell: Cell3D,
    resolution: float, clearance: BoxClearance,
) -> bool:
    """Check a segment against an occupied voxel expanded by the UAV body."""
    entry = 0.0
    exit_time = 1.0
    margins = (clearance.horizontal, clearance.horizontal,
               clearance.vertical)
    for first, last, index, margin in zip(start, end, cell, margins):
        lower = index * resolution - margin
        upper = (index + 1) * resolution + margin
        delta = last - first
        if delta == 0:
            if first < lower or first > upper:
                return False
            continue
        near = (lower - first) / delta
        far = (upper - first) / delta
        entry = max(entry, min(near, far))
        exit_time = min(exit_time, max(near, far))
        if entry > exit_time:
            return False
    return True


def _segment_box_distance_squared(
    start: Point3D, end: Point3D, cell: Cell3D, resolution: float,
) -> float:
    """Find the minimum squared distance from a segment to a voxel volume."""
    lower = tuple(index * resolution for index in cell)
    upper = tuple(bound + resolution for bound in lower)
    direction = tuple(last - first for first, last in zip(start, end))
    times = {0.0, 1.0}
    for first, delta, low, high in zip(start, direction, lower, upper):
        if delta:
            times.update(
                value for boundary in (low, high)
                if 0 < (value := (boundary - first) / delta) < 1
            )
    ordered = sorted(times)

    def squared_distance(time: float) -> float:
        """Measure point-to-box distance at one segment time."""
        return sum(
            max(low - (first + time * delta), 0,
                (first + time * delta) - high) ** 2
            for first, delta, low, high in zip(start, direction, lower, upper)
        )

    best = min(squared_distance(time) for time in ordered)
    for first_time, last_time in zip(ordered, ordered[1:]):
        midpoint = (first_time + last_time) / 2
        coefficients = []
        for first, delta, low, high in zip(start, direction, lower, upper):
            coordinate = first + midpoint * delta
            if coordinate < low:
                coefficients.append((delta, first - low))
            elif coordinate > high:
                coefficients.append((delta, first - high))
        denominator = sum(slope ** 2 for slope, _ in coefficients)
        if denominator:
            optimum = -sum(
                slope * offset for slope, offset in coefficients
            ) / denominator
            if first_time < optimum < last_time:
                best = min(best, squared_distance(optimum))
    return best
