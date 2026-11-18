"""path_planner.py: find collision-free routes through known 3D cells.

Author: Vinicius Trindade
Date:   Nov 17, 2026
"""

from __future__ import annotations

from collections import deque
from heapq import heappop, heappush
from itertools import count
from math import ceil, isfinite

from .voxel_map import Cell3D, Point3D, VoxelMap

AXIS_STEPS: tuple[Cell3D, ...] = (
    (1, 0, 0), (-1, 0, 0),
    (0, 1, 0), (0, -1, 0),
    (0, 0, 1), (0, 0, -1),
)


def _heuristic(cell: Cell3D, goal: Cell3D) -> int:
    """Estimate remaining steps on a six-connected voxel grid.

    @author Vinicius Trindade
    @date Nov 17, 2026
    @brief Compute Manhattan distance as an admissible A* heuristic.
    @param cell - current voxel index
    @param goal - destination voxel index
    @return lower bound on the number of grid steps
    """
    return sum(abs(last - first) for first, last in zip(cell, goal))


def _within_clearance(
    cell: Cell3D,
    obstacle_clearances: dict[Cell3D, float],
    resolution: float,
    maximum_clearance: float,
) -> bool:
    """Test a candidate voxel against occupied cells and a safety radius.

    @author Vinicius Trindade
    @date Nov 17, 2026
    @brief Measure center clearance from occupied voxel volumes.
    @param cell - candidate voxel index
    @param obstacle_clearances - required clearance for each occupied voxel
    @param resolution - voxel edge length in meters
    @param maximum_clearance - largest clearance in the occupied map
    @return whether the candidate has enough clearance
    """
    neighbor_range = ceil(maximum_clearance / resolution + 0.5)
    for x_offset in range(-neighbor_range, neighbor_range + 1):
        for y_offset in range(-neighbor_range, neighbor_range + 1):
            for z_offset in range(-neighbor_range, neighbor_range + 1):
                obstacle = (
                    cell[0] + x_offset,
                    cell[1] + y_offset,
                    cell[2] + z_offset,
                )
                clearance_meters = obstacle_clearances.get(obstacle)
                if clearance_meters is None:
                    continue
                distance_squared = sum(
                    max(abs(first - last) * resolution - resolution / 2, 0) ** 2
                    for first, last in zip(cell, obstacle)
                )
                if distance_squared <= clearance_meters ** 2:
                    return False
    return True


def plan_known_route(
    voxel_map: VoxelMap,
    start: Point3D,
    goal: Point3D,
    clearance_meters: float,
    minimum_altitude: float | None = None,
) -> list[Point3D] | None:
    """Find a route using only confirmed free voxels.

    @author Vinicius Trindade
    @date Nov 17, 2026
    @brief Run A* over the six-connected known-free voxel graph.
    @param voxel_map - occupancy map used for planning
    @param start - starting world point, in meters
    @param goal - destination world point, in meters
    @param clearance_meters - required center-to-obstacle clearance
    @param minimum_altitude - optional lower bound for a route center
    @return ordered voxel centers, or None when no known route exists
    """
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
    obstacle_clearances: dict[Cell3D, float],
    minimum_altitude: float | None = None,
) -> list[Point3D] | None:
    """Find a known-space route with obstacle-specific margins.

    @author Vinicius Trindade
    @date Nov 17, 2026
    @brief Run A* with the same graph and per-obstacle clearance rules.
    @param voxel_map - known-free and occupied voxel map
    @param start - starting world point, in meters
    @param goal - destination world point, in meters
    @param obstacle_clearances - clearance for each occupied voxel
    @param minimum_altitude - optional lower bound for a route center
    @return ordered voxel centers, or None when no known route exists
    """
    if set(obstacle_clearances) != voxel_map.occupied_cells:
        raise ValueError("each occupied voxel needs one clearance")
    if any(
        not isfinite(clearance) or clearance < 0
        for clearance in obstacle_clearances.values()
    ):
        raise ValueError("obstacle clearances must be finite and nonnegative")
    if minimum_altitude is not None and not isfinite(minimum_altitude):
        raise ValueError("minimum_altitude must be finite")
    maximum_clearance = max(obstacle_clearances.values(), default=0)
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
    if not _within_clearance(
        start_cell, obstacle_clearances, voxel_map.resolution, maximum_clearance
    ):
        return None
    if not _within_clearance(
        goal_cell, obstacle_clearances, voxel_map.resolution, maximum_clearance
    ):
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
            if not _within_clearance(
                neighbor, obstacle_clearances, voxel_map.resolution,
                maximum_clearance
            ):
                continue
            new_distance = distance + 1
            if new_distance >= best_distance.get(neighbor, float("inf")):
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
    obstacle_clearances: dict[Cell3D, float],
    minimum_altitude: float | None = None,
) -> list[Point3D] | None:
    """Find a reachable known-free cell beside unknown space.

    @author Vinicius Trindade
    @date Nov 18, 2026
    @brief Select a safe frontier closest to the requested destination.
    @param voxel_map - current known-free and occupied grid
    @param start - drone position in world meters
    @param goal - desired final position in world meters
    @param obstacle_clearances - required margin for each occupied cell
    @param minimum_altitude - optional lower bound for a route center
    @return route to another frontier, or None when no safe move is available
    """
    if set(obstacle_clearances) != voxel_map.occupied_cells:
        raise ValueError("each occupied voxel needs one clearance")
    if any(
        not isfinite(clearance) or clearance < 0
        for clearance in obstacle_clearances.values()
    ):
        raise ValueError("obstacle clearances must be finite and nonnegative")
    if minimum_altitude is not None and not isfinite(minimum_altitude):
        raise ValueError("minimum_altitude must be finite")
    start_cell = voxel_map.cell_at(start)
    if start_cell not in voxel_map.free_cells:
        return None
    if (minimum_altitude is not None
            and voxel_map.center_of(start_cell)[2] < minimum_altitude):
        return None
    maximum_clearance = max(obstacle_clearances.values(), default=0)
    if not _within_clearance(
        start_cell, obstacle_clearances, voxel_map.resolution, maximum_clearance
    ):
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
            if not _within_clearance(
                neighbor, obstacle_clearances, voxel_map.resolution,
                maximum_clearance
            ):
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
    obstacle_clearances: dict[Cell3D, float],
    minimum_altitude: float | None = None,
) -> bool:
    """Check the observed grid cells crossed by a motion segment.

    @author Vinicius Trindade
    @date Nov 18, 2026
    @brief Revalidate a direct move after a new sensor observation.
    @param voxel_map - latest occupancy grid
    @param start - current drone position
    @param end - active waypoint
    @param obstacle_clearances - required margins for occupied cells
    @param minimum_altitude - optional lower bound for cell centers
    @return whether every crossed cell is free and clears known obstacles
    """
    if set(obstacle_clearances) != voxel_map.occupied_cells:
        raise ValueError("each occupied voxel needs one clearance")
    if minimum_altitude is not None and not isfinite(minimum_altitude):
        raise ValueError("minimum_altitude must be finite")
    maximum_clearance = max(obstacle_clearances.values(), default=0)
    for cell in voxel_map._ray_cells(start, end):
        if cell not in voxel_map.free_cells:
            return False
        if (minimum_altitude is not None
                and voxel_map.center_of(cell)[2] < minimum_altitude):
            return False
        if not _within_clearance(
            cell, obstacle_clearances, voxel_map.resolution,
            maximum_clearance
        ):
            return False
    return True
