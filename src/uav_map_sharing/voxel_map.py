"""voxel_map.py: represent LiDAR observations as a three-state voxel map.

Author: Vinicius Trindade
Date:   Nov 17, 2026
"""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from math import floor, inf, isfinite
from typing import Iterable

Point3D = tuple[float, float, float]
Cell3D = tuple[int, int, int]


class CellState(Enum):
    """Occupancy state of a voxel.

    @author Vinicius Trindade
    @date Nov 17, 2026
    @brief Name the three map states.
    """

    UNKNOWN = 0
    FREE = 1
    OCCUPIED = 2


@dataclass
class VoxelMap:
    """Store free and occupied voxels at a configurable resolution.

    @author Vinicius Trindade
    @date Nov 17, 2026
    @brief Hold the occupancy evidence of one UAV.
    """

    resolution: float
    free_cells: set[Cell3D] = field(default_factory=set)
    occupied_cells: set[Cell3D] = field(default_factory=set)

    def __post_init__(self) -> None:
        """Validate the physical size of a voxel.

        @author Vinicius Trindade
        @date Nov 17, 2026
        @brief Reject a nonpositive map resolution.
        """
        if not isfinite(self.resolution) or self.resolution <= 0:
            raise ValueError("resolution must be finite and positive")

    def cell_at(self, point: Point3D) -> Cell3D:
        """Convert a world point to its containing voxel.

        @author Vinicius Trindade
        @date Nov 17, 2026
        @brief Convert metric coordinates to integer grid coordinates.
        @param point - point in world coordinates, in meters
        @return voxel index containing the point
        """
        return tuple(floor(axis / self.resolution) for axis in point)

    def center_of(self, cell: Cell3D) -> Point3D:
        """Return the center of a voxel in world coordinates.

        @author Vinicius Trindade
        @date Nov 17, 2026
        @brief Convert an integer grid location to a metric point.
        @param cell - integer voxel index
        @return point at the voxel center, in meters
        """
        return tuple((axis + 0.5) * self.resolution for axis in cell)

    def state(self, cell: Cell3D) -> CellState:
        """Read the current occupancy state of a voxel.

        @author Vinicius Trindade
        @date Nov 17, 2026
        @brief Return occupied, free, or unknown for a cell.
        @param cell - integer voxel index
        @return occupancy state of the voxel
        """
        if cell in self.occupied_cells:
            return CellState.OCCUPIED
        if cell in self.free_cells:
            return CellState.FREE
        return CellState.UNKNOWN

    def integrate_scan(
        self, origin: Point3D, hits: Iterable[Point3D],
        misses: Iterable[Point3D] = (),
    ) -> None:
        """Mark traversed voxels free and measured endpoints occupied.

        @author Vinicius Trindade
        @date Nov 17, 2026
        @brief Add a set of finite-return LiDAR rays to the map.
        @param origin - sensor origin in world coordinates, in meters
        @param hits - measured obstacle points in world coordinates, in meters
        @param misses - endpoints of beams with no hit within sensor range
        """
        for hit in hits:
            ray_cells = self._ray_cells(origin, hit)
            endpoint = ray_cells.pop()
            self.free_cells.update(ray_cells)
            self.occupied_cells.add(endpoint)
        for endpoint in misses:
            self.free_cells.update(self._ray_cells(origin, endpoint))
        self.free_cells.difference_update(self.occupied_cells)

    def mark_robot_pose(self, center: Point3D, sensor_origin: Point3D) -> None:
        """Mark the currently occupied robot-to-sensor segment as traversable.

        @author Vinicius Trindade
        @date Nov 18, 2026
        @brief Connect the known robot center to its mounted sensor origin.
        @param center - current robot center in world coordinates
        @param sensor_origin - current attached sensor position
        """
        self.free_cells.update(self._ray_cells(center, sensor_origin))
        self.free_cells.difference_update(self.occupied_cells)

    def _ray_cells(self, origin: Point3D, hit: Point3D) -> list[Cell3D]:
        """List voxels along a grid ray, including both endpoints.

        @author Vinicius Trindade
        @date Nov 17, 2026
        @brief Traverse grid boundaries along the measured ray.
        @param self - map with the voxel resolution
        @param origin - measured sensor origin in world coordinates
        @param hit - measured endpoint in world coordinates
        @return ordered voxel indices intersected by the ray
        """
        if not all(isfinite(axis) for axis in (*origin, *hit)):
            raise ValueError("ray coordinates must be finite")
        current = self.cell_at(origin)
        end = self.cell_at(hit)
        cells = [current]
        if current == end:
            return cells
        direction = [last - first for first, last in zip(origin, hit)]
        axis_steps = [
            0 if axis == 0 else (1 if axis > 0 else -1) for axis in direction
        ]
        next_boundary = [
            (index + (step > 0)) * self.resolution
            for index, step in zip(current, axis_steps)
        ]
        crossing_time = [
            (boundary - first) / axis if index != last else inf
            for boundary, first, axis, index, last in zip(
                next_boundary, origin, direction, current, end
            )
        ]
        crossing_interval = [
            self.resolution / abs(axis) if axis else inf for axis in direction
        ]
        x, y, z = current
        end_x, end_y, end_z = end
        step_x, step_y, step_z = axis_steps
        time_x, time_y, time_z = crossing_time
        interval_x, interval_y, interval_z = crossing_interval
        while cells[-1] != end:
            first_crossing = min(time_x, time_y, time_z)
            if time_x == first_crossing:
                x += step_x
                time_x = inf if x == end_x else time_x + interval_x
            if time_y == first_crossing:
                y += step_y
                time_y = inf if y == end_y else time_y + interval_y
            if time_z == first_crossing:
                z += step_z
                time_z = inf if z == end_z else time_z + interval_z
            cells.append((x, y, z))
        return cells
