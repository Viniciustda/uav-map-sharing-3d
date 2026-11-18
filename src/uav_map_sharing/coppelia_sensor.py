"""coppelia_sensor.py: read VPL-16 points in world coordinates.

Author: Vinicius Trindade
Date:   Nov 17, 2026
"""

from __future__ import annotations

from typing import Any, Sequence

from .voxel_map import Point3D


def transform_points(
    coordinates: Sequence[float], object_matrix: Sequence[float]
) -> list[Point3D]:
    """Transform packed XYZ points using a CoppeliaSim object matrix.

    @author Vinicius Trindade
    @date Nov 17, 2026
    @brief Move point-cloud coordinates from the cloud frame to world space.
    @param coordinates - packed local XYZ coordinates
    @param object_matrix - row-major three-by-four object-to-world matrix
    @return XYZ points in world coordinates
    """
    if len(coordinates) % 3:
        raise ValueError("point coordinates must contain complete XYZ triples")
    if len(object_matrix) != 12:
        raise ValueError("object_matrix must have twelve entries")
    world_points = []
    for index in range(0, len(coordinates), 3):
        point = coordinates[index:index + 3]
        world_points.append(
            tuple(
                sum(object_matrix[4 * row + column] * point[column]
                    for column in range(3)) + object_matrix[4 * row + 3]
                for row in range(3)
            )
        )
    return world_points


def read_world_scan(sim: Any, lidar_handle: int) -> tuple[Point3D, list[Point3D]]:
    """Read the current VPL-16 sector and sensor origin in world space.

    @author Vinicius Trindade
    @date Nov 17, 2026
    @brief Extract a LiDAR sector from the model's point-cloud child.
    @param sim - CoppeliaSim remote API proxy
    @param lidar_handle - root handle of the VPL-16 model
    @return sensor origin and measured world-frame obstacle points
    """
    cloud_handle = sim.getObject("./ptCloud", {"proxy": lidar_handle})
    local_points = sim.getPointCloudPoints(cloud_handle)
    matrix = sim.getObjectMatrix(cloud_handle, sim.handle_world)
    origin = tuple(sim.getObjectPosition(lidar_handle, sim.handle_world))
    return origin, transform_points(local_points, matrix)
