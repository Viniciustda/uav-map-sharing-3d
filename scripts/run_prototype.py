#!/usr/bin/env python3
"""run_prototype.py: validate LiDAR mapping and altitude control in CoppeliaSim.

Author: Vinicius Trindade
Date:   Nov 17, 2026
"""

from __future__ import annotations

import argparse
import json
from math import ceil, dist, isfinite
from pathlib import Path

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

from uav_map_sharing.coppelia_sensor import read_world_scan
from uav_map_sharing.voxel_map import Point3D, VoxelMap


def _obstacle_points(
    sim: object, obstacle: int, points: list[Point3D], tolerance: float
) -> list[Point3D]:
    """Select measured points inside the obstacle's axis-aligned box.

    @author Vinicius Trindade
    @date Nov 17, 2026
    @brief Identify LiDAR returns from the prototype obstacle.
    @param sim - CoppeliaSim remote API proxy
    @param obstacle - obstacle object handle
    @param points - LiDAR returns in world coordinates
    @param tolerance - geometric matching tolerance in meters
    @return measured points near the obstacle volume
    """
    center = sim.getObjectPosition(obstacle, sim.handle_world)
    minimum_parameters = (
        sim.objfloatparam_objbbox_min_x,
        sim.objfloatparam_objbbox_min_y,
        sim.objfloatparam_objbbox_min_z,
    )
    maximum_parameters = (
        sim.objfloatparam_objbbox_max_x,
        sim.objfloatparam_objbbox_max_y,
        sim.objfloatparam_objbbox_max_z,
    )
    lower = [
        center[index] + sim.getObjectFloatParam(obstacle, parameter) - tolerance
        for index, parameter in enumerate(minimum_parameters)
    ]
    upper = [
        center[index] + sim.getObjectFloatParam(obstacle, parameter) + tolerance
        for index, parameter in enumerate(maximum_parameters)
    ]
    return [
        point for point in points
        if all(lower[index] <= point[index] <= upper[index] for index in range(3))
    ]


def run(
    target_height: float,
    arrival_radius: float,
    lidar_frequency: float,
    voxel_resolution: float,
    maximum_time: float,
) -> dict[str, object]:
    """Read one LiDAR revolution and move the stock Quadcopter vertically.

    @author Vinicius Trindade
    @date Nov 17, 2026
    @brief Execute the first measurable simulator prototype.
    @param target_height - target altitude in world meters
    @param arrival_radius - allowed center distance from the target in meters
    @param lidar_frequency - installed VPL-16 revolution frequency in hertz
    @param voxel_resolution - map voxel edge length in meters
    @param maximum_time - maximum simulated flight time in seconds
    @return measured sensor, map, and motion results
    """
    if any(
        not isfinite(value) or value <= 0
        for value in (arrival_radius, lidar_frequency, voxel_resolution, maximum_time)
    ):
        raise ValueError("all run parameters must be finite and positive")
    if not isfinite(target_height):
        raise ValueError("target_height must be finite")

    client = RemoteAPIClient()
    sim = client.require("sim")
    if sim.getSimulationState() != sim.simulation_stopped:
        raise RuntimeError("stop the current simulation before running the prototype")
    drone = sim.getObject("/uav_1")
    target = sim.getObject("/target")
    lidar = sim.getObject("/lidar_1")
    obstacle = sim.getObject("/obstacle_1")
    voxel_map = VoxelMap(voxel_resolution)
    all_points: list[Point3D] = []
    client.setStepping(True)
    sim.startSimulation()
    try:
        step_duration = sim.getSimulationTimeStep()
        scan_steps = ceil(1 / (lidar_frequency * step_duration))
        for _ in range(scan_steps):
            client.step()
            origin, points = read_world_scan(sim, lidar)
            voxel_map.integrate_scan(origin, points)
            voxel_map.mark_robot_pose(
                tuple(sim.getObjectPosition(drone, sim.handle_world)), origin
            )
            all_points.extend(points)

        measured_obstacle = _obstacle_points(
            sim, obstacle, all_points, voxel_resolution
        )
        target_position = sim.getObjectPosition(target, sim.handle_world)
        target_position[2] = target_height
        sim.setObjectPosition(target, target_position, sim.handle_world)
        flight_start = sim.getSimulationTime()
        initial_position = sim.getObjectPosition(drone, sim.handle_world)
        while sim.getSimulationTime() - flight_start < maximum_time:
            if dist(sim.getObjectPosition(drone, sim.handle_world), target_position) <= arrival_radius:
                break
            client.step()
        final_position = sim.getObjectPosition(drone, sim.handle_world)
        return {
            "point_count": len(all_points),
            "obstacle_point_count": len(measured_obstacle),
            "obstacle_z_range": (
                [min(point[2] for point in measured_obstacle),
                 max(point[2] for point in measured_obstacle)]
                if measured_obstacle else None
            ),
            "free_voxels": len(voxel_map.free_cells),
            "occupied_voxels": len(voxel_map.occupied_cells),
            "initial_position": initial_position,
            "final_position": final_position,
            "target_position": target_position,
            "arrived": dist(final_position, target_position) <= arrival_radius,
            "flight_seconds": sim.getSimulationTime() - flight_start,
            "scan_steps": scan_steps,
        }
    finally:
        sim.stopSimulation()


def main() -> None:
    """Parse measured scenario values and save prototype results.

    @author Vinicius Trindade
    @date Nov 17, 2026
    @brief Run the connected scene and write a JSON result.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--target-height", required=True, type=float)
    parser.add_argument("--arrival-radius", required=True, type=float)
    parser.add_argument("--lidar-frequency", required=True, type=float)
    parser.add_argument("--voxel-resolution", required=True, type=float)
    parser.add_argument("--maximum-time", required=True, type=float)
    parser.add_argument("--output", required=True, type=Path)
    arguments = parser.parse_args()
    result = run(
        arguments.target_height,
        arguments.arrival_radius,
        arguments.lidar_frequency,
        arguments.voxel_resolution,
        arguments.maximum_time,
    )
    arguments.output.parent.mkdir(parents=True, exist_ok=True)
    arguments.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
