#!/usr/bin/env python3
"""run_navigation.py: navigate one UAV through observed free space.

Author: Vinicius Trindade
Date:   Nov 18, 2026
"""

from __future__ import annotations

import argparse
import json
from math import ceil, dist, hypot, isfinite
from pathlib import Path
from time import perf_counter

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

from uav_map_sharing.coppelia_sensor import read_world_scan
from uav_map_sharing.map_sharing import SharedMapStore, Strategy
from uav_map_sharing.path_planner import plan_to_frontier, plan_with_clearances
from uav_map_sharing.voxel_map import Point3D, VoxelMap


def _model_radius(sim: object, drone: int) -> float:
    """Measure a horizontal radius that encloses the Quadcopter model.

    @author Vinicius Trindade
    @date Nov 18, 2026
    @brief Use the model bounding-box diagonal for collision clearance.
    @param sim - CoppeliaSim remote API proxy
    @param drone - Quadcopter model handle
    @return horizontal enclosing radius in meters
    """
    width = (
        sim.getObjectFloatParam(drone, sim.objfloatparam_modelbbox_max_x)
        - sim.getObjectFloatParam(drone, sim.objfloatparam_modelbbox_min_x)
    )
    depth = (
        sim.getObjectFloatParam(drone, sim.objfloatparam_modelbbox_max_y)
        - sim.getObjectFloatParam(drone, sim.objfloatparam_modelbbox_min_y)
    )
    if width <= 0 or depth <= 0:
        raise RuntimeError("the Quadcopter has no measurable horizontal size")
    return hypot(width, depth) / 2


def _observe(sim: object, drone: int, sensor: int, voxel_map: VoxelMap) -> int:
    """Integrate the current sensor sector and robot position.

    @author Vinicius Trindade
    @date Nov 18, 2026
    @brief Update the local 3D map from one simulation step.
    @param sim - CoppeliaSim remote API proxy
    @param drone - Quadcopter model handle
    @param sensor - attached VPL-16 handle
    @param voxel_map - mutable local occupancy map
    @return number of LiDAR returns integrated
    """
    origin, points = read_world_scan(sim, sensor)
    voxel_map.integrate_scan(origin, points)
    voxel_map.mark_robot_pose(
        tuple(sim.getObjectPosition(drone, sim.handle_world)), origin
    )
    return len(points)


def run(
    goal: Point3D,
    voxel_resolution: float,
    lidar_frequency: float,
    arrival_radius: float,
    maximum_time: float,
) -> dict:
    """Follow locally known cells toward a goal or reachable frontier.

    @author Vinicius Trindade
    @date Nov 18, 2026
    @brief Measure the first closed-loop navigation run with one UAV.
    @param goal - requested destination in world coordinates
    @param voxel_resolution - edge length of one map voxel in meters
    @param lidar_frequency - model's LiDAR revolution frequency in hertz
    @param arrival_radius - allowed distance to a waypoint or goal
    @param maximum_time - simulated time limit in seconds
    @return route progress and collision measurements
    """
    if not all(isfinite(axis) for axis in goal):
        raise ValueError("goal coordinates must be finite")
    for value in (
        voxel_resolution, lidar_frequency, arrival_radius, maximum_time
    ):
        if not isfinite(value) or value <= 0:
            raise ValueError("run parameters must be finite and positive")

    client = RemoteAPIClient()
    sim = client.require("sim")
    if sim.getSimulationState() != sim.simulation_stopped:
        raise RuntimeError("stop the simulation before navigating")
    drone = sim.getObject("/uav_1")
    target = sim.getObject("/target")
    sensor = sim.getObject("/lidar_1")
    obstacle = sim.getObject("/obstacle_1")
    floor = sim.getObject("/Floor")
    radius = _model_radius(sim, drone)
    floor_top = (
        sim.getObjectPosition(floor, sim.handle_world)[2]
        + sim.getObjectFloatParam(floor, sim.objfloatparam_objbbox_max_z)
    )
    minimum_altitude = floor_top + radius
    drone_parts = sim.createCollection(0)
    sim.addItemToCollection(drone_parts, sim.handle_tree, drone, 0)
    voxel_map = VoxelMap(voxel_resolution)
    point_count = 0
    distance_traveled = 0.0
    waypoints_reached = 0
    replans = 0
    stops = 0
    trajectory = []
    planning_seconds = 0.0
    collided = False
    status = "time_limit"

    client.setStepping(True)
    sim.startSimulation()
    try:
        scan_steps = ceil(1 / (lidar_frequency * sim.getSimulationTimeStep()))
        for _ in range(scan_steps):
            client.step()
            point_count += _observe(sim, drone, sensor, voxel_map)
        current = tuple(sim.getObjectPosition(drone, sim.handle_world))
        start_time = sim.getSimulationTime()
        while sim.getSimulationTime() - start_time < maximum_time:
            if dist(current, goal) <= arrival_radius:
                status = "arrived"
                break
            planning_start = perf_counter()
            view, clearances = SharedMapStore(1, voxel_map).planning_view(
                Strategy.LOCAL, radius, 0
            )
            route = plan_with_clearances(
                view, current, goal, clearances, minimum_altitude
            )
            if route is None:
                route = plan_to_frontier(
                    view, current, goal, clearances, minimum_altitude
                )
            planning_seconds += perf_counter() - planning_start
            replans += 1
            if route is None:
                status = "no_safe_route"
                stops += 1
                break
            waypoint = goal if len(route) == 1 else route[1]
            sim.setObjectPosition(target, waypoint, sim.handle_world)
            while sim.getSimulationTime() - start_time < maximum_time:
                client.step()
                point_count += _observe(sim, drone, sensor, voxel_map)
                position = tuple(sim.getObjectPosition(drone, sim.handle_world))
                distance_traveled += dist(current, position)
                current = position
                obstacle_collision, _ = sim.checkCollision(drone_parts, obstacle)
                floor_collision, _ = sim.checkCollision(drone_parts, floor)
                if obstacle_collision > 0 or floor_collision > 0:
                    collided = True
                    status = "collision"
                    break
                if dist(current, waypoint) <= arrival_radius:
                    waypoints_reached += 1
                    trajectory.append(current)
                    break
                if voxel_map.cell_at(waypoint) in voxel_map.occupied_cells:
                    stops += 1
                    break
            if collided:
                break
        return {
            "status": status,
            "collided": collided,
            "point_count": point_count,
            "free_voxels": len(voxel_map.free_cells),
            "occupied_voxels": len(voxel_map.occupied_cells),
            "distance_meters": distance_traveled,
            "flight_seconds": sim.getSimulationTime() - start_time,
            "planning_seconds": planning_seconds,
            "waypoints_reached": waypoints_reached,
            "replans": replans,
            "stops": stops,
            "trajectory": trajectory,
            "final_position": current,
            "goal": goal,
            "drone_radius": radius,
            "minimum_altitude": minimum_altitude,
        }
    finally:
        sim.stopSimulation()


def main() -> None:
    """Read navigation parameters and write one JSON result.

    @author Vinicius Trindade
    @date Nov 18, 2026
    @brief Execute a one-UAV navigation run in CoppeliaSim.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--goal", required=True, type=float, nargs=3)
    parser.add_argument("--voxel-resolution", required=True, type=float)
    parser.add_argument("--lidar-frequency", required=True, type=float)
    parser.add_argument("--arrival-radius", required=True, type=float)
    parser.add_argument("--maximum-time", required=True, type=float)
    parser.add_argument("--output", required=True, type=Path)
    arguments = parser.parse_args()
    result = run(
        tuple(arguments.goal), arguments.voxel_resolution,
        arguments.lidar_frequency, arguments.arrival_radius,
        arguments.maximum_time,
    )
    arguments.output.parent.mkdir(parents=True, exist_ok=True)
    arguments.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
