#!/usr/bin/env python3
"""run_navigation.py: navigate one UAV through observed free space.

Author: Vinicius Trindade
Date:   Nov 18, 2026
"""

from __future__ import annotations

import argparse
from collections import deque
from contextlib import nullcontext
import json
from math import ceil, dist, hypot, isfinite
from pathlib import Path
from time import perf_counter

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

from uav_map_sharing.coppelia_sensor import read_world_scan
from uav_map_sharing.motion_profile import (
    has_stopped_forward, is_settled, position_reference,
)
from uav_map_sharing.path_planner import (
    plan_to_frontier, plan_with_clearances, segment_is_safe,
)
from uav_map_sharing.simulator_session import (
    REPOSITORY_ROOT, add_session_arguments, simulator_root, simulator_session,
)
from uav_map_sharing.voxel_map import Cell3D, Point3D, VoxelMap


DEFAULT_SPEED = 0.09
DEFAULT_ACCELERATION = 0.13
DEFAULT_TRACKING_MARGIN = 0.02852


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


def _model_half_height(sim: object, drone: int) -> float:
    """Measure the vertical extent of the drone around its origin.

    @author Vinicius Trindade
    @date Nov 18, 2026
    @brief Bound the model above and below its reported position.
    @param sim - CoppeliaSim remote API proxy
    @param drone - Quadcopter model handle
    @return largest vertical distance from the origin to the model bounds
    """
    lower = sim.getObjectFloatParam(drone, sim.objfloatparam_modelbbox_min_z)
    upper = sim.getObjectFloatParam(drone, sim.objfloatparam_modelbbox_max_z)
    if lower >= upper:
        raise RuntimeError("the Quadcopter has no measurable vertical size")
    return max(abs(lower), abs(upper))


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


def _has_contact(
    sim: object, drone_parts: int, obstacle: int, floor: int,
) -> bool:
    """Check the drone collection against both stationary colliders.

    @author Gustavo Ferreira Dias
    @date Nov 18, 2026
    @brief Detect obstacle or floor contact at the current simulation step.
    @param sim - simulator API proxy
    @param drone_parts - collection containing the drone and attached parts
    @param obstacle - prototype obstacle handle
    @param floor - scene floor handle
    @return whether the drone touches an obstacle or the floor
    """
    return any(
        sim.checkCollision(drone_parts, collider)[0] > 0
        for collider in (obstacle, floor)
    )


def _plan_waypoints(
    voxel_map: VoxelMap, current: Point3D, goal: Point3D,
    clearances: dict[Cell3D, float], minimum_altitude: float,
) -> deque[Point3D]:
    """Choose the next route from the current local map.

    @author Gustavo Ferreira Dias
    @date Nov 18, 2026
    @brief Keep ordered waypoints for a confirmed goal or a reachable frontier.
    @param voxel_map - latest local occupancy evidence
    @param current - measured drone position
    @param goal - requested world-coordinate destination
    @param clearances - physical clearance at each occupied voxel
    @param minimum_altitude - lower bound for candidate cell centers
    @return waypoints from the drone's position to the planned destination
    """
    route = plan_with_clearances(
        voxel_map, current, goal, clearances, minimum_altitude
    )
    if route is None:
        route = plan_to_frontier(
            voxel_map, current, goal, clearances, minimum_altitude
        )
    elif len(route) == 1 or route[-1] != goal:
        route.append(goal)
    return deque(route[1:] if route else ())


def _straight_prefix(
    voxel_map: VoxelMap, current: Point3D, waypoints: deque[Point3D],
    clearances: dict[Cell3D, float], minimum_altitude: float,
) -> int:
    """Find the longest safe prefix of the next straight grid segment.

    @author Gustavo Ferreira Dias
    @date Nov 18, 2026
    @brief Keep each grid turn and shorten the segment if clearance changes.
    @param voxel_map - latest occupancy evidence
    @param current - measured drone position
    @param waypoints - remaining ordered grid centers and optional final goal
    @param clearances - required clearance at each occupied cell
    @param minimum_altitude - lower bound for candidate cell centers
    @return number of consecutive waypoints represented by this segment
    """
    previous = voxel_map.cell_at(current)
    direction = None
    count = 0
    for waypoint in waypoints:
        cell = voxel_map.cell_at(waypoint)
        step = tuple(b - a for a, b in zip(previous, cell))
        if count and step != direction:
            break
        direction = step
        previous = cell
        count += 1
    while count and not segment_is_safe(
        voxel_map, current, waypoints[count - 1], clearances,
        minimum_altitude,
    ):
        count -= 1
    return count


def run(
    goal: Point3D,
    voxel_resolution: float,
    lidar_frequency: float,
    arrival_radius: float,
    maximum_time: float,
    maximum_speed: float = DEFAULT_SPEED,
    acceleration: float = DEFAULT_ACCELERATION,
    tracking_margin: float = DEFAULT_TRACKING_MARGIN,
    include_final_map: bool = False,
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
    @param maximum_speed - maximum reference speed in meters per second
    @param acceleration - reference acceleration and braking magnitude
    @param tracking_margin - measured position overshoot reserved for tracking
    @param include_final_map - include final voxel indices for route analysis
    @return route progress and collision measurements
    """
    if not all(isfinite(axis) for axis in goal):
        raise ValueError("goal coordinates must be finite")
    for value in (
        voxel_resolution, lidar_frequency, arrival_radius, maximum_time,
        maximum_speed, acceleration,
    ):
        if not isfinite(value) or value <= 0:
            raise ValueError("run parameters must be finite and positive")
    if not isfinite(tracking_margin) or tracking_margin < 0:
        raise ValueError("tracking_margin must be finite and nonnegative")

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
    half_height = _model_half_height(sim, drone)
    floor_top = (
        sim.getObjectPosition(floor, sim.handle_world)[2]
        + sim.getObjectFloatParam(floor, sim.objfloatparam_objbbox_max_z)
    )
    minimum_altitude = floor_top + half_height + tracking_margin
    drone_parts = sim.createCollection(0)
    sim.addItemToCollection(drone_parts, sim.handle_tree, drone, 0)
    voxel_map = VoxelMap(voxel_resolution)
    point_count = 0
    distance_traveled = 0.0
    waypoints_reached = 0
    replans = 0
    stops = 0
    trajectory = []
    flight_trace = []
    waypoints = deque()
    segment_end = None
    segment_arrivals = []
    safety_events = []
    hold_position = None
    planning_seconds = 0.0
    collided = False
    status = "time_limit"

    client.setStepping(True)
    sim.startSimulation()
    try:
        dt = sim.getSimulationTimeStep()
        scan_steps = ceil(1 / (lidar_frequency * dt))
        current = tuple(sim.getObjectPosition(drone, sim.handle_world))
        command_target = tuple(sim.getObjectPosition(target, sim.handle_world))
        for _ in range(scan_steps):
            client.step()
            point_count += _observe(sim, drone, sensor, voxel_map)
            position = tuple(sim.getObjectPosition(drone, sim.handle_world))
            speed = dist(current, position) / dt
            current = position
            if _has_contact(sim, drone_parts, obstacle, floor):
                collided = True
                status = "collision"
                break
        start_time = sim.getSimulationTime()
        while not collided:
            now = sim.getSimulationTime()
            if (segment_end is None and is_settled(
                current, goal, speed, arrival_radius, acceleration
            )):
                status = "arrived"
                break
            if now - start_time >= maximum_time:
                break
            planning_start = perf_counter()
            clearances = dict.fromkeys(
                voxel_map.occupied_cells, radius + tracking_margin
            )
            braking = hold_position is not None and not is_settled(
                current, hold_position, speed, arrival_radius, acceleration
            )
            if segment_end is None and not braking:
                if not waypoints:
                    waypoints = _plan_waypoints(
                        voxel_map, current, goal, clearances,
                        minimum_altitude,
                    )
                    replans += 1
                segment_count = _straight_prefix(
                    voxel_map, current, waypoints, clearances,
                    minimum_altitude,
                )
                if segment_count:
                    segment_start = current
                    segment_time = now
                    segment_end = waypoints[segment_count - 1]
            moving = segment_end is not None
            segment_safe = None
            reference_safe = None
            if moving:
                reference = position_reference(
                    segment_start, segment_end, now - segment_time + dt,
                    maximum_speed, acceleration,
                )
                segment_safe = segment_is_safe(
                    voxel_map, current, segment_end, clearances,
                    minimum_altitude,
                )
                reference_safe = (
                    reference == segment_end or segment_is_safe(
                        voxel_map, current, reference, clearances,
                        minimum_altitude,
                    )
                )
                moving = segment_safe and reference_safe
            planning_seconds += perf_counter() - planning_start
            if moving:
                sim.setObjectPosition(target, reference, sim.handle_world)
                command_target = reference
                hold_position = None
            elif not braking:
                if hold_position is None:
                    sim.setObjectPosition(target, current, sim.handle_world)
                    command_target = current
                    stops += 1
                    hold_position = current
                    safety_events.append({
                        "seconds": now - start_time,
                        "position": current,
                        "segment_end": segment_end,
                        "segment_safe": segment_safe,
                        "reference_safe": reference_safe,
                        "current_cell": voxel_map.cell_at(current),
                        "current_cell_free": (
                            voxel_map.cell_at(current) in voxel_map.free_cells
                        ),
                    })
                segment_end = None
                if not waypoints:
                    status = "no_safe_route"
                    break
                waypoints.clear()

            previous_position = current
            client.step()
            point_count += _observe(sim, drone, sensor, voxel_map)
            position = tuple(sim.getObjectPosition(drone, sim.handle_world))
            step_distance = dist(current, position)
            speed = step_distance / dt
            distance_traveled += step_distance
            current = position
            flight_trace.append({
                "seconds": sim.getSimulationTime() - start_time,
                "position": current,
                "target": command_target,
                "speed_mps": speed,
            })
            if _has_contact(sim, drone_parts, obstacle, floor):
                collided = True
                status = "collision"
                break
            turn_stopped = False
            if moving:
                turn_error = dist(current, segment_end)
                turn_tolerance = arrival_radius / 4
                turn_stopped = (
                    segment_end == goal
                    or (turn_error <= turn_tolerance
                        and (has_stopped_forward(
                            segment_start, segment_end,
                            previous_position, current,
                        ) or (turn_error + speed ** 2 / (2 * acceleration)
                              <= turn_tolerance)))
                )
            if (moving and reference == segment_end and turn_stopped
                    and is_settled(
                        current, segment_end, speed, arrival_radius,
                        acceleration,
                    )):
                for _ in range(segment_count):
                    waypoints.popleft()
                waypoints_reached += 1
                trajectory.append(current)
                segment_arrivals.append({
                    "seconds": sim.getSimulationTime() - start_time,
                    "target": segment_end,
                    "position": current,
                    "error_meters": dist(current, segment_end),
                    "speed_mps": speed,
                })
                segment_end = None
        result = {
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
            "flight_trace": flight_trace,
            "segment_arrivals": segment_arrivals,
            "safety_events": safety_events,
            "maximum_speed": maximum_speed,
            "acceleration": acceleration,
            "final_position": current,
            "goal": goal,
            "drone_radius": radius,
            "drone_half_height": half_height,
            "tracking_margin": tracking_margin,
            "minimum_altitude": minimum_altitude,
        }
        if include_final_map:
            result["final_map"] = {
                "resolution": voxel_map.resolution,
                "free_cells": sorted(voxel_map.free_cells),
                "occupied_cells": sorted(voxel_map.occupied_cells),
            }
        return result
    finally:
        sim.stopSimulation()


def main() -> None:
    """Read navigation parameters and write one JSON result.

    @author Vinicius Trindade
    @date Nov 18, 2026
    @brief Execute a one-UAV navigation run in CoppeliaSim.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--launch", action="store_true",
                        help="open a fresh CoppeliaSim prototype scene")
    add_session_arguments(parser)
    parser.add_argument("--goal", required=True, type=float, nargs=3)
    parser.add_argument("--voxel-resolution", required=True, type=float)
    parser.add_argument("--lidar-frequency", required=True, type=float)
    parser.add_argument("--arrival-radius", required=True, type=float)
    parser.add_argument("--maximum-time", required=True, type=float)
    parser.add_argument("--maximum-speed", type=float, default=DEFAULT_SPEED)
    parser.add_argument("--acceleration", type=float,
                        default=DEFAULT_ACCELERATION)
    parser.add_argument("--tracking-margin", type=float,
                        default=DEFAULT_TRACKING_MARGIN)
    parser.add_argument("--include-final-map", action="store_true")
    parser.add_argument("--output", required=True, type=Path)
    arguments = parser.parse_args()
    if not arguments.launch and (
        arguments.headless or arguments.coppelia_root is not None
        or arguments.startup_timeout is not None or arguments.run_timeout is not None
    ):
        parser.error("automatic session options require --launch")
    session = nullcontext()
    if arguments.launch:
        session = simulator_session(
            simulator_root(arguments.coppelia_root),
            arguments.startup_timeout, arguments.run_timeout,
            scene=REPOSITORY_ROOT / "scenes" / "prototype.ttt",
            native=arguments.native, headless=arguments.headless,
        )
    with session:
        result = run(
            tuple(arguments.goal), arguments.voxel_resolution,
            arguments.lidar_frequency, arguments.arrival_radius,
            arguments.maximum_time,
            arguments.maximum_speed, arguments.acceleration,
            arguments.tracking_margin,
            arguments.include_final_map,
        )
    arguments.output.parent.mkdir(parents=True, exist_ok=True)
    arguments.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({
        key: value for key, value in result.items()
        if key not in ("flight_trace", "final_map")
    }, indent=2))


if __name__ == "__main__":
    main()
