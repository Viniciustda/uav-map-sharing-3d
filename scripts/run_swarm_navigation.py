#!/usr/bin/env python3
"""run_swarm_navigation.py: fly a configurable swarm with shared 3D maps.

Author: Vinicius Trindade
Date:   Nov 19, 2026
"""

from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass, field
import json
from math import ceil, dist, isfinite
from pathlib import Path
from time import perf_counter

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

from create_swarm_scene import SCENARIOS, create_scene
from uav_map_sharing import exploration_course, field_station
from uav_map_sharing.coppelia_sensor import read_world_scan
from uav_map_sharing.flight_capture import FlightCapture
from uav_map_sharing.flight_control import body_position, command_reference
from uav_map_sharing.lidar_scan import RangeScanReader
from run_navigation import (
    DEFAULT_ACCELERATION, DEFAULT_SPEED, DEFAULT_TRACKING_MARGIN,
    _model_half_height, _model_radius, _straight_prefix,
)
from uav_map_sharing.map_sharing import (
    AlignmentError, MapSnapshot, SharedMapStore, Strategy,
)
from uav_map_sharing.map_events import MapEventRecorder
from uav_map_sharing.motion_profile import (
    has_stopped_forward, is_settled, position_reference,
)
from uav_map_sharing.path_planner import (
    BoxClearance, obstacle_intersects_segment, plan_to_frontier,
    plan_with_clearances, segment_is_safe,
)
from uav_map_sharing.simulator_session import (
    REPOSITORY_ROOT, add_session_arguments, simulator_root, simulator_session,
)
from uav_map_sharing.swarm_sensor import static_returns
from uav_map_sharing.peer_avoidance import reserve_motions
from uav_map_sharing.voxel_map import Point3D, VoxelMap


@dataclass
class DroneState:
    """Navigation and measurement state for one simulated UAV.

    @author Vinicius Trindade
    @date Nov 19, 2026
    @brief Keep separate control targets, local maps and route progress.
    """

    identifier: int
    drone: int
    target: int
    sensor: int
    parts: int
    goal: Point3D
    radius: float
    half_height: float
    minimum_altitude: float
    store: SharedMapStore
    position: Point3D
    command_target: Point3D
    initial_position: Point3D | None = None
    speed: float = 0.0
    status: str = "running"
    finished_seconds: float | None = None
    terminal_position: Point3D | None = None
    collision_seconds: float | None = None
    waypoints: deque[Point3D] = field(default_factory=deque)
    segment_start: Point3D | None = None
    segment_end: Point3D | None = None
    segment_count: int = 0
    segment_time: float = 0.0
    hold_position: Point3D | None = None
    point_count: int = 0
    distance_meters: float = 0.0
    planning_seconds: float = 0.0
    replans: int = 0
    stops: int = 0
    waypoints_reached: int = 0
    trajectory: list[Point3D] = field(default_factory=list)
    arrivals: list[dict] = field(default_factory=list)
    safety_events: list[dict] = field(default_factory=list)
    planning_events: list[dict] = field(default_factory=list)
    planning_events_output: Path | None = None
    record_peer_evidence: bool = False
    trace: list[dict] = field(default_factory=list)
    reference_handle: int | None = None
    reference_offset: Point3D = (0.0, 0.0, 0.0)
    body_half_height: float = 0.0
    kinematic: bool = False
    range_reader: RangeScanReader | None = None
    peer_waiting: bool = False
    capture: FlightCapture | None = None


def _observe_static(sim: object, state: DroneState,
                    states: list[DroneState]) -> None:
    """Integrate only returns not belonging to another moving UAV.

    @author Vinicius Trindade
    @date Nov 19, 2026
    @brief Keep teammate bodies out of the stationary occupancy layer.
    @param sim - CoppeliaSim remote API proxy
    @param state - observing UAV
    @param states - all UAVs at the current simulation step
    """
    teammate_envelopes = [
        (body_position(other.position, other.reference_offset),
         other.radius, other.body_half_height or other.half_height)
        for other in states if other is not state
    ]
    if state.range_reader is None:
        origin, points = read_world_scan(sim, state.sensor)
        scans = [(origin, points, [])]
    else:
        scans = state.range_reader.read(sim)
    for origin, points, misses in scans:
        accepted = static_returns(
            points, teammate_envelopes, state.store.local_map.resolution,
        )
        state.store.local_map.integrate_scan(origin, accepted, misses)
        if state.capture is not None:
            state.capture.observe(state.identifier, origin, accepted,
                                  state.store.local_map)
        if state.range_reader is None:
            state.store.local_map.mark_robot_pose(state.position, origin)
        else:
            state.store.local_map.mark_robot_pose(origin, origin)
        state.point_count += len(points)


def _exchange(states: list[DroneState], version: int,
              alignment: AlignmentError,
              recorder: MapEventRecorder | None = None,
              seconds: float = 0.0) -> None:
    """Publish one current local-map snapshot to every other UAV.

    @author Vinicius Trindade
    @date Nov 19, 2026
    @brief Apply alignment error only to received map data.
    @param states - all participating UAVs
    @param version - increasing snapshot version
    @param alignment - actual received-map offset and declared bounds
    @param recorder - optional map event writer
    @param seconds - elapsed simulation time at the exchange
    """
    snapshots = [
        MapSnapshot.from_map(
            state.identifier, version, state.store.local_map,
            state.terminal_position or state.position,
        ) for state in states
    ]
    for state in states:
        for snapshot in snapshots:
            if snapshot.source_id != state.identifier:
                state.store.receive(snapshot, alignment)
    if recorder is not None:
        recorder.record(seconds, snapshots, [state.store for state in states])


def _plan(state: DroneState, planning_map: VoxelMap,
          clearances: dict, goal: Point3D,
          seconds: float) -> deque[Point3D]:
    """Choose a known route or a reachable exploration frontier.

    @author Vinicius Trindade
    @date Nov 19, 2026
    @brief Use the same A* and frontier rule for every map strategy.
    @param state - current UAV control state
    @param planning_map - selected local or shared occupancy view
    @param clearances - selected obstacle margins
    @param goal - fixed mission destination
    @param seconds - elapsed mission time at the planning decision
    @return route centers and any exact goal point after the current position
    """
    route = plan_with_clearances(
        planning_map, state.position, goal, clearances,
        state.minimum_altitude,
    )
    selection = "known_route" if route is not None else "frontier"
    if route is None:
        route = plan_to_frontier(
            planning_map, state.position, goal, clearances,
            state.minimum_altitude,
        )
    if route is None:
        selection = "no_route"
    distance_steps = len(route) - 1 if route else None
    if selection == "known_route" and (len(route) == 1 or route[-1] != goal):
        route.append(goal)
    endpoint = route[-1] if route else None
    remaining_steps = (
        sum(abs(first - last) for first, last in zip(
            planning_map.cell_at(endpoint), planning_map.cell_at(goal)
        )) if endpoint is not None else None
    )
    event = {
        "uav_id": state.identifier,
        "seconds": seconds,
        "position": state.position,
        "selection": selection,
        "endpoint": endpoint,
        "distance_steps": distance_steps,
        "remaining_steps": remaining_steps,
        "route": list(route or []),
        "free_voxels": len(planning_map.free_cells),
        "occupied_voxels": len(planning_map.occupied_cells),
        "stops": state.stops,
    }
    if state.record_peer_evidence:
        local = state.store.local_map
        route_cells = {
            planning_map.cell_at(point) for point in (route or [])[1:]
        }
        event["peer_free_route_voxels"] = len(
            (route_cells & planning_map.free_cells).difference(
                local.free_cells, local.occupied_cells,
            )
        )
        event["peer_occupied_voxels"] = len(
            planning_map.occupied_cells.difference(
                local.free_cells, local.occupied_cells,
            )
        )
    state.planning_events.append(event)
    if route is None:
        return deque()
    return deque(route[1:])


def _write_planning_event(state: DroneState) -> None:
    """Append the latest planning decision to the optional result file.

    @author Vinicius Trindade
    @date Nov 19, 2026
    @brief Save one route decision after measuring planning time.
    @param state - UAV state holding the decision and output path
    """
    if state.planning_events_output is not None:
        with state.planning_events_output.open("a") as stream:
            stream.write(json.dumps(state.planning_events[-1]) + "\n")


def _remote_blockers(
    state: DroneState, start: Point3D, end: Point3D,
    clearances: dict,
) -> list[dict]:
    """Identify received occupied cells that touch a rejected segment.

    @author Vinicius Trindade
    @date Nov 19, 2026
    @brief Preserve source identity for a map-induced safety stop.
    @param state - UAV whose route is interrupted
    @param start - measured UAV position
    @param end - rejected segment destination
    @param clearances - current planning clearance for each occupied cell
    @return source-tagged cells touching the rejected segment
    """
    blockers = []
    resolution = state.store.local_map.resolution
    for source_id, (snapshot, alignment) in state.store.received.items():
        for original_cell in snapshot.occupied_cells:
            aligned_cell = state.store._align_cell(
                original_cell, snapshot, alignment,
            )
            if aligned_cell in state.store.local_map.occupied_cells:
                continue
            clearance = clearances.get(aligned_cell)
            if clearance is None or not obstacle_intersects_segment(
                start, end, aligned_cell, resolution, clearance,
            ):
                continue
            center = state.store.local_map.center_of(aligned_cell)
            blockers.append({
                "source_id": source_id,
                "cell": aligned_cell,
                "center": center,
                "distance_to_uav_meters": dist(start, center),
            })
    return blockers


def _local_rejection(
    voxel_map: VoxelMap, start: Point3D, end: Point3D,
    clearances: dict, minimum_altitude: float,
) -> dict:
    """Identify a local condition that rejects a short move.

    @author Vinicius Trindade
    @date Nov 19, 2026
    @brief Record whether local evidence or clearance interrupted flight.
    @param voxel_map - observing UAV's own occupancy grid
    @param start - measured UAV position
    @param end - rejected short reference target
    @param clearances - local obstacle extents
    @param minimum_altitude - minimum route-center height
    @return rejection reason with a cell when one is identifiable
    """
    if min(start[2], end[2]) < minimum_altitude:
        return {"reason": "minimum_altitude"}
    for cell in voxel_map._ray_cells(start, end):
        if cell not in voxel_map.free_cells:
            return {
                "reason": "occupied" if cell in voxel_map.occupied_cells
                else "unknown",
                "cell": cell,
            }
        if voxel_map.center_of(cell)[2] < minimum_altitude:
            return {"reason": "cell_below_minimum_altitude", "cell": cell}
    for cell, clearance in clearances.items():
        if obstacle_intersects_segment(
            start, end, cell, voxel_map.resolution, clearance,
        ):
            return {"reason": "obstacle_clearance", "cell": cell}
    return {"reason": "unidentified"}


def _command(
    sim: object, state: DroneState, strategy: Strategy,
    fixed_margin: float, tracking_margin: float,
    arrival_radius: float, maximum_speed: float,
    acceleration: float, now: float, start_time: float, dt: float,
) -> tuple[bool, Point3D | None]:
    """Update one target after checking local sensing and selected map.

    @author Vinicius Trindade
    @date Nov 19, 2026
    @brief Apply one shared navigation policy to all compared strategies.
    @param sim - CoppeliaSim remote API proxy
    @param state - one UAV's control and map state
    @param strategy - selected map-sharing strategy
    @param fixed_margin - extra margin for shared-fixed strategy
    @param tracking_margin - physical tracking margin in meters
    @param arrival_radius - final position tolerance in meters
    @param maximum_speed - reference speed in meters per second
    @param acceleration - reference acceleration in meters per second squared
    @param now - current simulation time in seconds
    @param start_time - simulation time at the end of the initial scan
    @param dt - simulation step in seconds
    @return whether the UAV is moving and its current segment target
    """
    if state.status != "running":
        return False, None
    if state.segment_end is None and is_settled(
        state.position, state.goal, state.speed, arrival_radius, acceleration
    ):
        state.status = "arrived"
        return False, None
    started = perf_counter()
    planning_map, clearances = state.store.planning_view(
        strategy, state.radius + tracking_margin, fixed_margin,
        state.half_height + tracking_margin,
    )
    local_clearances = dict.fromkeys(
        state.store.local_map.occupied_cells,
        BoxClearance(
            state.radius + tracking_margin,
            state.half_height + tracking_margin,
        ),
    )
    braking = state.hold_position is not None and not is_settled(
        state.position, state.hold_position, state.speed,
        arrival_radius, acceleration,
    )
    if state.segment_end is None and not braking:
        if not state.waypoints:
            state.waypoints = _plan(
                state, planning_map, clearances, state.goal,
                now - start_time,
            )
            state.replans += 1
            state.planning_seconds += perf_counter() - started
            _write_planning_event(state)
            started = perf_counter()
        state.segment_count = _straight_prefix(
            planning_map, state.position, state.waypoints,
            clearances, state.minimum_altitude,
        )
        if state.segment_count:
            state.segment_start = state.position
            state.segment_time = now
            state.segment_end = state.waypoints[state.segment_count - 1]
    moving = state.segment_end is not None
    segment_safe = None
    reference_safe = None
    if moving:
        reference = position_reference(
            state.segment_start, state.segment_end,
            now - state.segment_time + dt, maximum_speed, acceleration,
        )
        segment_safe = segment_is_safe(
            planning_map, state.position, state.segment_end,
            clearances, state.minimum_altitude,
        )
        reference_safe = segment_is_safe(
            state.store.local_map, state.position, reference,
            local_clearances, state.minimum_altitude,
        )
        moving = segment_safe and reference_safe
    state.planning_seconds += perf_counter() - started
    if moving:
        if not state.kinematic:
            command_reference(
                sim, state.drone, state.target, reference,
                state.reference_offset, False,
            )
        state.command_target = reference
        state.hold_position = None
    elif not braking:
        if state.hold_position is None:
            event = {
                "seconds": now - start_time,
                "position": state.position,
                "segment_end": state.segment_end,
                "segment_safe": segment_safe,
                "reference_safe": reference_safe,
                "current_cell_free": (
                    state.store.local_map.cell_at(state.position)
                    in state.store.local_map.free_cells
                ),
            }
            if segment_safe is False and state.segment_end is not None:
                event["remote_blockers"] = _remote_blockers(
                    state, state.position, state.segment_end, clearances,
                )
            if reference_safe is False:
                event["local_rejection"] = _local_rejection(
                    state.store.local_map, state.position, reference,
                    local_clearances, state.minimum_altitude,
                )
            state.safety_events.append(event)
            if not state.kinematic:
                command_reference(
                    sim, state.drone, state.target, state.position,
                    state.reference_offset, False,
                )
            state.command_target = state.position
            state.hold_position = state.position
            state.stops += 1
        state.segment_end = None
        if not state.waypoints:
            state.status = "no_safe_route"
        state.waypoints.clear()
    return moving, state.segment_end



def _reserve_swarm_step(
    sim: object, states: list[DroneState], commands: list,
    now: float, start_time: float, dt: float,
) -> None:
    """Resolve peer conflicts before applying any kinematic position.

    @author Vinicius Trindade
    @date Nov 20, 2026
    @brief Reserve simultaneous body segments in ascending UAV order.
    @param sim - CoppeliaSim API proxy
    @param states - UAV states ordered by identifier
    @param commands - mutable motion flags for the next simulation step
    @param now - current simulation time
    @param start_time - mission start time
    @param dt - duration of the next step
    """
    starts = [body_position(s.position, s.reference_offset) for s in states]
    proposed = [body_position(s.command_target, s.reference_offset)
                if s.status == "running" else starts[index]
                for index, s in enumerate(states)]
    extents = [(s.radius, s.radius, s.body_half_height) for s in states]
    approved, held = reserve_motions(starts, proposed, extents)
    for index, state in enumerate(states):
        if index in held:
            if not state.peer_waiting:
                state.stops += 1
                state.safety_events.append({
                    "seconds": now - start_time,
                    "position": state.position,
                    "reason": "peer_reservation",
                })
            state.segment_start = state.position
            state.segment_time = now + dt
            commands[index] = (False, None)
        state.peer_waiting = index in held
        state.command_target = tuple(value + offset for value, offset in zip(
            approved[index], state.reference_offset,
        ))
        command_reference(
            sim, state.drone, state.target, state.command_target,
            state.reference_offset, True,
        )


def _record_step(
    sim: object, state: DroneState, previous: Point3D,
    moving: bool, segment_end: Point3D | None,
    arrival_radius: float, acceleration: float,
    start_time: float, dt: float,
) -> None:
    """Measure motion and release a segment after bounded braking.

    @author Vinicius Trindade
    @date Nov 19, 2026
    @brief Match the one-UAV turn and arrival rule after each shared step.
    @param sim - CoppeliaSim remote API proxy
    @param state - one UAV's control and map state
    @param previous - measured position before the step
    @param moving - whether a segment command was issued
    @param segment_end - active segment destination if moving
    @param arrival_radius - final position tolerance in meters
    @param acceleration - reference braking acceleration
    @param start_time - mission start after the initial scan
    @param dt - simulation step in seconds
    """
    position = tuple(sim.getObjectPosition(
        state.reference_handle if state.reference_handle is not None
        else state.drone, sim.handle_world,
    ))
    displacement = dist(previous, position)
    state.position = position
    state.speed = displacement / dt
    state.distance_meters += displacement
    state.trace.append({
        "seconds": sim.getSimulationTime() - start_time,
        "position": position,
        "target": state.command_target,
        "speed_mps": state.speed,
    })
    if not moving or segment_end is None:
        return
    turn_error = dist(position, segment_end)
    turn_tolerance = arrival_radius / 4
    turn_stopped = (
        segment_end == state.goal
        or (turn_error <= turn_tolerance and (
            has_stopped_forward(
                state.segment_start, segment_end, previous, position,
            ) or turn_error + state.speed ** 2 / (2 * acceleration)
            <= turn_tolerance
        ))
    )
    if (state.command_target == segment_end and turn_stopped
            and is_settled(
                position, segment_end, state.speed,
                arrival_radius, acceleration,
            )):
        for _ in range(state.segment_count):
            state.waypoints.popleft()
        state.waypoints_reached += 1
        state.trajectory.append(position)
        state.arrivals.append({
            "seconds": sim.getSimulationTime() - start_time,
            "target": segment_end,
            "position": position,
            "error_meters": turn_error,
            "speed_mps": state.speed,
        })
        state.segment_end = None


def _collided(sim: object, state: DroneState,
              obstacles: list[int], floor: int,
              states: list[DroneState]) -> bool:
    """Check stationary geometry and every other drone collection.

    @author Vinicius Trindade
    @date Nov 19, 2026
    @brief Use identical physical contact checks for all strategies.
    @param sim - CoppeliaSim remote API proxy
    @param state - drone whose contact is checked
    @param obstacles - every fixed obstacle in the scene
    @param floor - scene floor handle
    @param states - all UAV states, including this drone
    @return whether this drone has detected contact
    """
    colliders = [*obstacles, floor]
    colliders.extend(other.parts for other in states if other is not state)
    return any(
        sim.checkCollision(state.parts, collider)[0] > 0
        for collider in colliders
    )


def _finish(state: DroneState, status: str, seconds: float) -> None:
    """Freeze one UAV's mission measurements at its terminal event.

    @author Vinicius Trindade
    @date Nov 19, 2026
    @brief Record the terminal status, time and position together.
    @param state - UAV reaching a terminal condition
    @param status - terminal mission status
    @param seconds - elapsed mission time when the status occurred
    """
    state.status = status
    state.finished_seconds = seconds
    state.terminal_position = state.position


def run(
    drone_count: int, strategy: Strategy, resolution: float,
    lidar_frequency: float, maximum_time: float,
    arrival_radius: float, maximum_speed: float,
    acceleration: float, tracking_margin: float,
    fixed_margin: float, alignment: AlignmentError,
    goal_distance_widths: float, scenario: str,
    lateral_start_offset_widths: float = 0.0,
    include_final_map: bool = False,
    planning_events_output: Path | None = None,
    motion_model: str = "dynamic",
    sensor_range_widths: float = 10.0,
    map_events_output: Path | None = None,
    capture_directory: Path | None = None,
) -> dict:
    """Fly all UAVs in synchronized simulation steps.

    @author Vinicius Trindade
    @date Nov 19, 2026
    @brief Compare one map-use strategy while keeping control identical.
    @param drone_count - number of UAVs present in the scene
    @param strategy - local, shared, fixed or adaptive map use
    @param resolution - voxel edge length in meters
    @param lidar_frequency - installed sensor rotation frequency
    @param maximum_time - simulated mission duration in seconds
    @param arrival_radius - destination tolerance in meters
    @param maximum_speed - reference speed in meters per second
    @param acceleration - reference acceleration in meters per second squared
    @param tracking_margin - measured physical tracking margin
    @param fixed_margin - remote obstacle margin for fixed strategy
    @param alignment - injected offset and declared uncertainty
    @param goal_distance_widths - forward goal distance in model widths
    @param scenario - selected scene obstacle layout
    @param lateral_start_offset_widths - lateral offset of starts from goals
    @param include_final_map - whether to save final local voxel indices
    @param planning_events_output - optional incremental route record
    @param motion_model - stock dynamics or fixed-attitude kinematic motion
    @param sensor_range_widths - radial integration horizon in measured UAV widths
    @param map_events_output - optional occupancy and snapshot receipt log
    @param capture_directory - optional new field station recording directory
    @return per-UAV mission status and trajectory measurements
    """
    values = (resolution, lidar_frequency, maximum_time, arrival_radius,
              maximum_speed, acceleration, goal_distance_widths)
    if motion_model not in ("dynamic", "kinematic"):
        raise ValueError("unknown motion model")
    if drone_count < 1 or any(not isfinite(value) or value <= 0
                              for value in values):
        raise ValueError("count and positive parameters must be valid")
    if (scenario == exploration_course.SCENARIO
            and drone_count != exploration_course.DRONE_COUNT):
        raise ValueError("the exploration course requires three UAVs")
    if any(not isfinite(value) or value < 0 for value in (
        tracking_margin, fixed_margin,
    )):
        raise ValueError("margins must be finite and nonnegative")
    if (not isfinite(lateral_start_offset_widths)
            or abs(lateral_start_offset_widths) >= 2):
        raise ValueError("start offset must remain within half a lane spacing")
    if map_events_output is not None:
        map_events_output = map_events_output.resolve()
        if not map_events_output.is_relative_to(REPOSITORY_ROOT / "results"):
            raise ValueError("map events must be inside results/")
        if (planning_events_output is not None
                and map_events_output == planning_events_output.resolve()):
            raise ValueError("map and planning events require separate files")
    if planning_events_output is not None:
        planning_events_output = planning_events_output.resolve()
        if not planning_events_output.is_relative_to(
            REPOSITORY_ROOT / "results"
        ):
            raise ValueError("planning events must be inside results/")
        planning_events_output.parent.mkdir(parents=True, exist_ok=True)
        with planning_events_output.open("x"):
            pass
    recorder = (
        MapEventRecorder(map_events_output)
        if map_events_output is not None else None
    )
    client = RemoteAPIClient()
    sim = client.require("sim")
    drones = [sim.getObject(f"/uav_{index}")
              for index in range(1, drone_count + 1)]
    targets = [sim.getObject("./target", {"proxy": drone})
               for drone in drones]
    sensors = [sim.getObject(f"/lidar_{index}")
               for index in range(1, drone_count + 1)]
    if scenario == exploration_course.SCENARIO:
        obstacle_names = [
            exploration_course.obstacle_name(name)
            for name, _, _ in exploration_course.OBSTACLES
        ]
    elif scenario == field_station.SCENARIO:
        shapes = sim.getObjectsInTree(sim.handle_scene, sim.sceneobject_shape)
        aliases = (sim.getObjectAlias(handle) for handle in shapes)
        obstacle_names = [name for name in aliases if name.startswith("station_")]
    elif scenario == "open":
        obstacle_names = []
    else:
        obstacle_names = [
            f"obstacle_{index}" for index in range(1, drone_count + 1)
        ]
    obstacles = [sim.getObject(f"/{name}") for name in obstacle_names]
    floor = sim.getObject("/Floor")
    capture = None
    if capture_directory is not None:
        if scenario != field_station.SCENARIO:
            raise ValueError("the capture camera is framed for field_station")
        floor_shapes = sim.getObjectsInTree(floor, sim.sceneobject_shape)
        capture = FlightCapture(sim, capture_directory, resolution,
                                [*obstacles, *floor_shapes])
    if scenario == field_station.SCENARIO:
        fixture_collection = sim.createCollection(0)
        for obstacle in obstacles:
            sim.addItemToCollection(fixture_collection, sim.handle_single,
                                    obstacle, 0)
        obstacles = [fixture_collection]
    floor_top = (
        sim.getObjectPosition(floor, sim.handle_world)[2]
        + sim.getObjectFloatParam(floor, sim.objfloatparam_objbbox_max_z)
    )
    states = []
    for identifier, (drone, target, sensor) in enumerate(
        zip(drones, targets, sensors), start=1
    ):
        radius = _model_radius(sim, drone)
        half_height = _model_half_height(sim, drone)
        width = (
            sim.getObjectFloatParam(drone, sim.objfloatparam_modelbbox_max_x)
            - sim.getObjectFloatParam(drone, sim.objfloatparam_modelbbox_min_x)
        )
        position = tuple(sim.getObjectPosition(drone, sim.handle_world))
        original_half_height = half_height
        offset = (0.0, 0.0, 0.0)
        reference_handle = drone
        if motion_model == "kinematic":
            sensor_position = tuple(sim.getObjectPosition(sensor, sim.handle_world))
            offset = tuple(value - center for value, center in zip(
                sensor_position, position,
            ))
            half_height = max(abs(
                sim.getObjectFloatParam(drone, bound) - offset[2]
            ) for bound in (
                sim.objfloatparam_modelbbox_min_z,
                sim.objfloatparam_modelbbox_max_z,
            ))
            position = sensor_position
            reference_handle = sensor
            sim.setObjectParent(target, sim.handle_world, True)
        parts = sim.createCollection(0)
        sim.addItemToCollection(parts, sim.handle_tree, drone, 0)
        local_map = VoxelMap(resolution)
        goal = (position[0] + goal_distance_widths * width,
                position[1] - lateral_start_offset_widths * width, position[2])
        if scenario == exploration_course.SCENARIO:
            goal = exploration_course.goal(
                identifier, position, width, goal_distance_widths,
                lateral_start_offset_widths,
            )
        states.append(DroneState(
            identifier, drone, target, sensor, parts, goal,
            radius, half_height, floor_top + half_height + tracking_margin,
            SharedMapStore(identifier, local_map), position,
            tuple(sim.getObjectPosition(target, sim.handle_world)),
        ))
        states[-1].capture = capture
        states[-1].planning_events_output = planning_events_output
        states[-1].record_peer_evidence = recorder is not None
        states[-1].reference_handle = reference_handle
        states[-1].reference_offset = offset
        states[-1].body_half_height = original_half_height
        states[-1].kinematic = motion_model == "kinematic"
        states[-1].command_target = position
        if states[-1].kinematic:
            states[-1].range_reader = RangeScanReader(
                sim, sensor, sensor_range_widths * width,
            )
    client.setStepping(True)
    sim.startSimulation()
    timed_out = False
    try:
        dt = sim.getSimulationTimeStep()
        if not isfinite(dt) or dt <= 0:
            raise RuntimeError("simulation step must be finite and positive")
        scan_steps = ceil(1 / (lidar_frequency * dt))
        for _ in range(scan_steps):
            client.step()
            for state in states:
                state.position = tuple(
                    sim.getObjectPosition(state.reference_handle, sim.handle_world)
                )
            for state in states:
                if state.status != "running":
                    continue
                _observe_static(sim, state, states)
                if _collided(sim, state, obstacles, floor, states):
                    state.collision_seconds = 0.0
                    _finish(state, "collision", 0.0)
        _exchange(states, 1, alignment, recorder)
        if capture is not None:
            capture.publish(sim, states, 1, 0.0)
        for state in states:
            state.initial_position = state.position
        start_time = sim.getSimulationTime()
        step_index = 0
        while sim.getSimulationTime() - start_time < maximum_time and any(
            state.status == "running" for state in states
        ):
            now = sim.getSimulationTime()
            commands = [
                _command(
                    sim, state, strategy, fixed_margin, tracking_margin,
                    arrival_radius, maximum_speed, acceleration, now,
                    start_time, dt,
                ) for state in states
            ]
            if motion_model == "kinematic":
                _reserve_swarm_step(sim, states, commands, now, start_time, dt)
            for state in states:
                if state.status != "running" and state.finished_seconds is None:
                    _finish(state, state.status, now - start_time)
            previous = [state.position for state in states]
            client.step()
            step_index += 1
            for state in states:
                state.position = tuple(
                    sim.getObjectPosition(state.reference_handle, sim.handle_world)
                )
            for state, old_position, (moving, segment_end) in zip(
                states, previous, commands
            ):
                if state.finished_seconds is not None:
                    if (state.collision_seconds is None
                            and _collided(sim, state, obstacles, floor, states)):
                        state.collision_seconds = (
                            sim.getSimulationTime() - start_time
                        )
                    continue
                _observe_static(sim, state, states)
                _record_step(
                    sim, state, old_position, moving, segment_end,
                    arrival_radius, acceleration, start_time, dt,
                )
                if _collided(sim, state, obstacles, floor, states):
                    state.collision_seconds = (
                        sim.getSimulationTime() - start_time
                    )
                    _finish(
                        state, "collision", sim.getSimulationTime() - start_time
                    )
            if step_index % scan_steps == 0:
                _exchange(
                    states, 1 + step_index // scan_steps, alignment,
                    recorder, step_index * dt,
                )
                if capture is not None:
                    capture.publish(sim, states, 1 + step_index // scan_steps,
                                    step_index * dt)
        elapsed = sim.getSimulationTime() - start_time
        drones_result = []
        for state in states:
            if state.status == "running":
                _finish(state, "time_limit", elapsed)
            drones_result.append({
                "uav_id": state.identifier,
                "status": state.status,
                "collided": state.collision_seconds is not None,
                "collision_seconds": state.collision_seconds,
                "goal": state.goal,
                "body_radius": state.radius,
                "body_half_height": state.body_half_height,
                "reference_half_height": state.half_height,
                "reference_offset": state.reference_offset,
                "body_goal": body_position(state.goal, state.reference_offset),
                "body_final_position": body_position(
                    state.terminal_position, state.reference_offset,
                ),
                "minimum_altitude": state.minimum_altitude,
                "initial_position": state.initial_position,
                "final_position": state.terminal_position,
                "distance_meters": state.distance_meters,
                "flight_seconds": state.finished_seconds,
                "planning_seconds": state.planning_seconds,
                "stops": state.stops,
                "replans": state.replans,
                "waypoints_reached": state.waypoints_reached,
                "point_count": state.point_count,
                "local_free_voxels": len(state.store.local_map.free_cells),
                "local_occupied_voxels": len(
                    state.store.local_map.occupied_cells
                ),
                "received_maps": len(state.store.received),
                "trajectory": state.trajectory,
                "segment_arrivals": state.arrivals,
                "safety_events": state.safety_events,
                "planning_events": state.planning_events,
                "flight_trace": state.trace,
            })
            if include_final_map:
                drones_result[-1]["final_map"] = {
                    "free_cells": sorted(state.store.local_map.free_cells),
                    "occupied_cells": sorted(
                        state.store.local_map.occupied_cells
                    ),
                }
        return {
            "motion_model": motion_model,
            "navigation_reference": (
                "lidar_origin" if motion_model == "kinematic" else "body_origin"
            ),
            "strategy": strategy.value,
            "scenario": scenario,
            "lateral_start_offset_widths": lateral_start_offset_widths,
            "drone_count": drone_count,
            "scan_steps": scan_steps,
            "simulation_seconds": elapsed,
            "voxel_resolution": resolution,
            "tracking_margin": tracking_margin,
            "maximum_speed": maximum_speed,
            "acceleration": acceleration,
            "fixed_margin": fixed_margin,
            "alignment": {
                "translation": alignment.translation,
                "yaw": alignment.yaw,
                "translation_bound": alignment.translation_bound,
                "yaw_bound": alignment.yaw_bound,
            },
            "drones": drones_result,
        }
    except TimeoutError:
        timed_out = True
        raise
    finally:
        if not timed_out:
            sim.stopSimulation()


def main() -> None:
    """Create a swarm scene and save one reproducible navigation run.

    @author Vinicius Trindade
    @date Nov 19, 2026
    @brief Read all experimental settings from the command line.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    add_session_arguments(parser)
    parser.add_argument("--drone-count", type=int, default=3)
    parser.add_argument("--strategy", choices=[s.value for s in Strategy],
                        required=True)
    parser.add_argument("--motion-model", choices=("kinematic", "dynamic"),
                        default="kinematic")
    parser.add_argument("--sensor-range-widths", type=float, default=10.0)
    parser.add_argument("--voxel-resolution", type=float, default=None)
    parser.add_argument("--lidar-frequency", type=float, default=5)
    parser.add_argument("--maximum-time", type=float, required=True)
    parser.add_argument("--arrival-radius", type=float, default=None)
    parser.add_argument("--maximum-speed", type=float, default=None)
    parser.add_argument("--acceleration", type=float,
                        default=DEFAULT_ACCELERATION)
    parser.add_argument("--tracking-margin", type=float, default=None)
    parser.add_argument("--fixed-margin", type=float, required=True)
    parser.add_argument("--translation", type=float, nargs=3,
                        default=(0.0, 0.0, 0.0))
    parser.add_argument("--yaw", type=float, default=0.0)
    parser.add_argument("--translation-bound", type=float, default=0.0)
    parser.add_argument("--yaw-bound", type=float, default=0.0)
    parser.add_argument("--goal-distance-widths", type=float, default=5)
    parser.add_argument("--scenario", choices=SCENARIOS,
                        default="occluded")
    parser.add_argument("--obstacle-width-widths", type=float, default=1.0)
    parser.add_argument("--lateral-start-offset-widths", type=float,
                        default=0.0)
    parser.add_argument("--include-final-map", action="store_true")
    parser.add_argument("--planning-events-output", type=Path)
    parser.add_argument("--map-events-output", type=Path)
    parser.add_argument("--capture-directory", type=Path,
                        help="new directory for field station footage and LiDAR")
    parser.add_argument("--output", type=Path,
                        default=Path("results/swarm_navigation.json"))
    arguments = parser.parse_args()
    if not 1 <= arguments.drone_count <= 6:
        parser.error("--drone-count must be between 1 and 6")
    if (arguments.scenario == exploration_course.SCENARIO
            and arguments.drone_count != exploration_course.DRONE_COUNT):
        parser.error("--scenario exploration requires three UAVs")
    if (not isfinite(arguments.lateral_start_offset_widths)
            or abs(arguments.lateral_start_offset_widths) >= 2):
        parser.error("start offset must remain within half a lane spacing")
    output = arguments.output.resolve()
    if not output.is_relative_to(REPOSITORY_ROOT):
        parser.error("--output must be inside this repository")
    events_output = (arguments.planning_events_output.resolve()
                     if arguments.planning_events_output is not None else None)
    if events_output is not None:
        if not events_output.is_relative_to(REPOSITORY_ROOT / "results"):
            parser.error("--planning-events-output must be inside results/")
        if events_output == output or events_output.exists():
            parser.error("--planning-events-output must be a new file")
    map_output = arguments.map_events_output
    if map_output is not None:
        map_output = map_output.resolve()
        if not map_output.is_relative_to(REPOSITORY_ROOT / "results"):
            parser.error("--map-events-output must be inside results/")
        if map_output in (output, events_output) or map_output.exists():
            parser.error("--map-events-output must be a new file")
    if arguments.capture_directory is not None:
        capture_path = arguments.capture_directory.resolve()
        if (arguments.scenario != field_station.SCENARIO
                or not capture_path.is_relative_to(REPOSITORY_ROOT)
                or capture_path.exists()):
            parser.error("capture requires field_station and a new project directory")
    alignment = AlignmentError(
        tuple(arguments.translation), arguments.yaw,
        arguments.translation_bound, arguments.yaw_bound,
    )
    root = simulator_root(arguments.coppelia_root)
    with simulator_session(
        root, arguments.startup_timeout, arguments.run_timeout,
        native=arguments.native, headless=arguments.headless,
    ):
        scene_name = "navigation"
        if arguments.scenario in (exploration_course.SCENARIO, field_station.SCENARIO):
            scene_name = arguments.scenario
        scene_path = (REPOSITORY_ROOT / ".runtime"
                      / f"swarm_{scene_name}_{arguments.drone_count}.ttt")
        scene = create_scene(
            root, scene_path, arguments.drone_count,
            arguments.scenario, arguments.obstacle_width_widths,
            arguments.lateral_start_offset_widths,
            arguments.motion_model,
            arguments.sensor_range_widths, arguments.voxel_resolution,
            arguments.lidar_frequency,
        )
        resolution = (arguments.voxel_resolution if arguments.voxel_resolution
                      is not None else scene["drone_width"] / 4)
        arrival_radius = (arguments.arrival_radius
                          if arguments.arrival_radius is not None
                          else resolution / 2)
        maximum_speed = arguments.maximum_speed
        if maximum_speed is None:
            maximum_speed = (resolution * arguments.lidar_frequency
                             if arguments.motion_model == "kinematic"
                             else DEFAULT_SPEED)
        tracking_margin = arguments.tracking_margin
        if tracking_margin is None:
            tracking_margin = (0.0 if arguments.motion_model == "kinematic"
                               else DEFAULT_TRACKING_MARGIN)
        result = run(
            arguments.drone_count, Strategy(arguments.strategy), resolution,
            arguments.lidar_frequency, arguments.maximum_time,
            arrival_radius, maximum_speed, arguments.acceleration,
            tracking_margin, arguments.fixed_margin, alignment,
            arguments.goal_distance_widths, arguments.scenario,
            arguments.lateral_start_offset_widths,
            arguments.include_final_map,
            events_output,
            arguments.motion_model,
            arguments.sensor_range_widths,
            map_output,
            arguments.capture_directory,
        )
        result["obstacle_width_widths"] = arguments.obstacle_width_widths
        result["sensor_range_meters"] = scene["sensor_range_meters"]
        result["lidar_frequency_hz"] = arguments.lidar_frequency
        result["obstacle_heights_widths"] = scene["obstacle_heights_widths"]
        if "obstacles" in scene:
            result["obstacles"] = scene["obstacles"]
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps({
        **result,
        "drones": [
            {key: value for key, value in drone.items()
             if key not in (
                 "flight_trace", "safety_events", "planning_events",
                 "final_map",
             )}
            for drone in result["drones"]
        ],
    }, indent=2))


if __name__ == "__main__":
    main()
