#!/usr/bin/env python3
"""create_swarm_scene.py: build a configurable CoppeliaSim UAV scene.

Author: Vinicius Trindade
Date:   Nov 18, 2026
"""

from __future__ import annotations

import argparse
from math import isfinite
from pathlib import Path

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

from uav_map_sharing import exploration_course, field_station
from uav_map_sharing.flight_capture import camera_matrix
from uav_map_sharing.flight_control import configure_kinematic_model
from uav_map_sharing.lidar_scan import configure_range_sensor, configure_sensor_frequency


SCENARIOS = ("open", "occluded", "multi_height", exploration_course.SCENARIO,
             field_station.SCENARIO)


def create_scene(
    coppelia_root: Path, output: Path, drone_count: int,
    scenario: str = "occluded", obstacle_width_widths: float = 1.0,
    lateral_start_offset_widths: float = 0.0,
    motion_model: str = "dynamic",
    sensor_range_widths: float = 10.0,
    voxel_resolution: float | None = None,
    lidar_frequency: float = 5.0,
) -> dict:
    """Load separate stock quadcopters and VPL-16 sensors into one scene.

    @author Vinicius Trindade
    @date Nov 18, 2026
    @brief Build a small multi-drone scene from installed CoppeliaSim models.
    @param coppelia_root - root of the installed simulator
    @param output - saved scene path inside this repository
    @param drone_count - number of independent quadcopters
    @param scenario - open, occluded, multi-height or exploration layout
    @param obstacle_width_widths - obstacle lateral size in drone widths
    @param lateral_start_offset_widths - lateral start offset from each lane
    @param motion_model - stock dynamics or fixed-attitude kinematic motion
    @param sensor_range_widths - radial sensor horizon in measured UAV widths
    @param voxel_resolution - optional mapping voxel edge for ray spacing
    @param lidar_frequency - sensor rotations per second, stock default 5 Hz
    @return measured model width and created drone positions
    """
    if drone_count < 1:
        raise ValueError("drone_count must be positive")
    if motion_model not in ("dynamic", "kinematic"):
        raise ValueError("unknown motion model")
    if voxel_resolution is not None and (
        not isfinite(voxel_resolution) or voxel_resolution <= 0
    ):
        raise ValueError("voxel resolution must be finite and positive")
    if not isfinite(sensor_range_widths) or sensor_range_widths <= 0:
        raise ValueError("sensor range must be finite and positive")
    if scenario not in SCENARIOS:
        raise ValueError("unknown scene scenario")
    if (scenario == exploration_course.SCENARIO
            and drone_count != exploration_course.DRONE_COUNT):
        raise ValueError("the exploration course requires three UAVs")
    if not 0 < obstacle_width_widths < 4:
        raise ValueError("obstacle width must leave a positive geometric gap")
    if (not isfinite(lateral_start_offset_widths)
            or abs(lateral_start_offset_widths) >= 2):
        raise ValueError("start offset must remain within half a lane spacing")
    client = RemoteAPIClient()
    sim = client.require("sim")
    if sim.getSimulationState() != sim.simulation_stopped:
        raise RuntimeError("stop the simulation before building a scene")
    existing_aliases = {
        sim.getObjectAlias(handle)
        for handle in sim.getObjectsInTree(sim.handle_scene)
    }
    if any(alias.startswith(("uav_", "lidar_", "target")) for alias in existing_aliases):
        raise RuntimeError("build the swarm in a fresh CoppeliaSim scene")

    models = coppelia_root / "models"
    positions = []
    lane_centers = []
    obstacle_heights_widths = []
    drone_width = None
    for drone_index in range(drone_count):
        drone = sim.loadModel(str(models / "robots/mobile/Quadcopter.ttm"))
        if drone_width is None:
            minimum = sim.getObjectFloatParam(
                drone, sim.objfloatparam_modelbbox_min_x
            )
            maximum = sim.getObjectFloatParam(
                drone, sim.objfloatparam_modelbbox_max_x
            )
            drone_width = maximum - minimum
            if drone_width <= 0:
                raise RuntimeError("the Quadcopter has no measurable width")
        drone_id = drone_index + 1
        sim.setObjectAlias(drone, f"uav_{drone_id}")
        lane_center = 4 * drone_width * drone_index
        position = [
            0, lane_center + lateral_start_offset_widths * drone_width,
            drone_width,
        ]
        sim.setObjectPosition(drone, position)
        target = sim.getObject("./target", {"proxy": drone})
        sim.setObjectPosition(target, position)
        if motion_model == "kinematic":
            configure_kinematic_model(sim, drone)
        positions.append(position)
        lane_centers.append(lane_center)

        lidar = sim.loadModel(
            str(models / "components/sensors/velodyne VPL-16.ttm")
        )
        sim.setObjectAlias(lidar, f"lidar_{drone_id}")
        sim.setObjectParent(lidar, drone, False)
        sim.setObjectPosition(lidar, [0, 0, drone_width / 2], drone)
        configure_sensor_frequency(sim, lidar, lidar_frequency)
        if motion_model == "kinematic":
            configure_range_sensor(
                sim, lidar, voxel_resolution or drone_width / 4,
                sensor_range_widths * drone_width,
            )

        if scenario in ("occluded", "multi_height"):
            height_widths = (
                2 if scenario == "occluded" else 1 + drone_index % 3
            )
            height = height_widths * drone_width
            obstacle_heights_widths.append(height_widths)
            obstacle = sim.createPrimitiveShape(
                sim.primitiveshape_cuboid,
                [drone_width, obstacle_width_widths * drone_width, height],
            )
            sim.setObjectAlias(obstacle, f"obstacle_{drone_id}")
            sim.setObjectPosition(
                obstacle, [3 * drone_width, lane_center, height / 2]
            )

    course_obstacles = []
    if scenario == exploration_course.SCENARIO:
        course_obstacles = exploration_course.geometry(drone_width)
        for obstacle in course_obstacles:
            handle = sim.createPrimitiveShape(
                sim.primitiveshape_cuboid, obstacle["size"],
            )
            sim.setObjectAlias(handle, obstacle["name"])
            sim.setObjectPosition(handle, obstacle["center"])

    if scenario == field_station.SCENARIO:
        course_obstacles = field_station.add_field_station(sim)
        camera = sim.getObject("/DefaultCamera", {"noError": True})
        if camera >= 0:
            sim.setObjectMatrix(camera, camera_matrix(
                field_station.CAMERA_EYE, field_station.CAMERA_AIM,
            ))

    scene_bytes = sim.saveScene()
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_bytes(scene_bytes)
    return {
        "drone_width": drone_width,
        "positions": positions,
        "lane_centers": lane_centers,
        "scenario": scenario,
        "motion_model": motion_model,
        "sensor_range_meters": sensor_range_widths * drone_width,
        "obstacle_width_widths": obstacle_width_widths,
        "lateral_start_offset_widths": lateral_start_offset_widths,
        "obstacle_heights_widths": obstacle_heights_widths,
        **({"obstacles": course_obstacles} if course_obstacles else {}),
    }


def main() -> None:
    """Read scene settings and save the resulting scene.

    @author Vinicius Trindade
    @date Nov 18, 2026
    @brief Create a configurable swarm scene through ZeroMQ.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--coppelia-root", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--drone-count", type=int, default=3)
    parser.add_argument("--motion-model", choices=("dynamic", "kinematic"),
                        default="dynamic")
    parser.add_argument("--sensor-range-widths", type=float, default=10.0)
    parser.add_argument("--voxel-resolution", type=float)
    parser.add_argument("--lidar-frequency", type=float, default=5.0)
    parser.add_argument("--scenario", choices=SCENARIOS,
                        default="occluded")
    parser.add_argument("--obstacle-width-widths", type=float, default=1.0)
    parser.add_argument("--lateral-start-offset-widths", type=float,
                        default=0.0)
    arguments = parser.parse_args()
    result = create_scene(
        arguments.coppelia_root, arguments.output, arguments.drone_count,
        arguments.scenario, arguments.obstacle_width_widths,
        arguments.lateral_start_offset_widths,
        arguments.motion_model, arguments.sensor_range_widths,
        arguments.voxel_resolution, arguments.lidar_frequency,
    )
    print(f"Saved {arguments.output}: {result}")


if __name__ == "__main__":
    main()
