#!/usr/bin/env python3
"""create_prototype_scene.py: build the first CoppeliaSim UAV scene.

Author: Vinicius Trindade
Date:   Nov 17, 2026
"""

from __future__ import annotations

import argparse
from pathlib import Path

from coppeliasim_zmqremoteapi_client import RemoteAPIClient


def create_scene(coppelia_root: Path, output: Path) -> tuple[float, int]:
    """Load a Quadcopter, attach a VPL-16, and place a tall obstacle.

    @author Vinicius Trindade
    @date Nov 17, 2026
    @brief Generate and save a prototype scene using installed models.
    @param coppelia_root - root of the local CoppeliaSim installation
    @param output - scene file path inside this repository
    @return measured drone width and number of objects in the scene
    """
    client = RemoteAPIClient()
    sim = client.require("sim")
    if sim.getSimulationState() != sim.simulation_stopped:
        raise RuntimeError("stop the current simulation before building a scene")
    existing_aliases = {
        sim.getObjectAlias(handle)
        for handle in sim.getObjectsInTree(sim.handle_scene)
    }
    if existing_aliases.intersection(
        {"Quadcopter", "target", "uav_1", "lidar_1", "obstacle_1"}
    ):
        raise RuntimeError("build the prototype in a fresh CoppeliaSim scene")

    models = coppelia_root / "models"
    drone = sim.loadModel(str(models / "robots/mobile/Quadcopter.ttm"))
    minimum = sim.getObjectFloatParam(drone, sim.objfloatparam_modelbbox_min_x)
    maximum = sim.getObjectFloatParam(drone, sim.objfloatparam_modelbbox_max_x)
    drone_width = maximum - minimum
    if drone_width <= 0:
        raise RuntimeError("the Quadcopter model has no measurable width")

    sim.setObjectAlias(drone, "uav_1")
    sim.setObjectPosition(drone, [0, 0, drone_width])
    target = sim.getObject("/target")
    sim.setObjectPosition(target, [0, 0, drone_width])
    lidar = sim.loadModel(
        str(models / "components/sensors/velodyne VPL-16.ttm")
    )
    sim.setObjectAlias(lidar, "lidar_1")
    sim.setObjectParent(lidar, drone, False)
    sim.setObjectPosition(lidar, [0, 0, drone_width / 2], drone)

    obstacle = sim.createPrimitiveShape(
        sim.primitiveshape_cuboid,
        [drone_width, drone_width, 2 * drone_width],
    )
    sim.setObjectAlias(obstacle, "obstacle_1")
    sim.setObjectPosition(
        obstacle, [3 * drone_width, 0, drone_width]
    )
    scene_bytes = sim.saveScene()
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_bytes(scene_bytes)
    return drone_width, len(sim.getObjectsInTree(sim.handle_scene))


def main() -> None:
    """Read paths from the command line and build the scene.

    @author Vinicius Trindade
    @date Nov 17, 2026
    @brief Run the scene builder against an active ZeroMQ server.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--coppelia-root", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    arguments = parser.parse_args()
    width, count = create_scene(arguments.coppelia_root, arguments.output)
    print(f"Saved {arguments.output} with {count} objects. UAV width: {width:.3f} m")


if __name__ == "__main__":
    main()
