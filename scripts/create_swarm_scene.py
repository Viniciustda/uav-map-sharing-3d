#!/usr/bin/env python3
"""create_swarm_scene.py: build a configurable CoppeliaSim UAV scene.

Author: Vinicius Trindade
Date:   Nov 18, 2026
"""

from __future__ import annotations

import argparse
from pathlib import Path

from coppeliasim_zmqremoteapi_client import RemoteAPIClient


def create_scene(coppelia_root: Path, output: Path, drone_count: int) -> dict:
    """Load separate stock quadcopters and VPL-16 sensors into one scene.

    @author Vinicius Trindade
    @date Nov 18, 2026
    @brief Build a small multi-drone scene from installed CoppeliaSim models.
    @param coppelia_root - root of the installed simulator
    @param output - saved scene path inside this repository
    @param drone_count - number of independent quadcopters
    @return measured model width and created drone positions
    """
    if drone_count < 1:
        raise ValueError("drone_count must be positive")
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
        position = [0, 4 * drone_width * drone_index, drone_width]
        sim.setObjectPosition(drone, position)
        target = sim.getObject("./target", {"proxy": drone})
        sim.setObjectPosition(target, position)
        positions.append(position)

        lidar = sim.loadModel(
            str(models / "components/sensors/velodyne VPL-16.ttm")
        )
        sim.setObjectAlias(lidar, f"lidar_{drone_id}")
        sim.setObjectParent(lidar, drone, False)
        sim.setObjectPosition(lidar, [0, 0, drone_width / 2], drone)

        obstacle = sim.createPrimitiveShape(
            sim.primitiveshape_cuboid,
            [drone_width, drone_width, 2 * drone_width],
        )
        sim.setObjectAlias(obstacle, f"obstacle_{drone_id}")
        sim.setObjectPosition(
            obstacle, [3 * drone_width, position[1], drone_width]
        )

    scene_bytes = sim.saveScene()
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_bytes(scene_bytes)
    return {"drone_width": drone_width, "positions": positions}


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
    arguments = parser.parse_args()
    result = create_scene(
        arguments.coppelia_root, arguments.output, arguments.drone_count
    )
    print(f"Saved {arguments.output}: {result}")


if __name__ == "__main__":
    main()
