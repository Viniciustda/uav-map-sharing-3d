#!/usr/bin/env python3
"""Capture the stock Quadcopter and its mounted VPL-16 from the seminar scene.

Author: Gustavo Ferreira Dias
Date:   Nov 25, 2026
"""

import argparse
from pathlib import Path

from coppeliasim_zmqremoteapi_client import RemoteAPIClient
from PIL import Image

from uav_map_sharing.flight_capture import camera_matrix
from uav_map_sharing.simulator_session import (
    REPOSITORY_ROOT, add_session_arguments, simulator_root, simulator_session,
)


def main() -> None:
    """@author Gustavo Ferreira Dias
    @date Nov 25, 2026
    @brief Render UAV 1 and its mounted sensor from an unsaved scene instance.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    add_session_arguments(parser)
    parser.add_argument("--scene", type=Path, default=Path("scenes/field_station.ttt"))
    parser.add_argument("--output", type=Path, required=True)
    arguments = parser.parse_args()
    output = arguments.output.resolve()
    if (not output.is_relative_to(REPOSITORY_ROOT) or output.suffix != ".png"):
        parser.error("select a project-local PNG output")
    with simulator_session(simulator_root(arguments.coppelia_root),
                           arguments.startup_timeout, arguments.run_timeout,
                           scene=arguments.scene, native=arguments.native,
                           headless=arguments.headless):
        sim = RemoteAPIClient().require("sim")
        drone = sim.getObject("/uav_1")
        sensor = sim.getObject("/lidar_1")
        body = sim.getObjectPosition(drone, sim.handle_world)
        lidar = sim.getObjectPosition(sensor, sim.handle_world)
        target = tuple((a + b) / 2 for a, b in zip(body, lidar))
        # A three-quarter view separates the scanner from the propeller plane.
        eye = tuple(v + offset for v, offset in zip(target, (0.68, -0.86, 0.44)))
        model = sim.createCollection(0)
        sim.addItemToCollection(model, sim.handle_tree, drone, 0)
        # Four-to-three raster and a 35-degree lens are illustration conventions.
        camera = sim.createVisionSensor(
            1 | 2 | 4 | 64 | 128, [960, 720, 0, 0],
            [0.02, 5.0, 0.61086524, 0.03, 0, 0, 1, 1, 1, 0, 0],
        )
        sim.setObjectInt32Param(camera, sim.visionintparam_entity_to_render, model)
        sim.setObjectMatrix(camera, camera_matrix(eye, target))
        sim.handleVisionSensor(camera)
        pixels, size = sim.getVisionSensorImg(camera)
        image = Image.frombytes("RGB", tuple(size), pixels)
        output.parent.mkdir(parents=True, exist_ok=True)
        image.transpose(Image.Transpose.FLIP_TOP_BOTTOM).save(output)


if __name__ == "__main__":
    main()
