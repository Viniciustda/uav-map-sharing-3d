#!/usr/bin/env python3
"""run_swarm.py: launch CoppeliaSim and run a configurable UAV scan.

Author: Vinicius Trindade
Date:   Nov 18, 2026
"""

from __future__ import annotations

import argparse
import json
from math import isfinite
from pathlib import Path

from create_swarm_scene import create_scene
from run_swarm_scan import run
from uav_map_sharing.simulator_session import (
    REPOSITORY_ROOT, add_session_arguments, simulator_root, simulator_session,
)


MAX_DRONE_COUNT = 6


def main() -> None:
    """Build a swarm scene, scan it, and save the measurements.

    @author Vinicius Trindade
    @date Nov 18, 2026
    @brief Run the complete CoppeliaSim scan from one Python command.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--drone-count", type=int, default=3)
    add_session_arguments(parser)
    parser.add_argument("--lidar-frequency", type=float, default=5)
    parser.add_argument("--voxel-resolution", type=float)
    parser.add_argument("--keep-open", action="store_true")
    parser.add_argument("--output", type=Path, default=Path("results/swarm_scan.json"))
    arguments = parser.parse_args()
    if not 1 <= arguments.drone_count <= MAX_DRONE_COUNT:
        parser.error(f"--drone-count must be between 1 and {MAX_DRONE_COUNT}")
    if not isfinite(arguments.lidar_frequency) or arguments.lidar_frequency <= 0:
        parser.error("--lidar-frequency must be finite and positive")
    if arguments.voxel_resolution is not None and (
        not isfinite(arguments.voxel_resolution) or arguments.voxel_resolution <= 0
    ):
        parser.error("--voxel-resolution must be positive")
    output = arguments.output.resolve()
    if not output.is_relative_to(REPOSITORY_ROOT):
        parser.error("--output must be inside this repository")
    root = simulator_root(arguments.coppelia_root)
    with simulator_session(
        root, arguments.startup_timeout, arguments.run_timeout,
        native=arguments.native, headless=arguments.headless,
        keep_open=arguments.keep_open,
    ):
        scene_path = REPOSITORY_ROOT / ".runtime" / f"swarm_{arguments.drone_count}.ttt"
        scene = create_scene(root, scene_path, arguments.drone_count)
        resolution = (
            arguments.voxel_resolution
            if arguments.voxel_resolution is not None
            else scene["drone_width"] / 4
        )
        result = run(arguments.drone_count, arguments.lidar_frequency, resolution)
        output.parent.mkdir(parents=True, exist_ok=True)
        output.write_text(json.dumps(result, indent=2) + "\n")
        print(json.dumps({"scene": str(scene_path), "result": result}, indent=2))


if __name__ == "__main__":
    main()
