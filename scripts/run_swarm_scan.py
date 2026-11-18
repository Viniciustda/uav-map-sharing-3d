#!/usr/bin/env python3
"""run_swarm_scan.py: map and exchange one LiDAR revolution per UAV.

Author: Vinicius Trindade
Date:   Nov 18, 2026
"""

from __future__ import annotations

import argparse
import json
from math import ceil, isfinite
from pathlib import Path

from coppeliasim_zmqremoteapi_client import RemoteAPIClient

from uav_map_sharing.coppelia_sensor import read_world_scan
from uav_map_sharing.map_sharing import (
    AlignmentError, MapSnapshot, SharedMapStore, Strategy,
)
from uav_map_sharing.voxel_map import VoxelMap


def run(drone_count: int, lidar_frequency: float, voxel_resolution: float) -> dict:
    """Collect synchronized scans and share separate local maps.

    @author Vinicius Trindade
    @date Nov 18, 2026
    @brief Exercise sensing and map exchange in the multi-drone scene.
    @param drone_count - number of drones loaded in the scene
    @param lidar_frequency - installed sensor rotation frequency in hertz
    @param voxel_resolution - edge length of a map voxel in meters
    @return map counts and exchange counts for each drone
    """
    if drone_count < 1:
        raise ValueError("drone_count must be positive")
    if not isfinite(lidar_frequency) or lidar_frequency <= 0:
        raise ValueError("lidar_frequency must be finite and positive")
    if not isfinite(voxel_resolution) or voxel_resolution <= 0:
        raise ValueError("voxel_resolution must be finite and positive")

    client = RemoteAPIClient()
    sim = client.require("sim")
    if sim.getSimulationState() != sim.simulation_stopped:
        raise RuntimeError("stop the simulation before running a scan")
    drones = [sim.getObject(f"/uav_{index}") for index in range(1, drone_count + 1)]
    sensors = [sim.getObject(f"/lidar_{index}") for index in range(1, drone_count + 1)]
    maps = [VoxelMap(voxel_resolution) for _ in drones]
    point_counts = [0 for _ in drones]

    client.setStepping(True)
    sim.startSimulation()
    try:
        scan_steps = ceil(1 / (lidar_frequency * sim.getSimulationTimeStep()))
        for _ in range(scan_steps):
            client.step()
            for index, sensor in enumerate(sensors):
                origin, points = read_world_scan(sim, sensor)
                maps[index].integrate_scan(origin, points)
                maps[index].mark_robot_pose(
                    tuple(sim.getObjectPosition(drones[index], sim.handle_world)),
                    origin,
                )
                point_counts[index] += len(points)

        snapshots = [
            MapSnapshot.from_map(
                index + 1, 1, local_map,
                tuple(sim.getObjectPosition(drones[index], sim.handle_world)),
            )
            for index, local_map in enumerate(maps)
        ]
        no_error = AlignmentError((0, 0, 0), 0, 0, 0)
        results = []
        for index, local_map in enumerate(maps):
            store = SharedMapStore(index + 1, local_map)
            for snapshot in snapshots:
                if snapshot.source_id != store.own_id:
                    store.receive(snapshot, no_error)
            planning_map, _ = store.planning_view(Strategy.SHARED, 0, 0)
            results.append({
                "uav_id": index + 1,
                "point_count": point_counts[index],
                "local_free_voxels": len(local_map.free_cells),
                "local_occupied_voxels": len(local_map.occupied_cells),
                "received_maps": len(store.received),
                "shared_free_voxels": len(planning_map.free_cells),
                "shared_occupied_voxels": len(planning_map.occupied_cells),
            })
        return {"scan_steps": scan_steps, "drones": results}
    finally:
        sim.stopSimulation()


def main() -> None:
    """Run the connected swarm scene and save a JSON report.

    @author Vinicius Trindade
    @date Nov 18, 2026
    @brief Record counts from a synchronized multi-drone scan.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--drone-count", type=int, default=3)
    parser.add_argument("--lidar-frequency", required=True, type=float)
    parser.add_argument("--voxel-resolution", required=True, type=float)
    parser.add_argument("--output", required=True, type=Path)
    arguments = parser.parse_args()
    result = run(
        arguments.drone_count, arguments.lidar_frequency,
        arguments.voxel_resolution,
    )
    arguments.output.parent.mkdir(parents=True, exist_ok=True)
    arguments.output.write_text(json.dumps(result, indent=2) + "\n")
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
