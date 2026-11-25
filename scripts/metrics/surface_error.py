#!/usr/bin/env python3
"""Measure the distance from mapped occupied voxel centers to scene surfaces.

Author: Gustavo Ferreira Dias
Date:   Nov 24, 2026
"""

import argparse
import json
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "src"))
from uav_map_sharing.map_sharing import (
    AlignmentError, MapSnapshot, SharedMapStore, Strategy,
)
from uav_map_sharing.voxel_map import VoxelMap


def final_view(events: Path, trial: dict, receiver: int) -> tuple:
    """Replay the published source maps seen by one receiver.

    @author Gustavo Ferreira Dias
    @date Nov 24, 2026
    @brief Recover the planning view at the last complete exchange.
    @param events - map update and receipt JSONL
    @param trial - final navigation record
    @param receiver - one-based UAV identifier
    @return occupied voxel centers and the exchange record
    """
    resolution = trial["voxel_resolution"]
    maps = {}
    last = None
    with events.open(encoding="utf-8") as stream:
        for line in stream:
            event = json.loads(line)
            if event["version"] != (last["version"] + 1 if last else 1):
                raise ValueError("map exchange versions must be consecutive")
            for update in event["uavs"]:
                grid = maps.setdefault(update["uav_id"], VoxelMap(resolution))
                grid.free_cells.update(map(tuple, update["free_added"]))
                grid.free_cells.difference_update(map(tuple, update["free_removed"]))
                grid.occupied_cells.update(map(tuple, update["occupied_added"]))
                if (len(grid.free_cells), len(grid.occupied_cells)) != (
                    update["free_voxels"], update["occupied_voxels"],
                ):
                    raise ValueError("published map counts disagree with deltas")
            last = event
    if last is None or receiver not in maps:
        raise ValueError("no recorded exchange for this receiver")
    alignment = AlignmentError(**trial["alignment"])
    store = SharedMapStore(receiver, maps[receiver])
    positions = {u["uav_id"]: u["position"] for u in last["uavs"]}
    receipts = {t["sender_id"] for t in last["transfers"]
                if t["receiver_id"] == receiver and t["version"] == last["version"]}
    if receipts != set(maps) - {receiver}:
        raise ValueError("expected synchronous receipt from every peer")
    for source in receipts:
        snapshot = MapSnapshot.from_map(
            source, last["version"], maps[source], positions[source],
        )
        store.receive(snapshot, alignment)
    drone = next(d for d in trial["drones"] if d["uav_id"] == receiver)
    planning, _ = store.planning_view(
        Strategy(trial["strategy"]), drone["body_radius"], trial["fixed_margin"],
    )
    centers = [
        planning.center_of(cell) for cell in sorted(planning.occupied_cells)
    ]
    if not centers:
        raise ValueError("the reconstructed map has no occupied cells")
    return np.asarray(centers), last


def squared_triangle_distance(
    points: np.ndarray, triangle: np.ndarray,
) -> np.ndarray:
    """Measure the distance to a closed triangle, including its edges.

    @author Gustavo Ferreira Dias
    @date Nov 24, 2026
    @brief Use the plane projection inside the face and closed segments outside.
    @param points - world XYZ points in meters
    @param triangle - three world XYZ vertices in meters
    @return minimum squared distance in square meters for each point
    """
    a, b, c = triangle
    normal = np.cross(b - a, c - a)
    normal_norm = normal @ normal
    inside = np.ones(len(points), dtype=bool)
    closest = np.full(len(points), np.inf)
    for start, end in ((a, b), (b, c), (c, a)):
        edge = end - start
        offset = points - start
        length_squared = edge @ edge
        if length_squared:
            fraction = np.clip((offset @ edge) / length_squared, 0, 1)
            residual = offset - fraction[:, None] * edge
        else:
            residual = offset
        closest = np.minimum(closest, np.einsum("ij,ij->i", residual, residual))
        inside &= offset @ np.cross(normal, edge) >= 0
    if normal_norm:
        closest[inside] = ((points[inside] - a) @ normal) ** 2 / normal_norm
    return closest


def nearest_surfaces(points: np.ndarray, surfaces: list) -> tuple:
    """Find the nearest static mesh surface for each world point.

    @author Gustavo Ferreira Dias
    @date Nov 24, 2026
    @brief Discard triangle boxes farther away than the current best distance.
    @param points - mapped points, one row per voxel
    @param surfaces - named world-space meshes with zero-based triangle indices
    @return distance in meters and index of the nearest surface for each point
    """
    best = np.full(len(points), np.inf)
    owners = np.full(len(points), -1)
    for index, surface in enumerate(surfaces):
        vertices = np.asarray(surface["vertices"], dtype=float)
        for triangle in vertices[np.asarray(surface["triangles"], dtype=int)]:
            delta = np.maximum(triangle.min(axis=0) - points,
                               points - triangle.max(axis=0)).clip(min=0)
            candidates = np.flatnonzero(np.einsum("ij,ij->i", delta, delta) < best)
            if candidates.size:
                distances = squared_triangle_distance(points[candidates], triangle)
                improved = distances < best[candidates]
                owners[candidates[improved]] = index
                best[candidates[improved]] = distances[improved]
    if not np.isfinite(best).all():
        raise ValueError("a nonempty finite world mesh is required")
    return np.sqrt(best), owners


def statistics(distances: np.ndarray) -> dict:
    """Summarize the one-sided distances of one observed set.

    @author Gustavo Ferreira Dias
    @date Nov 24, 2026
    @brief Weight every occupied voxel center equally.
    @param distances - Euclidean distances to the scene surface in meters
    @return count, RMS, median, 95th percentile and maximum in meters
    """
    return {
        "count": int(distances.size),
        "rms_m": float(np.sqrt(np.mean(distances ** 2))),
        "median_m": float(np.median(distances)),
        "p95_m": float(np.percentile(distances, 95)),
        "max_m": float(np.max(distances)),
    }


def main() -> None:
    """Evaluate the final map from the navigation and capture records.

    @author Gustavo Ferreira Dias
    @date Nov 24, 2026
    @brief Write JSON statistics for each observed mesh and the whole scene.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path, help="recorded navigation directory")
    parser.add_argument("--receiver", type=int, default=1,
                        help="one-based UAV ID (the seminar shows UAV 1)")
    parser.add_argument("--ground-mesh", action="append", default=[],
                        help="group surfaces by the supplied ground mesh names")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    trial = json.loads((args.run / "navigation.json").read_text())
    centers, exchange = final_view(args.run / "map-events.jsonl", trial,
                                   args.receiver)
    surfaces = json.loads((args.run / "capture/surfaces.json").read_text())["surfaces"]
    surfaces_by_name = {surface["name"]: i for i, surface in enumerate(surfaces)}
    if set(args.ground_mesh) - surfaces_by_name.keys():
        parser.error("ground mesh name missing from the scene")
    distances, owners = nearest_surfaces(centers, surfaces)
    result = {
        "receiver": args.receiver, "exchange_version": exchange["version"],
        "seconds": exchange["seconds"], "voxel_edge_m": trial["voxel_resolution"],
        "occupied_center_to_nearest_static_surface": statistics(distances),
        "by_nearest_mesh": {
            surface["name"]: statistics(distances[owners == index])
            for index, surface in enumerate(surfaces) if np.any(owners == index)
        },
    }
    if args.ground_mesh:
        ground = np.isin(owners, [surfaces_by_name[n] for n in args.ground_mesh])
        result["ground_meshes"] = args.ground_mesh
        result["by_surface_type"] = {
            name: statistics(distances[mask])
            for name, mask in (("ground", ground), ("fixtures", ~ground))
            if mask.any()
        }
    args.output.write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
