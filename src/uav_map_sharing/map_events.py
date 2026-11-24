"""Record incremental source-tagged occupancy and snapshot receipts.

Author: Gustavo Ferreira Dias
Date:   Nov 23, 2026
"""

import json
from pathlib import Path

from .map_sharing import MapSnapshot, SharedMapStore


class MapEventRecorder:
    """Retain the previous published state for each source."""

    def __init__(self, path: Path) -> None:
        """Reserve a new output file for one simulator run.

        @author Gustavo Ferreira Dias
        @date Nov 23, 2026
        @brief Create a line-delimited record without overwriting another run.
        @param self - event recorder
        @param path - new map event output path
        """
        self.path = path
        path.parent.mkdir(parents=True, exist_ok=True)
        with path.open("x", encoding="utf-8"):
            pass
        self.previous: dict[int, MapSnapshot] = {}

    def record(
        self, seconds: float, snapshots: list[MapSnapshot],
        stores: list[SharedMapStore],
    ) -> None:
        """Write one event after the current snapshots have been received.

        @author Gustavo Ferreira Dias
        @date Nov 23, 2026
        @brief Record source voxel changes and actual sender/receiver versions.
        @param self - event recorder
        @param seconds - elapsed mission time at publication
        @param snapshots - nonempty snapshots of the same exchange version
        @param stores - receiving stores after the exchange
        """
        updates = []
        transfers = []
        for snapshot in snapshots:
            previous = self.previous.get(snapshot.source_id)
            previous_free = previous.free_cells if previous else frozenset()
            previous_occupied = (
                previous.occupied_cells if previous else frozenset()
            )
            updates.append({
                "uav_id": snapshot.source_id,
                "position": snapshot.anchor,
                "free_added": sorted(snapshot.free_cells - previous_free),
                "free_removed": sorted(previous_free - snapshot.free_cells),
                "occupied_added": sorted(
                    snapshot.occupied_cells - previous_occupied
                ),
                "free_voxels": len(snapshot.free_cells),
                "occupied_voxels": len(snapshot.occupied_cells),
            })
            self.previous[snapshot.source_id] = snapshot
        for store in stores:
            for snapshot, alignment in store.received.values():
                if snapshot.version != snapshots[0].version:
                    continue
                local = store.local_map
                exact = alignment.yaw == 0 and not any(alignment.translation)
                transfers.append({
                    "sender_id": snapshot.source_id,
                    "receiver_id": store.own_id,
                    "version": snapshot.version,
                    "free_voxels": len(snapshot.free_cells),
                    "occupied_voxels": len(snapshot.occupied_cells),
                    "peer_only_occupied_voxels": (
                        len(snapshot.occupied_cells.difference(
                            local.free_cells, local.occupied_cells,
                        )) if exact else None
                    ),
                })
        event = {
            "seconds": seconds,
            "version": snapshots[0].version,
            "uavs": updates,
            "transfers": transfers,
        }
        with self.path.open("a", encoding="utf-8") as stream:
            stream.write(json.dumps(event, separators=(",", ":")) + "\n")
