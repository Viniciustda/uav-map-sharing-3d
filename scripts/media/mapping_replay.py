"""Restore local occupancy and UAV 1's exact-alignment planning map.

Author: Gustavo Ferreira Dias
Date:   Nov 24, 2026
"""

from __future__ import annotations

from dataclasses import dataclass, field
import json
from math import isclose
from pathlib import Path

import numpy as np


def records(path: Path):
    """@author Gustavo Ferreira Dias
    @date Nov 24, 2026
    @brief Read chronological JSON lines without retaining past scans.
    @param path - path to a newline-delimited recording
    @return iterator of records
    """
    with path.open(encoding="utf-8") as stream:
        for line in stream:
            if line.strip():
                yield json.loads(line)


@dataclass
class SourceMap:
    """Source-tagged evidence restored from the published voxel deltas."""

    free: set = field(default_factory=set)
    occupied: set = field(default_factory=set)
    track: list = field(default_factory=list)

    def apply(self, update, position):
        """@author Gustavo Ferreira Dias
        @date Nov 24, 2026
        @brief Apply a published version and verify its evidence counts.
        @param self - accumulated local evidence
        @param update - map delta for this source
        @param position - recorded world position of the UAV body
        """
        self.free.update(map(tuple, update["free_added"]))
        self.free.difference_update(map(tuple, update["free_removed"]))
        self.occupied.update(map(tuple, update["occupied_added"]))
        self.track.append(position)
        if (len(self.free) != update["free_voxels"]
                or len(self.occupied) != update["occupied_voxels"]):
            raise ValueError("Source map does not match its published counts")


class MappingReplay:
    """Replay one three-UAV shared-map field recording in publication order."""

    def __init__(self, directory: Path):
        """@author Gustavo Ferreira Dias
        @date Nov 24, 2026
        @brief Load camera calibration, projection extent and mission settings.
        @param self - synchronized replay
        @param directory - directory containing the recorded mission
        """
        self.directory = directory
        self.capture = directory / "capture"
        self.camera = json.loads((self.capture / "camera.json").read_text())
        self.mission = json.loads((directory / "navigation.json").read_text())
        self.edge = self.mission["voxel_resolution"]
        self.bounds = np.asarray(self.camera["scene_bounds"], dtype=float)
        self.sources = {uav["uav_id"]: SourceMap()
                        for uav in self.mission["drones"]}
        alignment = self.mission["alignment"]
        if (set(self.sources) != {1, 2, 3}
                or self.mission["strategy"] != "shared"
                or any(alignment["translation"]) or alignment["yaw"]):
            raise ValueError(
                "Direct sharing by three UAVs requires exact alignment here"
            )
        if not isclose(self.edge, self.camera["resolution"]):
            raise ValueError("Camera and navigation voxel sizes disagree")
        self.end = None
        for last_frame in records(self.capture / "frames.jsonl"):
            self.end = float(last_frame["seconds"])
        if not self.end or self.end <= 0:
            raise ValueError("At least two capture instants are required")

    def __iter__(self):
        """@author Gustavo Ferreira Dias
        @date Nov 24, 2026
        @brief Advance local maps and expose only synchronized camera frames.
        @param self - replay cursor, iterable once
        @return iterator of matching map and camera events
        """
        previous_time = -1.0
        previous_version = 0
        frames = records(self.capture / "frames.jsonl")
        events = records(self.directory / "map-events.jsonl")
        for capture, event in zip(frames, events, strict=True):
            seconds = capture["seconds"]
            version = capture["version"]
            if (version != event["version"] or version != previous_version + 1
                    or not isclose(seconds, event["seconds"], abs_tol=1e-8)
                    or seconds <= previous_time
                    or (previous_version == 0 and seconds != 0.0)):
                raise ValueError("Camera and map event clocks disagree")
            bodies = {uav["uav_id"]: uav for uav in capture["uavs"]}
            for update in event["uavs"]:
                identifier = update["uav_id"]
                position = bodies[identifier]["position"]
                self.sources[identifier].apply(update, position)
            transfers = event["transfers"]
            delivered = {(t["sender_id"], t["receiver_id"])
                         for t in transfers if t["version"] == version}
            expected = {(a, b) for a in self.sources
                        for b in self.sources if a != b}
            if delivered != expected or len(transfers) != len(expected):
                raise ValueError("Publication is missing a peer receipt")
            previous_time, previous_version = seconds, version
            yield capture, event

    def receiver_cells(self):
        """@author Gustavo Ferreira Dias
        @date Nov 24, 2026
        @brief Color occupied voxels by all accepted sources at receiver one.
        @param self - current published maps
        @return voxel indices mapped to a three-source bit mask
        """
        receiver = self.sources[1]
        masks = {}
        for identifier, source in self.sources.items():
            occupied = source.occupied
            if identifier != 1:
                occupied = occupied.difference(receiver.free)
            bit = 1 << (identifier - 1)
            for cell in occupied:
                masks[cell] = masks.get(cell, 0) | bit
        return masks
