"""Record simulator images, LiDAR returns and surveyed meshes for a field flight.

Author: Gustavo Ferreira Dias
Date:   Nov 24, 2026
"""

from __future__ import annotations

import json
from math import atan2, dist, pi, sqrt
from pathlib import Path

from .field_station import BOUNDS, CAMERA_AIM, CAMERA_EYE
from .flight_control import body_position

# Camera and 32 angular bins are publication framing and legibility conventions.
IMAGE_SIZE = (900, 600)
CAMERA_ANGLE = 52 * pi / 180
RAY_BINS = 32


def camera_matrix(eye: tuple, aim: tuple) -> list:
    """@author Gustavo Ferreira Dias
    @date Nov 24, 2026
    @brief Build the simulator optical frame with upward vertical projection.
    @param eye - camera world position
    @param aim - target world point
    @return flattened row-major 3 by 4 optical-to-world transform
    """
    forward = [end - start for start, end in zip(eye, aim)]
    length = sqrt(sum(value ** 2 for value in forward))
    forward = [value / length for value in forward]
    left = [-forward[1], forward[0], 0.0]
    length = sqrt(sum(value ** 2 for value in left))
    left = [value / length for value in left]
    up = [forward[1] * left[2] - forward[2] * left[1],
          forward[2] * left[0] - forward[0] * left[2],
          forward[0] * left[1] - forward[1] * left[0]]
    return [value for row in zip(left, up, forward, eye) for value in row]


def survey_surface(sim: object, handle: int) -> dict:
    """@author Gustavo Ferreira Dias
    @date Nov 24, 2026
    @brief Transform the simulator's collision shape mesh to world coordinates.
    @param sim - connected CoppeliaSim API
    @param handle - stationary scene shape
    @return world vertices and zero-based triangle indices for the shape
    """
    vertices, indices, _ = sim.getShapeMesh(handle)
    matrix = sim.getObjectMatrix(handle, sim.handle_world)
    world = [
        [sum(matrix[row + k] * vertices[i + k] for k in range(3))
         + matrix[row + 3] for row in (0, 4, 8)]
        for i in range(0, len(vertices), 3)
    ]
    return {"name": sim.getObjectAlias(handle), "vertices": world,
            "triangles": [indices[i:i + 3] for i in range(0, len(indices), 3)]}


class FlightCapture:
    """Record the field station at each real map publication."""

    def __init__(self, sim: object, directory: Path, resolution: float,
                 surfaces: list[int]) -> None:
        """@author Gustavo Ferreira Dias
        @date Nov 24, 2026
        @brief Reserve a new recording and prepare a native vision sensor.
        @param self - flight recorder
        @param sim - connected CoppeliaSim API
        @param directory - new capture directory
        @param resolution - voxel edge in meters
        @param surfaces - actual shape handles used for the reference survey
        """
        from PIL import Image

        self.image_type = Image
        self.directory = directory
        directory.mkdir(parents=True, exist_ok=False)
        self.bins = {}
        self.count = 0
        self.squared_error = 0.0
        self.maximum_error = 0.0
        matrix = camera_matrix(CAMERA_EYE, CAMERA_AIM)
        self.camera = sim.createVisionSensor(
            1 | 2 | 4 | 64 | 128, [*IMAGE_SIZE, 0, 0],
            [0.05, 80.0, CAMERA_ANGLE, 0.04, 0, 0, 0.78, 0.84, 0.88, 0, 0],
        )
        sim.setObjectMatrix(self.camera, matrix)
        metadata = dict(width=IMAGE_SIZE[0], height=IMAGE_SIZE[1],
                        angle=CAMERA_ANGLE, matrix=matrix, resolution=resolution,
                        scene_bounds=BOUNDS, max_rays_per_uav=RAY_BINS)
        (directory / "camera.json").write_text(json.dumps(metadata) + "\n")
        survey = [survey_surface(sim, handle) for handle in surfaces]
        (directory / "surfaces.json").write_text(
            json.dumps({"surfaces": survey}, separators=(",", ":")) + "\n"
        )

    def observe(self, identifier: int, origin: tuple, hits: list,
                voxel_map: object) -> None:
        """@author Gustavo Ferreira Dias
        @date Nov 24, 2026
        @brief Measure voxel quantization and retain actual beams by azimuth.
        @param self - flight recorder
        @param identifier - one-based observing UAV
        @param origin - optical position at acquisition
        @param hits - static world endpoints accepted by the mapper
        @param voxel_map - map owning the quantization transform
        """
        bins = self.bins.setdefault(identifier, {})
        for hit in hits:
            center = voxel_map.center_of(voxel_map.cell_at(hit))
            error = dist(center, hit)
            self.count += 1
            self.squared_error += error * error
            self.maximum_error = max(self.maximum_error, error)
            dx, dy, dz = [a - b for a, b in zip(hit, origin)]
            sector = int((atan2(dy, dx) + pi) * RAY_BINS / (2 * pi)) % RAY_BINS
            # The most horizontal accepted beam makes thin landmarks legible.
            length = dist(hit, origin)
            tilt = abs(dz) / length if length else 0.0
            if sector not in bins or tilt < bins[sector][0]:
                bins[sector] = (tilt, origin, hit)

    def publish(self, sim: object, states: list, version: int,
                seconds: float) -> None:
        """@author Gustavo Ferreira Dias
        @date Nov 24, 2026
        @brief Save a native camera image and the accepted beams for this scan.
        @param self - flight recorder
        @param sim - connected CoppeliaSim API
        @param states - UAV states immediately after publication
        @param version - shared map snapshot sequence
        @param seconds - mission clock at publication
        """
        sim.handleVisionSensor(self.camera)
        pixels, size = sim.getVisionSensorImg(self.camera)
        photo = self.image_type.frombytes("RGB", tuple(size), pixels)
        filename = f"frame_{version:05d}.jpg"
        photo.transpose(self.image_type.Transpose.FLIP_TOP_BOTTOM).save(
            self.directory / filename, quality=92
        )
        records = []
        for state in states:
            bins = self.bins.get(state.identifier, {})
            records.append({
                "uav_id": state.identifier,
                "position": body_position(state.position, state.reference_offset),
                "target": body_position(state.command_target,
                                        state.reference_offset),
                "rays": [[origin, hit] for _, origin, hit in
                         (bins[sector] for sector in sorted(bins))],
            })
        record = {"seconds": seconds, "version": version, "camera": filename,
                  "uavs": records, "accepted_hits": self.count,
                  "quantization_squared_error_m2": self.squared_error,
                  "quantization_max_m": self.maximum_error}
        with (self.directory / "frames.jsonl").open("a") as stream:
            stream.write(json.dumps(record, separators=(",", ":")) + "\n")
        self.bins.clear()
