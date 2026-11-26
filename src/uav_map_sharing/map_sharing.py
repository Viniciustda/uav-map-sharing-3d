from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from math import cos, hypot, isfinite, pi, sin, sqrt

from .path_planner import BoxClearance, Clearance
from .voxel_map import Cell3D, Point3D, VoxelMap


class Strategy(Enum):
    """The four map-use strategies from the project proposal."""

    LOCAL = "local"
    SHARED = "shared"
    SHARED_FIXED = "shared_fixed"
    SHARED_ADAPTIVE = "shared_adaptive"


@dataclass(frozen=True)
class MapSnapshot:
    """An immutable version of one drone's own map."""

    source_id: int
    version: int
    resolution: float
    anchor: Point3D
    free_cells: frozenset[Cell3D]
    occupied_cells: frozenset[Cell3D]

    @classmethod
    def from_map(
        cls, source_id: int, version: int, voxel_map: VoxelMap,
        anchor: Point3D
    ) -> MapSnapshot:
        """Copy original map evidence into a source-tagged snapshot."""
        if version < 0:
            raise ValueError("snapshot version must be nonnegative")
        if not all(isfinite(axis) for axis in anchor):
            raise ValueError("snapshot anchor must be finite")
        return cls(
            source_id,
            version,
            voxel_map.resolution,
            anchor,
            frozenset(voxel_map.free_cells),
            frozenset(voxel_map.occupied_cells),
        )


@dataclass(frozen=True)
class AlignmentError:
    """Actual received-map offset and its declared error bounds."""

    translation: Point3D
    yaw: float
    translation_bound: float
    yaw_bound: float

    def __post_init__(self) -> None:
        """Validate that injected alignment errors respect their bounds."""
        values = (*self.translation, self.yaw,
                  self.translation_bound, self.yaw_bound)
        if not all(isfinite(value) for value in values):
            raise ValueError("alignment values must be finite")
        if self.translation_bound < 0 or not 0 <= self.yaw_bound <= pi:
            raise ValueError("alignment bounds must be nonnegative")
        if sqrt(sum(axis * axis for axis in self.translation)) > self.translation_bound:
            raise ValueError("translation exceeds its declared bound")
        if abs(self.yaw) > self.yaw_bound:
            raise ValueError("yaw exceeds its declared bound")


@dataclass
class SharedMapStore:
    """Keep the local map and one current snapshot per other drone."""

    own_id: int
    local_map: VoxelMap
    received: dict[int, tuple[MapSnapshot, AlignmentError]] = field(
        default_factory=dict
    )

    _free_cache: dict[int, tuple[MapSnapshot, AlignmentError, frozenset]] = field(
        default_factory=dict, init=False, repr=False,
    )

    def receive(self, snapshot: MapSnapshot, alignment: AlignmentError) -> None:
        """Replace an older original snapshot from the same source."""
        if snapshot.source_id == self.own_id:
            raise ValueError("a drone must not receive its own map")
        if snapshot.resolution != self.local_map.resolution:
            raise ValueError("shared maps must have the same resolution")
        current = self.received.get(snapshot.source_id)
        if current is None or snapshot.version > current[0].version:
            self.received[snapshot.source_id] = snapshot, alignment

    def planning_view(
        self,
        strategy: Strategy,
        drone_radius: float,
        fixed_margin: float,
        drone_half_height: float | None = None,
    ) -> tuple[VoxelMap, dict[Cell3D, Clearance]]:
        """Build a planning map and clearance for each occupied cell."""
        if not isfinite(drone_radius) or drone_radius < 0:
            raise ValueError("drone_radius must be finite and nonnegative")
        if not isfinite(fixed_margin) or fixed_margin < 0:
            raise ValueError("fixed_margin must be finite and nonnegative")
        if drone_half_height is not None and (
            not isfinite(drone_half_height) or drone_half_height < 0
        ):
            raise ValueError("drone_half_height must be valid")
        resolution = self.local_map.resolution
        half_diagonal = sqrt(3) * resolution / 2
        combined = VoxelMap(
            resolution,
            set(self.local_map.free_cells),
            set(self.local_map.occupied_cells),
        )
        body_clearance = (
            drone_radius if drone_half_height is None
            else BoxClearance(drone_radius, drone_half_height)
        )
        clearances: dict[Cell3D, Clearance] = dict.fromkeys(
            self.local_map.occupied_cells, body_clearance
        )
        if strategy == Strategy.LOCAL:
            return combined, clearances

        for snapshot, alignment in self.received.values():
            cached = self._free_cache.get(snapshot.source_id)
            if cached is None or cached[0] is not snapshot or cached[1] != alignment:
                transformed_free = (
                    snapshot.free_cells
                    if alignment.yaw == 0 and not any(alignment.translation)
                    else frozenset(
                        self._align_cell(cell, snapshot, alignment)
                        for cell in snapshot.free_cells
                    )
                )
                self._free_cache[snapshot.source_id] = (
                    snapshot, alignment, transformed_free,
                )
            else:
                transformed_free = cached[2]
            combined.free_cells.update(transformed_free)
            for cell in snapshot.occupied_cells:
                aligned_position = self._aligned_position(
                    cell, snapshot, alignment
                )
                aligned_cell = self.local_map.cell_at(aligned_position)
                if aligned_cell in self.local_map.free_cells:
                    continue
                aligned_center = self.local_map.center_of(aligned_cell)
                center_offset = sqrt(sum(
                    (axis - center) ** 2
                    for axis, center in zip(aligned_position, aligned_center)
                ))
                rotation_spread = 2 * half_diagonal * sin(abs(alignment.yaw) / 2)
                extra_margin = 0.0
                if strategy == Strategy.SHARED_FIXED:
                    extra_margin = fixed_margin
                elif strategy == Strategy.SHARED_ADAPTIVE:
                    center = self.local_map.center_of(cell)
                    distance_from_anchor = hypot(
                        center[0] - snapshot.anchor[0],
                        center[1] - snapshot.anchor[1],
                    )
                    extra_margin = (
                        alignment.translation_bound
                        + 2 * distance_from_anchor * sin(alignment.yaw_bound / 2)
                    )
                combined.occupied_cells.add(aligned_cell)
                if aligned_cell in self.local_map.occupied_cells:
                    continue
                total_margin = center_offset + rotation_spread + extra_margin
                if drone_half_height is None:
                    clearances[aligned_cell] = max(
                        clearances.get(aligned_cell, 0),
                        drone_radius + total_margin,
                    )
                else:
                    previous = clearances.get(aligned_cell)
                    remote = BoxClearance(
                        drone_radius + total_margin,
                        drone_half_height + total_margin,
                    )
                    clearances[aligned_cell] = (
                        remote if previous is None else BoxClearance(
                            max(previous.horizontal, remote.horizontal),
                            max(previous.vertical, remote.vertical),
                        )
                    )
        combined.free_cells.difference_update(combined.occupied_cells)
        return combined, clearances

    def _align_cell(
        self, cell: Cell3D, snapshot: MapSnapshot, alignment: AlignmentError
    ) -> Cell3D:
        """Place a received voxel in the nominal world frame with error."""
        return self.local_map.cell_at(
            self._aligned_position(cell, snapshot, alignment)
        )

    def _aligned_position(
        self, cell: Cell3D, snapshot: MapSnapshot, alignment: AlignmentError
    ) -> Point3D:
        """Transform the center of one received voxel."""
        center = self.local_map.center_of(cell)
        x = center[0] - snapshot.anchor[0]
        y = center[1] - snapshot.anchor[1]
        rotated = (
            snapshot.anchor[0] + x * cos(alignment.yaw) - y * sin(alignment.yaw),
            snapshot.anchor[1] + x * sin(alignment.yaw) + y * cos(alignment.yaw),
            center[2],
        )
        shifted = tuple(
            axis + offset for axis, offset in zip(rotated, alignment.translation)
        )
        return shifted
