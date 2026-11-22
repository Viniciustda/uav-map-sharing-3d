"""peer_avoidance.py: reserve simultaneous UAV moves without body overlap.

Author: Vinicius Trindade
Date:   Nov 20, 2026
"""

from math import isfinite

from .voxel_map import Point3D


def _motions_conflict(
    first_start: Point3D, first_end: Point3D, first_extent: Point3D,
    second_start: Point3D, second_end: Point3D, second_extent: Point3D,
) -> bool:
    """Find overlap of two moving body boxes at a common time.

    @author Vinicius Trindade
    @date Nov 20, 2026
    @brief Intersect the relative line with summed body extents.
    @param first_start - first body center before the step
    @param first_end - first proposed body center after the step
    @param first_extent - first box half-sizes along the world axes
    @param second_start - second body center before the step
    @param second_end - second proposed body center after the step
    @param second_extent - second box half-sizes along the world axes
    @return whether the boxes touch during the simultaneous step
    """
    earliest = 0.0
    latest = 1.0
    for first_before, first_after, first_size, second_before, second_after, second_size in zip(
        first_start, first_end, first_extent,
        second_start, second_end, second_extent,
    ):
        separation = first_before - second_before
        relative_motion = (
            first_after - first_before - second_after + second_before
        )
        limit = first_size + second_size
        if relative_motion == 0:
            if abs(separation) > limit:
                return False
            continue
        enter = (-limit - separation) / relative_motion
        leave = (limit - separation) / relative_motion
        earliest = max(earliest, min(enter, leave))
        latest = min(latest, max(enter, leave))
        if earliest > latest:
            return False
    return True


def reserve_motions(
    starts: list[Point3D], proposed: list[Point3D],
    extents: list[Point3D],
) -> tuple[list[Point3D], list[int]]:
    """Approve body trajectories in increasing UAV ID order.

    @author Vinicius Trindade
    @date Nov 20, 2026
    @brief Hold a lower-priority move if continuous body paths touch.
    @param starts - current body centers in increasing UAV ID order
    @param proposed - corresponding proposed centers after one time step
    @param extents - corresponding horizontal radii and vertical half-heights
    @return approved endpoints and indices held by a conflicting reservation
    @note A head-on conflict may hold both UAVs until their routes change.
    """
    if len(starts) != len(proposed) or len(starts) != len(extents):
        raise ValueError("starts, proposed endpoints and extents must match")
    for center, endpoint, extent in zip(starts, proposed, extents):
        if any(len(point) != 3 or not all(isfinite(value) for value in point)
               for point in (center, endpoint, extent)):
            raise ValueError("body positions and extents must be finite XYZ triples")
        if any(value < 0 for value in extent):
            raise ValueError("body extents must be nonnegative")

    count = len(starts)
    for first in range(count):
        for second in range(first + 1, count):
            if _motions_conflict(
                starts[first], starts[first], extents[first],
                starts[second], starts[second], extents[second],
            ):
                raise ValueError("initial UAV body envelopes touch or overlap")

    approved: list[Point3D] = []
    held: list[int] = []
    for current in range(count):
        endpoint = proposed[current]
        for other in range(count):
            if other == current:
                continue
            other_endpoint = approved[other] if other < current else starts[other]
            if _motions_conflict(
                starts[current], endpoint, extents[current],
                starts[other], other_endpoint, extents[other],
            ):
                endpoint = starts[current]
                held.append(current)
                break
        approved.append(endpoint)

    for first in range(count):
        for second in range(first + 1, count):
            if _motions_conflict(
                starts[first], approved[first], extents[first],
                starts[second], approved[second], extents[second],
            ):
                raise ValueError("reserved motions cannot avoid body contact")
    return approved, held
