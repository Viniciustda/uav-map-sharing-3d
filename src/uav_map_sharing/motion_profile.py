"""motion_profile.py: time straight flight segments and their terminal turns.

Author: Gustavo Ferreira Dias
Date:   Nov 18, 2026
"""

from math import dist, sqrt

from .voxel_map import Point3D


def position_reference(
    start: Point3D, end: Point3D, elapsed: float,
    maximum_speed: float, acceleration: float,
) -> Point3D:
    """Interpolate a rest-to-rest segment at a simulated instant.

    @author Gustavo Ferreira Dias
    @date Nov 18, 2026
    @brief Apply symmetric acceleration, optional cruise and braking.
    @param start - measured world position at the beginning of the segment
    @param end - position of the next turn or destination
    @param elapsed - simulated seconds since the segment started
    @param maximum_speed - positive cruise speed limit in meters per second
    @param acceleration - positive reference acceleration in m/s squared
    @return reference position along the straight segment
    """
    length = dist(start, end)
    if length == 0:
        return end
    peak_speed = min(maximum_speed, sqrt(acceleration * length))
    ramp_time = peak_speed / acceleration
    duration = length / peak_speed + ramp_time
    if elapsed >= duration:
        return end
    if elapsed < ramp_time:
        distance = 0.5 * acceleration * max(0.0, elapsed) ** 2
    elif elapsed <= duration - ramp_time:
        distance = peak_speed * (elapsed - 0.5 * ramp_time)
    else:
        distance = length - 0.5 * acceleration * (duration - elapsed) ** 2
    fraction = distance / length
    return tuple(a + fraction * (b - a) for a, b in zip(start, end))


def is_settled(
    position: Point3D, destination: Point3D, speed: float,
    arrival_radius: float, acceleration: float,
) -> bool:
    """Check the position and measured speed before releasing a turn.

    @author Gustavo Ferreira Dias
    @date Nov 18, 2026
    @brief Reserve at most a quarter of the arrival radius for braking.
    @param position - measured drone position
    @param destination - end of the current segment
    @param speed - measured three-dimensional speed in meters per second
    @param arrival_radius - permitted position error in meters
    @param acceleration - positive braking acceleration magnitude
    @return whether the remaining error and braking distance fit the tolerance
    """
    braking_distance = speed ** 2 / (2 * acceleration)
    error = dist(position, destination)
    return (braking_distance <= arrival_radius / 4
            and error + braking_distance <= arrival_radius)


def has_stopped_forward(
    start: Point3D, end: Point3D,
    previous: Point3D, current: Point3D,
) -> bool:
    """Check whether motion along a segment has stopped or reversed.

    @author Vinicius Trindade
    @date Nov 18, 2026
    @brief Hold a turn until measured progress along the old direction ends.
    @param start - beginning of the segment being completed
    @param end - end of the segment being completed
    @param previous - drone position before the latest simulation step
    @param current - drone position after the latest simulation step
    @return whether forward displacement is nonpositive
    """
    return sum(
        (new - old) * (destination - origin)
        for origin, destination, old, new in zip(start, end, previous, current)
    ) <= 0
