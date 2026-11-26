from math import dist, sqrt

from .voxel_map import Point3D


def position_reference(
    start: Point3D, end: Point3D, elapsed: float,
    maximum_speed: float, acceleration: float,
) -> Point3D:
    """Interpolate a rest-to-rest segment at a simulated instant."""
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
    """Check the position and measured speed before releasing a turn."""
    braking_distance = speed ** 2 / (2 * acceleration)
    error = dist(position, destination)
    return (braking_distance <= arrival_radius / 4
            and error + braking_distance <= arrival_radius)


def has_stopped_forward(
    start: Point3D, end: Point3D,
    previous: Point3D, current: Point3D,
) -> bool:
    """Check whether motion along a segment has stopped or reversed."""
    return sum(
        (new - old) * (destination - origin)
        for origin, destination, old, new in zip(start, end, previous, current)
    ) <= 0
