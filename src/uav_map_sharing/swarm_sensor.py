from math import hypot, isfinite, sqrt

from .voxel_map import Point3D


def static_returns(
    points: list[Point3D],
    teammates: list[tuple[Point3D, float, float]],
    resolution: float,
) -> list[Point3D]:
    """Remove LiDAR endpoints whose voxels may represent a teammate."""
    if not isfinite(resolution) or resolution <= 0:
        raise ValueError("resolution must be finite and positive")
    horizontal_padding = resolution / sqrt(2)
    vertical_padding = resolution / 2
    return [
        point for point in points
        if all(
            hypot(point[0] - position[0], point[1] - position[1])
            > radius + horizontal_padding
            or abs(point[2] - position[2])
            > half_height + vertical_padding
            for position, radius, half_height in teammates
        )
    ]
