"""Define the asymmetric three-UAV exploration course in model widths.

Author: Gustavo Ferreira Dias
Date:   Nov 23, 2026
"""

from .voxel_map import Point3D


SCENARIO = "exploration"
DRONE_COUNT = 3

# Stagger the low divider and tall baffles across the three start lanes.
OBSTACLES = (
    ("south_entry", (3.1, 0.2), (0.7, 2.6, 2.7)),
    ("low_divider", (3.8, 4.0), (0.7, 3.8, 1.0)),
    ("north_entry", (3.6, 7.6), (0.7, 2.2, 2.8)),
    ("south_baffle", (7.4, -2.5), (0.7, 2.7, 2.2)),
    ("south_island", (8.8, 0.8), (2.0, 0.7, 2.1)),
    ("center_island", (8.3, 3.9), (1.2, 1.2, 1.8)),
    ("north_island", (8.8, 6.7), (2.8, 0.65, 2.6)),
    ("north_baffle", (7.7, 10.5), (0.8, 2.3, 2.4)),
    ("south_exit", (11.1, -3.0), (0.7, 2.4, 2.2)),
    ("center_exit", (11.8, 2.0), (0.7, 2.2, 2.4)),
    ("north_exit", (11.4, 8.0), (0.7, 2.0, 2.2)),
)

# Separate the destination approaches beyond the entry baffles.
GOAL_LANE_OFFSETS = (-2.2, 0.5, 2.5)


def geometry(drone_width: float) -> list[dict]:
    """Scale the static obstacle definitions to world coordinates.

    @author Gustavo Ferreira Dias
    @date Nov 23, 2026
    @brief Place all obstacles on the floor with lane-relative dimensions.
    @param drone_width - measured horizontal UAV model width in meters
    @return list of unique obstacle names, positions, and dimensions
    """
    return [
        {
            "name": obstacle_name(name),
            "center": (x * drone_width, y * drone_width,
                       dimensions[2] * drone_width / 2),
            "size": tuple(extent * drone_width for extent in dimensions),
        }
        for name, (x, y), dimensions in OBSTACLES
    ]


def obstacle_name(name: str) -> str:
    """Return a scene alias for an exploration obstacle.

    @author Gustavo Ferreira Dias
    @date Nov 23, 2026
    @brief Use the same alias for obstacle creation and collision checks.
    @param name - obstacle label in the exploration course
    @return unqualified CoppeliaSim scene alias
    """
    return f"exploration_{name}"


def goal(
    identifier: int, position: Point3D, drone_width: float,
    distance_widths: float, start_offset_widths: float,
) -> Point3D:
    """Give a drone its destination in the exploration course.

    @author Gustavo Ferreira Dias
    @date Nov 23, 2026
    @brief Offset destinations in different directions from the base lanes.
    @param identifier - one-based index of the UAV
    @param position - initial navigation reference position
    @param drone_width - measured horizontal UAV width in meters
    @param distance_widths - forward goal distance in UAV widths
    @param start_offset_widths - lateral start offset in UAV widths
    @return goal reference position in world meters
    """
    return (
        position[0] + distance_widths * drone_width,
        position[1] + (
            GOAL_LANE_OFFSETS[identifier - 1] - start_offset_widths
        ) * drone_width,
        position[2],
    )
