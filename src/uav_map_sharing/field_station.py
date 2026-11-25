"""Build the simulated outdoor field station and its surveyed geometry.

Author: Gustavo Ferreira Dias
Date:   Nov 24, 2026
"""

from math import cos, pi, sin

SCENARIO = "field_station"
# Survey extents and object dimensions are scene-design conventions in meters.
BOUNDS = ((-2.2, -3.2, -0.12), (10.0, 6.7, 2.65))
CAMERA_EYE = (5.45, -8.80, 10.0)
CAMERA_AIM = (3.65, 1.72, 0.32)
STONE = (0.52, 0.53, 0.48)
WOOD = (0.48, 0.30, 0.16)
LEAF = (0.29, 0.49, 0.21)
DARK_LEAF = (0.19, 0.38, 0.21)
METAL = (0.47, 0.62, 0.67)
RUST = (0.68, 0.32, 0.20)


def add_field_station(sim: object) -> list[dict]:
    """@author Gustavo Ferreira Dias
    @date Nov 24, 2026
    @brief Install physical field-station features with distinct materials.
    @param sim - connected CoppeliaSim API
    @return scene features and their world-coordinate design dimensions
    """
    objects = []

    def place(name, kind, center, size, color, angle=0.0):
        """@author Gustavo Ferreira Dias
        @date Nov 24, 2026
        @brief Add a static colored shape to the station collision set.
        @param name - descriptive suffix for the scene alias
        @param kind - CoppeliaSim primitive or an irregular boulder
        @param center - world position in meters
        @param size - local dimensions in meters
        @param color - diffuse RGB reflectance
        @param angle - yaw in radians
        """
        if kind == "rock":
            handle = boulder(sim, size)
        else:
            handle = sim.createPrimitiveShape(getattr(
                sim, "primitiveshape_" + kind), list(size))
        alias = "station_" + name
        sim.setObjectAlias(handle, alias)
        sim.setObjectPosition(handle, list(center))
        if angle:
            sim.setObjectOrientation(handle, [0.0, 0.0, angle])
        sim.setShapeColor(handle, None, sim.colorcomponent_ambient_diffuse,
                          list(color))
        sim.setObjectInt32Param(handle, sim.shapeintparam_static, 1)
        objects.append({"name": alias, "kind": kind, "center": center,
                        "size": size, "yaw": angle})

    place("ground", "cuboid", (3.9, 1.75, -0.059), (12.2, 9.9, 0.12),
          (0.46, 0.53, 0.36))
    place("access_lane", "cuboid", (3.95, 1.68, 0.004), (11.8, 4.9, 0.012),
          (0.72, 0.68, 0.53))
    for name, x, y, length, angle in (
        ("entrance", 1.85, -0.72, 1.35, 0.20),
        ("garden", 4.10, 2.67, 1.45, 0.05),
        ("retaining", 5.40, 4.70, 2.30, -0.15),
        ("east", 8.58, 0.40, 2.60, pi / 2),
    ):
        place(name + "_wall", "cuboid", (x, y, 0.43),
              (length, 0.19, 0.84), (0.73, 0.61, 0.45), angle)
        place(name + "_cap", "cuboid", (x, y, 0.88),
              (length + 0.05, 0.24, 0.07), STONE, angle)
    # The open-sided shelter has four posts, a roof and a rear panel.
    for index, (x, y) in enumerate((
        (5.32, -2.30), (7.22, -2.30), (5.32, -1.15), (7.22, -1.15),
    )):
        place(f"shelter_post_{index}", "cylinder", (x, y, 0.78),
              (0.10, 0.10, 1.54), WOOD)
    place("shelter_roof", "cuboid", (6.27, -1.725, 1.62),
          (2.35, 1.64, 0.15), RUST)
    place("shelter_back", "cuboid", (6.27, -2.30, 0.55),
          (1.90, 0.11, 1.1), WOOD)
    for index, (x, y, radius, height) in enumerate((
        (3.02, 0.90, 0.30, 1.10), (8.50, 3.62, 0.46, 1.65),
        (9.10, 4.34, 0.41, 1.45),
    )):
        place(f"tank_{index}", "cylinder", (x, y, height / 2),
              (2 * radius, 2 * radius, height), METAL)
        for band, fraction in enumerate((0.20, 0.83)):
            place(f"tank_{index}_band_{band}", "cylinder",
                  (x, y, height * fraction), (2 * radius + 0.025,
                   2 * radius + 0.025, 0.055), (0.31, 0.42, 0.44))
    for index, (x, y, height) in enumerate((
        (-0.80, -1.80, 2.00), (2.43, 4.46, 1.95), (8.84, -1.85, 2.27),
        (7.25, 5.55, 2.45), (-1.15, 5.39, 2.35), (4.12, 5.96, 2.55),
    )):
        place(f"tree_{index}_trunk", "cylinder", (x, y, height * 0.26),
              (0.18, 0.18, height * 0.52), WOOD)
        for lobe, (dx, dy, z, scale, material) in enumerate((
            (-0.19, 0.12, 0.64, 0.57, DARK_LEAF),
            (0.21, -0.12, 0.67, 0.54, LEAF),
            (0.02, 0.03, 0.82, 0.47, LEAF),
        )):
            place(f"tree_{index}_crown_{lobe}", "spheroid",
                  (x + dx, y + dy, z * height),
                  (scale * height, scale * height, 0.40 * height), material)
    for index, (x, y, size, angle) in enumerate((
        (1.37, 2.48, (0.90, 0.65, 0.56), 0.28),
        (1.88, 2.72, (0.47, 0.39, 0.36), -0.53),
        (4.64, -0.21, (0.80, 0.66, 0.70), -0.44),
        (4.95, -0.55, (0.55, 0.36, 0.42), 0.64),
        (6.73, 3.84, (0.84, 0.60, 0.69), 0.15),
        (7.18, 4.12, (0.51, 0.47, 0.45), -0.40),
    )):
        place(f"rock_{index}", "rock", (x, y, size[2] / 2), size,
              STONE, angle)
    for index, (x, y, height) in enumerate((
        (3.70, -2.23, 0.64), (4.18, -2.08, 0.48), (6.06, 2.35, 0.55),
    )):
        place(f"crate_{index}", "cuboid", (x, y, height / 2),
              (0.54, 0.50, height), WOOD)
        for slat, shift in enumerate((-0.18, 0.18)):
            place(f"crate_{index}_strap_{slat}", "cuboid",
                  (x + shift, y, height / 2 + 0.004),
                  (0.055, 0.51, height + 0.008), (0.31, 0.25, 0.17))
    return objects


def boulder(sim: object, size: tuple) -> int:
    """@author Gustavo Ferreira Dias
    @date Nov 24, 2026
    @brief Create a closed faceted rock from two irregular surveyed rings.
    @param sim - connected CoppeliaSim API
    @param size - rock extents in local meters
    @return handle of the new static triangle mesh
    """
    vertices = [(0, 0, -0.50), (0.06, 0.02, 0.50)]
    # Eight unequal radii and two offset rings define the rock silhouette.
    radii = (0.48, 0.43, 0.52, 0.42, 0.50, 0.47, 0.45, 0.49)
    count = len(radii)
    for ring in (0, 1):
        for index, radius in enumerate(radii):
            angle = 2 * pi * (index + 0.20 * ring) / count
            radius *= 1.0 - 0.32 * ring
            z = (-0.31 if ring == 0 else 0.22) + 0.06 * sin(3 * angle)
            vertices.append((radius * cos(angle), radius * sin(angle), z))
    indices = []
    for index in range(count):
        next_index = (index + 1) % count
        a, b = 2 + index, 2 + next_index
        c, d = a + count, b + count
        indices.extend((0, b, a, a, b, d, a, d, c, 1, c, d))
    coords = [value * extent for vertex in vertices
              for value, extent in zip(vertex, size)]
    return sim.createMeshShape(0, 0.0, coords, indices)
