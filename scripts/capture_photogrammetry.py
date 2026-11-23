#!/usr/bin/env python3
"""Capture calibrated RGB views of textured surfaces from simulated UAVs.

Author: Gustavo Ferreira Dias
Date:   Nov 22, 2026
"""

import argparse
import json
from math import radians, tan
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

import numpy as np
from PIL import Image, ImageDraw
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from uav_map_sharing.flight_control import configure_kinematic_model
from uav_map_sharing.simulator_session import (
    REPOSITORY_ROOT, add_session_arguments, simulator_root, simulator_session,
)


# VGA and a 62-degree horizontal pinhole FOV are capture-design conventions.
WIDTH, HEIGHT = 640, 480
FOV = radians(62)
# Dimensions, camera paths and target positions use meters in this test scene.
FLOOR_Z = 0.035
BLOCKS = (
    ((-0.78, 0.02), (0.51, 0.53, 0.53)),
    ((0.03, 0.47), (0.55, 0.44, 0.81)),
    ((0.80, -0.14), (0.56, 0.52, 0.40)),
)


def make_texture(path: Path, seed: int) -> None:
    """Create a reproducible, non-repeating printed surface pattern.

    @author Gustavo Ferreira Dias
    @date Nov 22, 2026
    @brief Distribute contrasting shapes at two scales for feature detection.
    @param path - PNG texture used by the simulator
    @param seed - unique surface identifier for the texture generator
    """
    rng = np.random.default_rng(seed)
    # A 512-pixel tile bounds texture memory. The mark counts are scene conventions.
    image = Image.new("RGB", (512, 512), (194, 190, 175))
    draw = ImageDraw.Draw(image)
    for count, maximum_radius in ((110, 35), (1300, 9)):
        for _ in range(count):
            x, y = map(int, rng.integers(512, size=2))
            radius = int(rng.integers(2, maximum_radius))
            color = tuple(map(int, rng.integers(10, 245, size=3)))
            bounds = (x - radius, y - radius, x + radius, y + radius)
            if rng.integers(2):
                draw.rectangle(bounds, fill=color)
            else:
                draw.ellipse(bounds, fill=color)
    image.save(path)


def add_surface(sim, directory, surfaces, name, center, span_u, span_v):
    """Create a uniquely textured rectangular surface at its reference pose.

    @author Gustavo Ferreira Dias
    @date Nov 22, 2026
    @brief Store metric corners from the same dimensions used for rendering.
    @param sim - CoppeliaSim proxy
    @param directory - temporary texture directory
    @param surfaces - output list of reference surface records
    @param name - unique face name
    @param center - face center in world meters
    @param span_u - oriented first edge vector
    @param span_v - oriented second edge vector
    """
    center, u, v = map(np.asarray, (center, span_u, span_v))
    size = [float(np.linalg.norm(edge)) for edge in (u, v)]
    axis_u, axis_v = u / size[0], v / size[1]
    matrix = np.column_stack((axis_u, axis_v, np.cross(axis_u, axis_v), center))
    path = directory / f"{name}.png"
    make_texture(path, len(surfaces))
    # API option 2 uses decal rendering, preserving the printed RGB marks.
    shape, _, _ = sim.createTexture(str(path), 2, size, size)
    sim.setObjectAlias(shape, name)
    sim.setObjectMatrix(shape, matrix.ravel().tolist())
    corners = [center + (a * u + b * v) / 2
               for a, b in ((-1, -1), (1, -1), (1, 1), (-1, 1))]
    surfaces.append({"name": name, "corners": [p.tolist() for p in corners]})


def build_scene(sim, root, textures, drone_count):
    """Create the test field and attach an RGB vision sensor to each UAV.

    @author Gustavo Ferreira Dias
    @date Nov 22, 2026
    @brief Build kinematic stock quadcopters and a finite textured scene.
    @param sim - CoppeliaSim proxy in a fresh scene
    @param root - CoppeliaSim installation
    @param textures - temporary directory for embedded scene textures
    @param drone_count - number of UAVs with independent cameras
    @return drone and sensor handles and analytic surface records
    """
    floor = sim.getObject("/Floor", {"noError": True})
    if floor >= 0:
        for handle in sim.getObjectsInTree(floor):
            sim.setObjectInt32Param(handle, sim.objintparam_visibility_layer, 0)
    surfaces = []
    add_surface(sim, textures, surfaces, "ground", (0, 0, FLOOR_Z),
                (3.8, 0, 0), (0, 3.4, 0))
    for index, ((x, y), (a, b, height)) in enumerate(BLOCKS, 1):
        z = FLOOR_Z + height / 2
        faces = (
            ("top", (x, y, z + height / 2), (a, 0, 0), (0, b, 0)),
            ("front", (x, y - b / 2, z), (a, 0, 0), (0, 0, height)),
            ("back", (x, y + b / 2, z), (-a, 0, 0), (0, 0, height)),
            ("right", (x + a / 2, y, z), (0, b, 0), (0, 0, height)),
            ("left", (x - a / 2, y, z), (0, -b, 0), (0, 0, height)),
        )
        for label, center, u, v in faces:
            add_surface(sim, textures, surfaces, f"block{index}_{label}",
                        center, u, v)
    vehicles = []
    for number in range(1, drone_count + 1):
        drone = sim.loadModel(str(root / "models/robots/mobile/Quadcopter.ttm"))
        configure_kinematic_model(sim, drone)
        sim.setObjectAlias(drone, f"survey_uav_{number}")
        # Explicit handling, perspective projection, hidden frustum, fog disabled.
        sensor = sim.createVisionSensor(
            1 | 2 | 4 | 64, [WIDTH, HEIGHT, 0, 0],
            [0.05, 10.0, FOV, 0.02, 0, 0, 0, 0, 0, 0, 0],
        )
        sim.setObjectAlias(sensor, f"survey_rgb_{number}")
        sim.setObjectParent(sensor, drone, True)
        vehicles.append((drone, sensor))
    return vehicles, surfaces


def place_camera(sim, drone, sensor, number, progress):
    """Set a survey waypoint and orient the attached camera toward the scene.

    @author Gustavo Ferreira Dias
    @date Nov 22, 2026
    @brief Fly overlapping arcs at different heights and point inward.
    @param sim - CoppeliaSim proxy
    @param drone - kinematic quadcopter handle
    @param sensor - attached RGB sensor
    @param number - one-based UAV identifier
    @param progress - fraction along the arc
    """
    angle = radians(-130 + 66 * progress + 25 * (number - 1))
    origin = np.array([2.55 * np.cos(angle), 2.55 * np.sin(angle),
                       1.60 + 0.29 * (number - 1)])
    forward = np.array([0, 0, 0.30]) - origin
    forward /= np.linalg.norm(forward)
    left = np.cross([0, 0, 1], forward)
    left /= np.linalg.norm(left)
    up = np.cross(forward, left)
    # The camera hangs below the vehicle to leave its forward view unobstructed.
    sim.setObjectPosition(drone, (origin + [0, 0, 0.30]).tolist())
    matrix = np.column_stack((left, up, forward, origin))
    sim.setObjectMatrix(sensor, matrix.ravel().tolist())


def capture(sim, client, vehicles, views, destination, scene_output):
    """Capture synchronized RGB images and record measured camera poses.

    @author Gustavo Ferreira Dias
    @date Nov 22, 2026
    @brief Advance all UAVs together and validate every rendered RGB image.
    @param sim - simulator proxy
    @param client - stepped ZeroMQ client
    @param vehicles - ordered drone and attached sensor pairs
    @param views - number of distinct waypoints per UAV
    @param destination - dataset staging directory
    @param scene_output - path for the reusable scene at its first waypoint
    @return captured frame records in image acquisition order
    """
    frames = []
    (destination / "images").mkdir()
    for number, (drone, sensor) in enumerate(vehicles, 1):
        place_camera(sim, drone, sensor, number, 0)
    scene_output.write_bytes(sim.saveScene())
    client.setStepping(True)
    sim.startSimulation()
    try:
        for index, progress in enumerate(np.linspace(0, 1, views)):
            for number, (drone, sensor) in enumerate(vehicles, 1):
                place_camera(sim, drone, sensor, number, progress)
            client.step()
            capture_seconds = sim.getSimulationTime()
            for number, (_, sensor) in enumerate(vehicles, 1):
                sim.handleVisionSensor(sensor)
                pixels, resolution = sim.getVisionSensorImg(sensor)
                if list(resolution) != [WIDTH, HEIGHT]:
                    raise RuntimeError(f"Unexpected image size: {resolution}")
                image = Image.frombytes("RGB", (WIDTH, HEIGHT), pixels)
                image = image.transpose(Image.Transpose.FLIP_TOP_BOTTOM)
                minimum, maximum = image.convert("L").getextrema()
                if minimum == maximum:
                    raise RuntimeError(f"Camera {number} returned a uniform frame")
                name = f"images/uav{number}_{index:03}.png"
                image.save(destination / name)
                measured = np.eye(4)
                measured[:3] = np.asarray(
                    sim.getObjectMatrix(sensor, sim.handle_world)
                ).reshape(3, 4)
                pose = measured @ np.diag([-1, -1, 1, 1])
                frames.append({"image": name, "uav_id": number,
                               "simulation_seconds": capture_seconds,
                               "camera_to_world": pose.tolist()})
    finally:
        sim.stopSimulation()
    return frames


def main() -> None:
    """Run the capture and publish the complete calibration and image manifest.

    @author Gustavo Ferreira Dias
    @date Nov 22, 2026
    @brief Write overlapping RGB sequences and their evaluation surfaces.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    add_session_arguments(parser)
    parser.add_argument("--drone-count", type=int, choices=range(1, 7),
                        default=2, help="UAVs (default: two for paired capture)")
    parser.add_argument("--views-per-uav", type=int, default=8,
                        help="waypoints per arc (eight for the small CPU study)")
    parser.add_argument("--output-directory", type=Path,
                        default=REPOSITORY_ROOT / "results/photogrammetry")
    parser.add_argument("--scene-output", type=Path,
                        help="optional new path for a copy of the captured scene")
    args = parser.parse_args()
    if args.views_per_uav < 2:
        parser.error("multi-view capture requires at least two views per UAV")
    output = args.output_directory.resolve()
    if output.exists() and (not output.is_dir() or any(output.iterdir())):
        parser.error("use a new or empty output directory for the image sequence")
    output.parent.mkdir(parents=True, exist_ok=True)
    scene_copy = args.scene_output.resolve() if args.scene_output else None
    if scene_copy and (scene_copy.exists() or scene_copy.is_relative_to(output)):
        parser.error("--scene-output must be a new file outside the dataset")
    root = simulator_root(args.coppelia_root)
    with TemporaryDirectory(dir=output.parent) as staging:
        destination = Path(staging) / "dataset"
        destination.mkdir()
        with simulator_session(root, args.startup_timeout, args.run_timeout,
                               native=args.native, headless=args.headless):
            client = RemoteAPIClient()
            sim = client.require("sim")
            vehicles, surfaces = build_scene(sim, root, Path(staging), args.drone_count)
            frames = capture(sim, client, vehicles, args.views_per_uav,
                             destination, destination / "photogrammetry.ttt")
        focal = WIDTH / (2 * tan(FOV / 2))
        manifest = {
            "camera": {"model": "PINHOLE", "width": WIDTH, "height": HEIGHT,
                       "params": [focal, focal, WIDTH / 2, HEIGHT / 2]},
            "frames": frames, "surfaces": surfaces,
        }
        (destination / "dataset.json").write_text(json.dumps(manifest, indent=2))
        destination.rename(output)
    if scene_copy:
        scene_copy.parent.mkdir(parents=True, exist_ok=True)
        with scene_copy.open("xb") as stream:
            stream.write((output / "photogrammetry.ttt").read_bytes())
    print(output / "dataset.json")


if __name__ == "__main__":
    main()
