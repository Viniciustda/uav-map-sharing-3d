#!/usr/bin/env python3
"""trajectories.py: render body trajectories from one navigation trial.

Author: Vinicius Trindade
Date:   Nov 20, 2026
"""

from __future__ import annotations

import argparse
import json
from math import isfinite
import os
from pathlib import Path


REPOSITORY_ROOT = Path(__file__).resolve().parents[2]


def body_position(position: list[float], offset: list[float]) -> tuple[float, float, float]:
    """Convert a recorded navigation-reference position to body position.

    @author Vinicius Trindade
    @date Nov 20, 2026
    @brief Apply the trial's measured reference offset to one point.
    @param position - world position of the navigation reference
    @param offset - reference position relative to the drone body
    @return world position of the drone body
    """
    if len(position) != 3 or len(offset) != 3:
        raise ValueError("positions and reference offsets must have three axes")
    if not all(isfinite(value) for value in (*position, *offset)):
        raise ValueError("positions and reference offsets must be finite")
    return tuple(value - displacement for value, displacement in zip(position, offset))


def render_trial(result_path: Path, output_directory: Path | None = None) -> tuple[Path, Path]:
    """Save SVG and PNG views of one trial's measured body trajectories.

    @author Vinicius Trindade
    @date Nov 20, 2026
    @brief Plot flight traces, starts and goals in a metric 3D frame.
    @param result_path - navigation trial JSON inside this repository
    @param output_directory - optional output directory inside this repository
    @return paths of the SVG and PNG figures
    """
    result_path = result_path.resolve()
    if not result_path.is_relative_to(REPOSITORY_ROOT):
        raise ValueError("the trial result must be inside this repository")
    if output_directory is None:
        output_directory = result_path.parent
    output_directory = output_directory.resolve()
    if not output_directory.is_relative_to(REPOSITORY_ROOT):
        raise ValueError("the output directory must be inside this repository")
    trial = json.loads(result_path.read_text())
    drones = trial["drones"]
    if not drones:
        raise ValueError("the trial has no drones")

    cache = REPOSITORY_ROOT / ".runtime" / "matplotlib"
    cache.mkdir(parents=True, exist_ok=True)
    os.environ["MPLCONFIGDIR"] = str(cache)
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib import pyplot as plt

    figure = plt.figure()
    axes = figure.add_subplot(111, projection="3d")
    all_points: list[tuple[float, float, float]] = []
    colors = plt.get_cmap("tab10")
    for index, drone in enumerate(drones):
        offset = drone.get("reference_offset", [0.0, 0.0, 0.0])
        positions = [
            body_position(sample["position"], offset)
            for sample in drone["flight_trace"]
        ]
        start = body_position(drone["initial_position"], offset)
        goal = body_position(drone["goal"], offset)
        color = colors(index % colors.N)
        if positions:
            axes.plot(
                *zip(*positions), color=color,
                label=f'UAV {drone["uav_id"]} ({drone["status"]})',
            )
            all_points.extend(positions)
        else:
            axes.plot([], [], [], color=color,
                      label=f'UAV {drone["uav_id"]} ({drone["status"]})')
        axes.scatter(*start, color=color, marker="o",
                     label="Start" if index == 0 else None)
        axes.scatter(*goal, color=color, marker="*",
                     label="Goal" if index == 0 else None)
        all_points.extend((start, goal))

    minima = [min(point[axis] for point in all_points) for axis in range(3)]
    maxima = [max(point[axis] for point in all_points) for axis in range(3)]
    span = max(high - low for low, high in zip(minima, maxima))
    if span > 0:
        for axis, setter in enumerate((axes.set_xlim, axes.set_ylim, axes.set_zlim)):
            center = (minima[axis] + maxima[axis]) / 2
            setter(center - span / 2, center + span / 2)
    axes.set_box_aspect((1, 1, 1))
    axes.set_xlabel("X (m)")
    axes.set_ylabel("Y (m)")
    axes.set_zlabel("Z (m)")
    axes.legend(loc="upper left", bbox_to_anchor=(1, 1))
    figure.tight_layout()

    output_directory.mkdir(parents=True, exist_ok=True)
    stem = f"{result_path.stem}_trajectories"
    svg_path = output_directory / f"{stem}.svg"
    png_path = output_directory / f"{stem}.png"
    try:
        figure.savefig(svg_path, bbox_inches="tight")
        figure.savefig(png_path, bbox_inches="tight")
    finally:
        plt.close(figure)
    return svg_path, png_path


def main() -> None:
    """Render one trial selected on the command line.

    @author Vinicius Trindade
    @date Nov 20, 2026
    @brief Parse result and output paths for a standalone figure command.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--result", type=Path, required=True)
    parser.add_argument("--output-directory", type=Path)
    arguments = parser.parse_args()
    render_trial(arguments.result, arguments.output_directory)


if __name__ == "__main__":
    main()
