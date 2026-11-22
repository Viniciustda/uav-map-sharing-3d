#!/usr/bin/env python3
"""run_experiments.py: run matched swarm-navigation trials sequentially.

Author: Vinicius Trindade
Date:   Nov 19, 2026
"""

from __future__ import annotations

import argparse
from itertools import product
import json
from math import isfinite
import os
from pathlib import Path
import subprocess
import sys

from uav_map_sharing.map_sharing import AlignmentError, Strategy
from uav_map_sharing.simulator_session import REPOSITORY_ROOT


def main() -> None:
    """Run each requested strategy in a fresh simulator session.

    @author Vinicius Trindade
    @date Nov 19, 2026
    @brief Record matched scene settings and one result file per trial.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--drone-count", type=int, default=3)
    parser.add_argument("--scenarios", nargs="+", choices=(
        "open", "occluded", "multi_height",
    ), default=["occluded"])
    parser.add_argument("--strategies", nargs="+", choices=[
        strategy.value for strategy in Strategy
    ], default=[strategy.value for strategy in Strategy])
    parser.add_argument("--obstacle-widths", nargs="+", type=float,
                        default=[1.0])
    parser.add_argument("--lateral-start-offsets", nargs="+", type=float,
                        default=[0.0])
    parser.add_argument("--repetitions", type=int, default=1)
    parser.add_argument("--goal-distance-widths", type=float, default=5)
    parser.add_argument("--maximum-time", type=float, required=True)
    parser.add_argument("--fixed-margin", type=float, required=True)
    parser.add_argument("--translation", type=float, nargs=3,
                        default=(0.0, 0.0, 0.0))
    parser.add_argument("--yaw", type=float, default=0.0)
    parser.add_argument("--translation-bound", type=float, default=0.0)
    parser.add_argument("--yaw-bound", type=float, default=0.0)
    parser.add_argument("--alignment-scales", nargs="+", type=float,
                        default=[1.0])
    parser.add_argument("--startup-timeout", type=float, default=120)
    parser.add_argument("--native", action="store_true",
                        help="launch CoppeliaSim directly without Bubblewrap")
    parser.add_argument("--run-timeout", type=float, default=1200)
    parser.add_argument("--output-directory", type=Path,
                        default=Path("results/experiments"))
    arguments = parser.parse_args()
    if arguments.repetitions < 1:
        parser.error("--repetitions must be positive")
    if not 1 <= arguments.drone_count <= 6:
        parser.error("--drone-count must be between one and six")
    if not isfinite(arguments.maximum_time) or arguments.maximum_time <= 0:
        parser.error("--maximum-time must be finite and positive")
    if (not isfinite(arguments.goal_distance_widths)
            or arguments.goal_distance_widths <= 0):
        parser.error("--goal-distance-widths must be finite and positive")
    if not isfinite(arguments.fixed_margin) or arguments.fixed_margin < 0:
        parser.error("--fixed-margin must be finite and nonnegative")
    if any(not isfinite(width) or not 0 < width < 4
           for width in arguments.obstacle_widths):
        parser.error("each obstacle width must be between zero and four")
    if any(not isfinite(offset) or abs(offset) >= 2
           for offset in arguments.lateral_start_offsets):
        parser.error("each start offset must remain within half a lane spacing")
    try:
        AlignmentError(
            tuple(arguments.translation), arguments.yaw,
            arguments.translation_bound, arguments.yaw_bound,
        )
    except ValueError as error:
        parser.error(str(error))
    if any(not isfinite(scale) or scale < 0
           for scale in arguments.alignment_scales):
        parser.error("each alignment scale must be finite and nonnegative")
    for scale in arguments.alignment_scales:
        try:
            AlignmentError(
                tuple(scale * value for value in arguments.translation),
                scale * arguments.yaw,
                scale * arguments.translation_bound,
                scale * arguments.yaw_bound,
            )
        except ValueError as error:
            parser.error(f"invalid alignment scale {scale}: {error}")
    output_directory = arguments.output_directory.resolve()
    if not output_directory.is_relative_to(REPOSITORY_ROOT):
        parser.error("--output-directory must be inside this repository")
    output_directory.mkdir(parents=True, exist_ok=True)
    if any(output_directory.iterdir()):
        parser.error("--output-directory must be empty to preserve earlier runs")
    environment = os.environ.copy()
    environment["PYTHONPATH"] = str(REPOSITORY_ROOT / "src")
    environment["PYTHONDONTWRITEBYTECODE"] = "1"
    cases = list(product(
        arguments.scenarios, arguments.obstacle_widths,
        arguments.lateral_start_offsets, arguments.alignment_scales,
        arguments.strategies, range(1, arguments.repetitions + 1),
    ))
    manifest = {"requested_settings": vars(arguments).copy(), "runs": []}
    manifest["requested_settings"]["output_directory"] = str(
        output_directory
    )
    manifest_path = output_directory / "manifest.json"
    print(f"Running {len(cases)} trials sequentially")
    for case_number, (scenario, width, offset, scale, strategy, repetition) in enumerate(
        cases, start=1
    ):
        result_path = output_directory / f"trial_{case_number:03d}.json"
        command = [
            sys.executable,
            str(REPOSITORY_ROOT / "scripts" / "run_swarm_navigation.py"),
            "--drone-count", str(arguments.drone_count),
            "--scenario", scenario,
            "--obstacle-width-widths", str(width),
            "--lateral-start-offset-widths", str(offset),
            "--strategy", strategy,
            "--maximum-time", str(arguments.maximum_time),
            "--goal-distance-widths", str(arguments.goal_distance_widths),
            "--fixed-margin", str(arguments.fixed_margin),
            "--translation", *(
                str(scale * value) for value in arguments.translation
            ),
            "--yaw", str(scale * arguments.yaw),
            "--translation-bound", str(scale * arguments.translation_bound),
            "--yaw-bound", str(scale * arguments.yaw_bound),
            "--startup-timeout", str(arguments.startup_timeout),
            "--run-timeout", str(arguments.run_timeout),
            "--output", str(result_path),
        ]
        if arguments.native:
            command.append("--native")
        print(
            f"Trial {case_number}/{len(cases)}: {scenario}, width {width}, "
            f"start offset {offset}, alignment scale {scale}, "
            f"{strategy}, repetition {repetition}",
            flush=True,
        )
        subprocess.run(
            command, cwd=REPOSITORY_ROOT, env=environment, check=True,
            stdout=subprocess.DEVNULL,
        )
        result = json.loads(result_path.read_text())
        manifest["runs"].append({
            "scenario": scenario,
            "obstacle_width_widths": width,
            "lateral_start_offset_widths": offset,
            "alignment_scale": scale,
            "translation": [scale * value for value in arguments.translation],
            "yaw": scale * arguments.yaw,
            "translation_bound": scale * arguments.translation_bound,
            "yaw_bound": scale * arguments.yaw_bound,
            "strategy": strategy,
            "repetition": repetition,
            "result": result_path.name,
            "statuses": [drone["status"] for drone in result["drones"]],
            "collisions": [drone["collided"] for drone in result["drones"]],
        })
        manifest_path.write_text(json.dumps(manifest, indent=2) + "\n")
    print(f"Saved {manifest_path}")


if __name__ == "__main__":
    main()
