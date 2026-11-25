#!/usr/bin/env python3
"""run_evaluation.py: run the planned navigation comparison sequentially.

Author: Vinicius Trindade
Date:   Nov 20, 2026
"""

from __future__ import annotations

import argparse
import json
from math import asin, isclose, isfinite
import os
from pathlib import Path
import subprocess
import sys


REPOSITORY_ROOT = Path(__file__).resolve().parents[1]
STRATEGIES = ("local", "shared", "shared_fixed", "shared_adaptive")
CONDITIONS = (
    ("open", 1.0, 0.0, 1.0),
    ("occluded", 1.0, 0.0, 1.0),
    ("multi_height", 1.0, 0.0, 1.0),
    ("occluded", 1.0, 0.0, 0.0),
    ("occluded", 2.5, 0.0, 1.0),
    ("occluded", 1.0, 0.25, 1.0),
)
CONDITION_NAMES = (
    "open_error", "occluded_error", "multi_height_error",
    "occluded_zero_error", "occluded_wide_error", "occluded_offset_error",
)
HORIZON_VOXELS = 40
SENSOR_RANGE_WIDTHS = 10.0
LIDAR_FREQUENCY = 5.0
NOMINAL_ACCELERATION = 0.13


def planned_cases() -> list[dict]:
    """List one deterministic run per strategy and geometry condition.

    @author Vinicius Trindade
    @date Nov 20, 2026
    @brief Preserve a fixed, reviewable order for the study.
    @return ordered case settings for twenty-four simulator trials
    """
    cases = []
    for name, (scenario, width, offset, scale) in zip(
        CONDITION_NAMES, CONDITIONS,
    ):
        for strategy in STRATEGIES:
            cases.append({
                "condition": name,
                "scenario": scenario,
                "obstacle_width_widths": width,
                "lateral_start_offset_widths": offset,
                "alignment_scale": scale,
                "strategy": strategy,
                "repetition": 1,
                "result": f"{name}/{strategy}.json",
            })
    return cases


def requested_settings(arguments: argparse.Namespace) -> dict:
    """Derive a declared map-error geometry from the measured grid edge.

    @author Vinicius Trindade
    @date Nov 20, 2026
    @brief Record the same geometric basis for every planned condition.
    @param arguments - validated command-line settings
    @return serializable settings for the combined trial manifest
    """
    resolution = arguments.voxel_resolution
    translation = resolution / 2
    horizon = HORIZON_VOXELS * resolution
    yaw = 2 * asin(translation / (2 * horizon))
    settings = {
        "drone_count": arguments.drone_count,
        "motion_model": "kinematic",
        "voxel_resolution": resolution,
        "resolution_basis": "one quarter of measured stock drone width",
        "sensor_range_widths": SENSOR_RANGE_WIDTHS,
        "horizon_voxels": HORIZON_VOXELS,
        "lidar_frequency_hz": LIDAR_FREQUENCY,
        "acceleration_mps2": NOMINAL_ACCELERATION,
        "maximum_time": arguments.maximum_time,
        "startup_timeout": arguments.startup_timeout,
        "run_timeout": arguments.run_timeout,
        "headless": arguments.headless,
        "goal_distance_widths": arguments.goal_distance_widths,
        "fixed_margin": resolution,
        "translation": [translation, 0.0, 0.0],
        "yaw": yaw,
        "translation_bound": translation,
        "yaw_bound": yaw,
        "error_basis": "half a voxel of translation and rotational displacement at the horizon",
        "replicate_policy": "one deterministic trial per condition, not statistical replicates",
        "output_directory": str(arguments.output_directory.resolve()),
    }
    if getattr(arguments, "condition", None):
        settings["condition"] = arguments.condition
    return settings


def save_manifest(path: Path, manifest: dict) -> None:
    """Write completed-trial progress without truncating the prior manifest.

    @author Vinicius Trindade
    @date Nov 20, 2026
    @brief Atomically record a pending or completed trial.
    @param path - combined manifest path
    @param manifest - serializable requested settings and trial entries
    """
    temporary = path.with_suffix(".json.tmp")
    temporary.write_text(json.dumps(manifest, indent=2) + "\n")
    os.replace(temporary, path)


def read_result(result_path: Path, case: dict, settings: dict) -> dict:
    """Validate a finished trial before accepting it into the manifest.

    @author Vinicius Trindade
    @date Nov 20, 2026
    @brief Reject stale results from another geometry or strategy.
    @param result_path - existing trial JSON
    @param case - expected scene and strategy
    @param settings - shared study settings
    @return completed result record
    @note The result does not record its requested time limit or process timeouts.
          Resume checks the observed duration and trusts the pending manifest
          written before the child process started for those requested values.
    """
    result = json.loads(result_path.read_text())
    expected = {
        "scenario": case["scenario"],
        "strategy": case["strategy"],
        "motion_model": settings["motion_model"],
        "navigation_reference": "lidar_origin",
        "drone_count": settings["drone_count"],
        "voxel_resolution": settings["voxel_resolution"],
        "tracking_margin": 0.0,
        "maximum_speed": (
            settings["voxel_resolution"] * settings["lidar_frequency_hz"]
        ),
        "acceleration": settings["acceleration_mps2"],
        "obstacle_width_widths": case["obstacle_width_widths"],
        "lateral_start_offset_widths": case["lateral_start_offset_widths"],
        "fixed_margin": settings["fixed_margin"],
    }
    if any(result.get(key) != value for key, value in expected.items()):
        raise ValueError(f"trial settings differ from manifest: {result_path}")
    scale = case["alignment_scale"]
    alignment = result.get("alignment", {})
    expected_alignment = {
        "translation": [scale * value for value in settings["translation"]],
        "yaw": scale * settings["yaw"],
        "translation_bound": scale * settings["translation_bound"],
        "yaw_bound": scale * settings["yaw_bound"],
    }
    if alignment != expected_alignment:
        raise ValueError(f"trial alignment differs from manifest: {result_path}")
    sensor_range = result.get("sensor_range_meters")
    expected_range = settings["horizon_voxels"] * settings["voxel_resolution"]
    if (not isinstance(sensor_range, (int, float))
            or not isfinite(sensor_range)
            or not isclose(sensor_range, expected_range)):
        raise ValueError(
            f"trial sensor range differs from the 40-voxel horizon: {result_path}"
        )
    duration = result.get("simulation_seconds")
    if (not isinstance(duration, (int, float)) or not isfinite(duration)
            or duration < 0
            or duration > settings["maximum_time"] + 1 / settings["lidar_frequency_hz"]):
        raise ValueError(f"trial exceeds its requested time budget: {result_path}")
    drones = result.get("drones", [])
    if len(drones) != settings["drone_count"]:
        raise ValueError(f"trial has an incomplete UAV result: {result_path}")
    measured_width = sensor_range / settings["sensor_range_widths"]
    for identifier, drone in enumerate(drones, start=1):
        start = drone.get("initial_position", [])
        goal = drone.get("goal", [])
        if (drone.get("uav_id") != identifier
                or len(start) != 3 or len(goal) != 3
                or not all(isfinite(value) for value in (*start, *goal))
                or not isclose(
                    goal[0] - start[0],
                    settings["goal_distance_widths"] * measured_width,
                )
                or not isclose(
                    goal[1] - start[1],
                    -case["lateral_start_offset_widths"] * measured_width,
                )
                or not isclose(goal[2], start[2])):
            raise ValueError(f"trial goal differs from manifest: {result_path}")
    return result


def manifest_entry(case: dict, result: dict, settings: dict) -> dict:
    """Summarize one completed trial for the existing metric scripts.

    @author Vinicius Trindade
    @date Nov 20, 2026
    @brief Retain strategy, geometry, and relative result provenance.
    @param case - planned trial settings
    @param result - validated simulator result
    @param settings - shared study settings
    @return metric-compatible combined-manifest entry
    """
    scale = case["alignment_scale"]
    return {
        **case,
        "translation": [scale * value for value in settings["translation"]],
        "yaw": scale * settings["yaw"],
        "translation_bound": scale * settings["translation_bound"],
        "yaw_bound": scale * settings["yaw_bound"],
        "statuses": [drone["status"] for drone in result["drones"]],
        "collisions": [drone["collided"] for drone in result["drones"]],
    }


def trial_command(case: dict, settings: dict, result_path: Path) -> list[str]:
    """Build the independent simulator command for one study case.

    @author Vinicius Trindade
    @date Nov 20, 2026
    @brief Pass all map and motion settings to a fresh trial process.
    @param case - one geometry and map-use strategy
    @param settings - shared study settings
    @param result_path - new result file inside the study directory
    @return command arguments for one simulator run
    """
    scale = case["alignment_scale"]
    command = [
        sys.executable,
        str(REPOSITORY_ROOT / "scripts" / "run_swarm_navigation.py"),
        "--drone-count", str(settings["drone_count"]),
        "--motion-model", settings["motion_model"],
        "--voxel-resolution", str(settings["voxel_resolution"]),
        "--sensor-range-widths", str(settings["sensor_range_widths"]),
        "--lidar-frequency", str(settings["lidar_frequency_hz"]),
        "--acceleration", str(settings["acceleration_mps2"]),
        "--maximum-time", str(settings["maximum_time"]),
        "--goal-distance-widths", str(settings["goal_distance_widths"]),
        "--fixed-margin", str(settings["fixed_margin"]),
        "--scenario", case["scenario"],
        "--obstacle-width-widths", str(case["obstacle_width_widths"]),
        "--lateral-start-offset-widths", str(case["lateral_start_offset_widths"]),
        "--strategy", case["strategy"],
        "--translation", *(
            str(scale * value) for value in settings["translation"]
        ),
        "--yaw", str(scale * settings["yaw"]),
        "--translation-bound", str(scale * settings["translation_bound"]),
        "--yaw-bound", str(scale * settings["yaw_bound"]),
        "--startup-timeout", str(settings["startup_timeout"]),
        "--run-timeout", str(settings["run_timeout"]),
        "--output", str(result_path),
    ]
    if settings["headless"]:
        command.append("--headless")
    return command


def run_study(arguments: argparse.Namespace) -> Path:
    """Run unfinished cases and maintain a resumable combined manifest.

    @author Vinicius Trindade
    @date Nov 20, 2026
    @brief Preserve completed results while executing one trial at a time.
    @param arguments - validated study arguments
    @return path of the combined metric-compatible manifest
    """
    directory = arguments.output_directory.resolve()
    if not directory.is_relative_to(REPOSITORY_ROOT / "results"):
        raise ValueError("the output directory must be inside results/")
    settings = requested_settings(arguments)
    manifest_path = directory / "manifest.json"
    cases = planned_cases()
    if "condition" in settings:
        cases = [case for case in cases if case["condition"] == settings["condition"]]
    if arguments.resume:
        if not manifest_path.is_file():
            raise ValueError("resume requires an existing manifest")
        manifest = json.loads(manifest_path.read_text())
        if manifest.get("requested_settings") != settings:
            raise ValueError("resume settings differ from the existing study")
    else:
        if directory.exists() and any(directory.iterdir()):
            raise ValueError("the output directory must be empty for a new study")
        directory.mkdir(parents=True, exist_ok=True)
        manifest = {"requested_settings": settings, "runs": [], "pending": None}
        save_manifest(manifest_path, manifest)

    completed = manifest["runs"]
    if completed != [
        manifest_entry(case, read_result(directory / case["result"], case, settings), settings)
        for case in cases[:len(completed)]
    ]:
        raise ValueError("completed trial entries do not match the planned order")
    pending = manifest.get("pending")
    if pending is not None and pending != cases[len(completed)]:
        raise ValueError("pending trial does not match the next planned case")

    environment = os.environ.copy()
    environment["PYTHONPATH"] = str(REPOSITORY_ROOT / "src")
    environment["PYTHONDONTWRITEBYTECODE"] = "1"
    for case in cases[len(completed):]:
        result_path = directory / case["result"]
        result_path.parent.mkdir(parents=True, exist_ok=True)
        manifest["pending"] = case
        save_manifest(manifest_path, manifest)
        if not result_path.exists():
            print(
                f'Trial {len(manifest["runs"]) + 1}/{len(cases)}: '
                f'{case["condition"]}, {case["strategy"]}',
                flush=True,
            )
            command = trial_command(case, settings, result_path)
            if arguments.native:
                command.append("--native")
            subprocess.run(
                command,
                cwd=REPOSITORY_ROOT, env=environment, check=True,
                stdout=subprocess.DEVNULL,
            )
        result = read_result(result_path, case, settings)
        manifest["runs"].append(manifest_entry(case, result, settings))
        manifest["pending"] = None
        save_manifest(manifest_path, manifest)
    return manifest_path


def main() -> None:
    """Validate study settings and execute or resume the planned cases.

    @author Vinicius Trindade
    @date Nov 20, 2026
    @brief Keep a single command for the deterministic comparison.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--voxel-resolution", type=float, required=True)
    parser.add_argument("--drone-count", type=int, default=3)
    parser.add_argument("--maximum-time", type=float, default=35.0)
    parser.add_argument("--goal-distance-widths", type=float, default=5.0)
    parser.add_argument("--startup-timeout", type=float, default=120.0)
    parser.add_argument("--native", action="store_true",
                        help="launch CoppeliaSim directly without Bubblewrap")
    parser.add_argument("--run-timeout", type=float, default=1200.0)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--output-directory", type=Path,
                        default=Path("results/evaluation"))
    parser.add_argument("--condition", choices=CONDITION_NAMES,
                        help="run all four strategies in one benchmark condition")
    parser.add_argument("--resume", action="store_true")
    arguments = parser.parse_args()
    if not isfinite(arguments.voxel_resolution) or arguments.voxel_resolution <= 0:
        parser.error("--voxel-resolution must be finite and positive")
    if not 1 <= arguments.drone_count <= 6:
        parser.error("--drone-count must be between one and six")
    for name in ("maximum_time", "goal_distance_widths", "startup_timeout", "run_timeout"):
        value = getattr(arguments, name)
        if not isfinite(value) or value <= 0:
            parser.error(f"--{name.replace('_', '-')} must be finite and positive")
    try:
        manifest_path = run_study(arguments)
    except ValueError as error:
        parser.error(str(error))
    print(f"Saved {manifest_path}")


if __name__ == "__main__":
    main()
