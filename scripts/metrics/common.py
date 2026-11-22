"""common.py: load matched trials and write one experimental metric.

Author: Vinicius Trindade
Date:   Nov 19, 2026
"""

from __future__ import annotations

import csv
from collections import defaultdict
import json
from math import isfinite, nan
import os
from pathlib import Path
from statistics import median
from typing import Callable

REPOSITORY_ROOT = Path(__file__).resolve().parents[2]
STRATEGIES = ("local", "shared", "shared_fixed", "shared_adaptive")


def load_groups(
    manifest_path: Path, scenario: str,
) -> dict[tuple[str, float, float, float, str], list[dict]]:
    """Read completed trial results without changing their source files.

    @author Vinicius Trindade
    @date Nov 19, 2026
    @brief Group UAV observations by layout, width, offset, error and strategy.
    @param manifest_path - batch manifest inside the repository
    @param scenario - selected scene or all scenes
    @return grouped per-UAV result records
    """
    manifest_path = manifest_path.resolve()
    if not manifest_path.is_relative_to(REPOSITORY_ROOT):
        raise ValueError("the manifest must be inside this repository")
    manifest = json.loads(manifest_path.read_text())
    groups = defaultdict(list)
    for entry in manifest["runs"]:
        if scenario != "all" and entry["scenario"] != scenario:
            continue
        result_path = (manifest_path.parent / entry["result"]).resolve()
        if not result_path.is_relative_to(manifest_path.parent):
            raise ValueError("a trial path escapes the experiment directory")
        result = json.loads(result_path.read_text())
        key = (
            entry["scenario"], float(entry["obstacle_width_widths"]),
            float(entry.get("lateral_start_offset_widths", 0.0)),
            float(entry.get("alignment_scale", 1.0)),
            entry["strategy"],
        )
        groups[key].extend(result["drones"])
    return dict(groups)


def output_directory(manifest_path: Path, scenario: str) -> Path:
    """Place derived figures beside the corresponding raw experiment.

    @author Vinicius Trindade
    @date Nov 19, 2026
    @brief Keep all generated outputs inside the repository.
    @param manifest_path - batch manifest
    @param scenario - selected scene name
    @return output directory for the selected scene
    """
    directory = manifest_path.resolve().parent / "metrics" / scenario
    if not directory.is_relative_to(REPOSITORY_ROOT):
        raise ValueError("metric output must remain inside the repository")
    directory.mkdir(parents=True, exist_ok=True)
    return directory


def write_metric(
    manifest_path: Path, scenario: str, name: str, unit: str,
    value_of: Callable[[dict], float | None],
    percentage: bool = False,
) -> Path:
    """Compute a metric and create its CSV and SVG figure.

    @author Vinicius Trindade
    @date Nov 19, 2026
    @brief Report sample counts and plot grouped values without imputation.
    @param manifest_path - completed or partial batch manifest
    @param scenario - selected scene or all scenes
    @param name - metric filename stem
    @param unit - value unit shown on the figure
    @param value_of - per-UAV metric or None for a censored observation
    @param percentage - whether to use a success proportion
    @return path of the written CSV file
    """
    groups = load_groups(manifest_path, scenario)
    if not groups:
        raise ValueError("the manifest has no completed trials for this scene")
    settings = json.loads(manifest_path.read_text())["requested_settings"]
    base_translation = settings.get("translation", (0.0, 0.0, 0.0))
    cache = REPOSITORY_ROOT / ".runtime" / "matplotlib"
    cache.mkdir(parents=True, exist_ok=True)
    os.environ["MPLCONFIGDIR"] = str(cache)
    import matplotlib
    matplotlib.use("Agg")
    from matplotlib import pyplot as plt

    for scene in sorted({key[0] for key in groups}):
        directory = output_directory(manifest_path, scene)
        rows = []
        for key in sorted(groups, key=lambda item: (
            item[0], item[1], item[2], item[3], STRATEGIES.index(item[4]),
        )):
            if key[0] != scene:
                continue
            observations = [value_of(drone) for drone in groups[key]]
            values = [value for value in observations if value is not None]
            if any(not isfinite(value) for value in values):
                raise ValueError("metric values must be finite")
            value = (
                sum(values) / len(observations) if percentage
                else median(values) if values else None
            )
            rows.append({
                "scenario": scene,
                "obstacle_width_widths": key[1],
                "lateral_start_offset_widths": key[2],
                "alignment_scale": key[3],
                "translation_x_m": key[3] * base_translation[0],
                "translation_y_m": key[3] * base_translation[1],
                "translation_z_m": key[3] * base_translation[2],
                "yaw_rad": key[3] * settings.get("yaw", 0.0),
                "translation_bound_m": key[3] * settings.get(
                    "translation_bound", 0.0
                ),
                "yaw_bound_rad": key[3] * settings.get("yaw_bound", 0.0),
                "strategy": key[4],
                "uav_trials": len(observations),
                "observations": len(values),
                "value": value,
                "unit": unit,
            })
        csv_path = directory / f"{name}.csv"
        with csv_path.open("w", newline="") as output:
            writer = csv.DictWriter(output, fieldnames=rows[0].keys())
            writer.writeheader()
            writer.writerows(rows)
        conditions = sorted({
            (row["obstacle_width_widths"],
             row["lateral_start_offset_widths"], row["alignment_scale"])
            for row in rows
        })
        figure, axes = plt.subplots(figsize=(max(6, 2 * len(conditions)), 4))
        colors = ("#386cb0", "#f0027f", "#bf5b17", "#1b9e77")
        for index, strategy in enumerate(STRATEGIES):
            strategy_rows = {
                (row["obstacle_width_widths"],
                 row["lateral_start_offset_widths"],
                 row["alignment_scale"]): row for row in rows
                if row["strategy"] == strategy
            }
            x_positions = [
                condition_index + (index - 1.5) * 0.2
                for condition_index in range(len(conditions))
            ]
            heights = [
                strategy_rows[condition]["value"]
                if condition in strategy_rows
                and strategy_rows[condition]["value"] is not None
                else nan
                for condition in conditions
            ]
            axes.bar(x_positions, heights, width=0.18,
                     label=strategy, color=colors[index])
        if all(row["value"] is None for row in rows):
            axes.text(0.5, 0.5, "No eligible observations",
                      transform=axes.transAxes, ha="center")
        axes.set_xticks(
            range(len(conditions)),
            [f"{width:g}, {offset:g}, {scale:g}"
             for width, offset, scale in conditions],
        )
        axes.set_xlabel("Width, start offset (drone widths), alignment scale")
        axes.set_ylabel(unit)
        axes.set_title(f"{name.replace('_', ' ').title()} in {scene}")
        axes.legend()
        if percentage:
            axes.set_ylim(0, 1)
        figure.tight_layout()
        figure.savefig(directory / f"{name}.svg")
        plt.close(figure)
    return csv_path
