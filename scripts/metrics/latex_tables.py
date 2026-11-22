#!/usr/bin/env python3
"""latex_tables.py: write separate LaTeX tables from metric CSV files.

Author: Vinicius Trindade
Date:   Nov 19, 2026
"""

import argparse
import csv
from pathlib import Path

from common import load_groups, output_directory

METRICS = (
    "completion", "completion_time", "distance", "stops", "planning_time",
)


def main() -> None:
    """Generate one LaTeX table per metric and selected scene.

    @author Vinicius Trindade
    @date Nov 19, 2026
    @brief Preserve both the estimate and its observation count.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("--scenario", default="all")
    arguments = parser.parse_args()
    groups = load_groups(arguments.manifest, arguments.scenario)
    for scenario in sorted({key[0] for key in groups}):
        directory = output_directory(arguments.manifest, scenario)
        for metric in METRICS:
            with (directory / f"{metric}.csv").open(newline="") as source:
                rows = list(csv.DictReader(source))
            lines = [
                r"\begin{tabular}{lrrrrrr}",
                r"\hline",
                r"Strategy & Width & Start offset & Error scale & Value & Observations & UAV trials \\",
                r"\hline",
            ]
            for row in rows:
                value = (
                    "N/A" if row["value"] in ("", "None")
                    else f"{float(row['value']):.3f}"
                )
                strategy = row["strategy"].replace("_", r"\_")
                lines.append(
                    f"{strategy} & {row['obstacle_width_widths']} & "
                    f"{row['lateral_start_offset_widths']} & "
                    f"{row['alignment_scale']} & "
                    f"{value} & {row['observations']} & "
                    f"{row['uav_trials']} " + r"\\"
                )
            lines.extend((r"\hline", r"\end{tabular}"))
            (directory / f"{metric}.tex").write_text("\n".join(lines) + "\n")


if __name__ == "__main__":
    main()
