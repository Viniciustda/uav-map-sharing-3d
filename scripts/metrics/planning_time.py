#!/usr/bin/env python3
"""planning_time.py: plot wall-clock planning time per UAV mission.

Author: Vinicius Trindade
Date:   Nov 19, 2026
"""

import argparse
from pathlib import Path

from common import write_metric


def main() -> None:
    """Write median accumulated planning time across all UAV trials.

    @author Vinicius Trindade
    @date Nov 19, 2026
    @brief Include route planning and safety checks measured by the runner.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("--scenario", default="all")
    arguments = parser.parse_args()
    write_metric(
        arguments.manifest, arguments.scenario, "planning_time",
        "Median planning time (wall s)",
        lambda drone: drone["planning_seconds"],
    )


if __name__ == "__main__":
    main()
