#!/usr/bin/env python3
"""distance.py: plot traveled distance for completed missions.

Author: Vinicius Trindade
Date:   Nov 19, 2026
"""

import argparse
from pathlib import Path

from common import write_metric


def main() -> None:
    """Write median path length from successful UAV trials.

    @author Vinicius Trindade
    @date Nov 19, 2026
    @brief Keep unfinished flights out of the completion-distance metric.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("--scenario", default="all")
    arguments = parser.parse_args()
    write_metric(
        arguments.manifest, arguments.scenario, "distance",
        "Median completion distance (m)",
        lambda drone: drone["distance_meters"]
        if drone["status"] == "arrived" and not drone["collided"] else None,
    )


if __name__ == "__main__":
    main()
