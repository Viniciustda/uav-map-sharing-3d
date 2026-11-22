#!/usr/bin/env python3
"""stops.py: plot safety stops in all UAV missions.

Author: Vinicius Trindade
Date:   Nov 19, 2026
"""

import argparse
from pathlib import Path

from common import write_metric


def main() -> None:
    """Write median stops across successful and unfinished UAV trials.

    @author Vinicius Trindade
    @date Nov 19, 2026
    @brief Preserve failure behavior in the stopping metric.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("--scenario", default="all")
    arguments = parser.parse_args()
    write_metric(
        arguments.manifest, arguments.scenario, "stops",
        "Median safety stops per UAV", lambda drone: drone["stops"],
    )


if __name__ == "__main__":
    main()
