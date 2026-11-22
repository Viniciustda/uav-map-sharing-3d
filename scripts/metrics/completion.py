#!/usr/bin/env python3
"""completion.py: plot collision-free mission completion by strategy.

Author: Vinicius Trindade
Date:   Nov 19, 2026
"""

import argparse
from pathlib import Path

from common import write_metric


def main() -> None:
    """Write the completion proportion and its source count.

    @author Vinicius Trindade
    @date Nov 19, 2026
    @brief Count arrival without collision for every UAV trial.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("--scenario", default="all")
    arguments = parser.parse_args()
    write_metric(
        arguments.manifest, arguments.scenario, "completion",
        "Collision-free completion proportion",
        lambda drone: float(
            drone["status"] == "arrived" and not drone["collided"]
        ),
        percentage=True,
    )


if __name__ == "__main__":
    main()
