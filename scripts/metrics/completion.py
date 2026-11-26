#!/usr/bin/env python3
import argparse
from pathlib import Path

from common import write_metric


def main() -> None:
    """Write the completion proportion and its source count."""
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
