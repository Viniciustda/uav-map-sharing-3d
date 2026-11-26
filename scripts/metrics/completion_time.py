#!/usr/bin/env python3
import argparse
from pathlib import Path

from common import write_metric


def main() -> None:
    """Write median completion time from successful UAV trials."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("--scenario", default="all")
    arguments = parser.parse_args()
    write_metric(
        arguments.manifest, arguments.scenario, "completion_time",
        "Median completion time (s)",
        lambda drone: drone["flight_seconds"]
        if drone["status"] == "arrived" and not drone["collided"] else None,
    )


if __name__ == "__main__":
    main()
