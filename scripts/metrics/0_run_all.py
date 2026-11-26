#!/usr/bin/env python3
import argparse
from pathlib import Path
import subprocess
import sys

SCRIPTS = (
    "completion.py", "completion_time.py", "distance.py", "stops.py",
    "planning_time.py", "latex_tables.py",
)


def main() -> None:
    """Run each standalone metric script in a fixed order."""
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("--scenario", default="all")
    arguments = parser.parse_args()
    directory = Path(__file__).resolve().parent
    for name in SCRIPTS:
        subprocess.run([
            sys.executable, str(directory / name), str(arguments.manifest),
            "--scenario", arguments.scenario,
        ], check=True)


if __name__ == "__main__":
    main()
