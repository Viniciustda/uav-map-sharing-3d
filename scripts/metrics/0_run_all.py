#!/usr/bin/env python3
"""0_run_all.py: generate every metric figure and LaTeX table.

Author: Vinicius Trindade
Date:   Nov 19, 2026
"""

import argparse
from pathlib import Path
import subprocess
import sys

SCRIPTS = (
    "completion.py", "completion_time.py", "distance.py", "stops.py",
    "planning_time.py", "latex_tables.py",
)


def main() -> None:
    """Run each standalone metric script in a fixed order.

    @author Vinicius Trindade
    @date Nov 19, 2026
    @brief Build derived outputs from one existing batch manifest.
    """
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
