#!/usr/bin/env python3
"""run_project.py: start the default three-UAV navigation trial.

Author: Vinicius Trindade
Date:   Nov 19, 2026
"""

from pathlib import Path
import sys


def main() -> None:
    """Launch the simulator runner with documented trial defaults.

    @author Vinicius Trindade
    @date Nov 19, 2026
    @brief Keep the project runnable from one Python script.
    """
    root = Path(__file__).resolve().parent
    sys.path.insert(0, str(root / "src"))
    sys.path.insert(0, str(root / "scripts"))
    sys.argv[1:1] = [
        "--strategy", "shared",
        "--drone-count", "3",
        "--maximum-time", "35",
        "--fixed-margin", "0",
        "--run-timeout", "1200",
    ]
    from scripts.run_swarm_navigation import main as run_navigation

    run_navigation()


if __name__ == "__main__":
    main()
