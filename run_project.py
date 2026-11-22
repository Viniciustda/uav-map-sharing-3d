#!/usr/bin/env python3
"""run_project.py: start the default three-UAV navigation trial.

Author: Vinicius Trindade
Date:   Nov 19, 2026
"""

from importlib import import_module
import os
from pathlib import Path
import sys


def main() -> None:
    """Launch the simulator runner with documented trial defaults.

    @author Vinicius Trindade
    @date Nov 19, 2026
    @brief Keep the project runnable from one Python script.
    """
    root = Path(__file__).resolve().parent
    try:
        import_module("coppeliasim_zmqremoteapi_client")
    except ImportError as error:
        environment = root / ".venv"
        python = environment / "bin" / "python"
        if Path(sys.prefix).resolve() != environment.resolve() and os.access(
            python, os.X_OK
        ):
            os.execv(python, [str(python), str(root / "run_project.py"),
                              *sys.argv[1:]])
        raise SystemExit(
            f"Cannot load the CoppeliaSim client ({error}). "
            "From the project directory, run:\n"
            "  python3 -m venv .venv\n"
            "  .venv/bin/python -m pip install -r requirements.txt"
        ) from error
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
