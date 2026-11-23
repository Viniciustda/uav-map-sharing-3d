#!/usr/bin/env python3
"""Capture a survey, reconstruct three sparse clouds and render their preview.

Author: Gustavo Ferreira Dias
Date:   Nov 22, 2026
"""

import argparse
from math import isfinite
from pathlib import Path
import subprocess
import sys
from tempfile import mkdtemp


def main() -> None:
    """Run the two-drone photogrammetry workflow with bounded wall time.

    @author Gustavo Ferreira Dias
    @date Nov 22, 2026
    @brief Allocate a fresh result directory for each local experiment.
    """
    root = Path(__file__).resolve().parent
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--drone-count", type=int, choices=range(1, 7), default=2)
    parser.add_argument("--views-per-uav", type=int, default=8)
    parser.add_argument("--translation-error", type=float, default=0.05)
    parser.add_argument("--rotation-error-deg", type=float, default=2.0)
    parser.add_argument("--seed", type=int, default=0)
    parser.add_argument("--stage-timeout", type=int, default=300,
                        help="seconds per stage (laptop watchdog convention)")
    args = parser.parse_args()
    if args.views_per_uav < 2 or args.drone_count * args.views_per_uav < 5:
        parser.error("use at least two views per UAV and five images overall")
    if not isfinite(args.translation_error) or args.translation_error < 0:
        parser.error("--translation-error must be finite and nonnegative")
    if not 0 <= args.rotation_error_deg <= 180 or args.seed < 0:
        parser.error("use a rotation in [0, 180] degrees and a nonnegative seed")
    if args.stage_timeout <= 0:
        parser.error("--stage-timeout must be positive")
    local_python = root / ".venv/bin/python"
    python = str(local_python if local_python.is_file() else sys.executable)
    parent = root / "results/photogrammetry"
    parent.mkdir(parents=True, exist_ok=True)
    dataset = Path(mkdtemp(prefix="survey-", dir=parent))
    manifest = dataset / "dataset.json"
    output = dataset / "reconstruction"
    steps = [
        ["capture_photogrammetry.py", "--native", "--output-directory", dataset,
         "--drone-count", str(args.drone_count), "--views-per-uav", str(args.views_per_uav),
         "--run-timeout", str(args.stage_timeout)],
        ["reconstruct_photogrammetry.py", manifest, "--output", output,
         "--translation-error", str(args.translation_error), "--rotation-error-deg",
         str(args.rotation_error_deg), "--seed", str(args.seed)],
        ["preview_photogrammetry.py", manifest, output],
    ]
    print(f"Survey directory: {dataset}", flush=True)
    for script, *options in steps:
        subprocess.run([python, root / "scripts" / script, *options], cwd=root,
                       check=True, timeout=args.stage_timeout + 10)
    print(f"Comparison figure: {output / 'preview.png'}")


if __name__ == "__main__":
    main()
