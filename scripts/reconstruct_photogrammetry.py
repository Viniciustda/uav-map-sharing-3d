#!/usr/bin/env python3
"""reconstruct_photogrammetry.py: compare sparse photo-based 3D reconstructions.

Author: Gustavo Ferreira Dias
Date:   Nov 22, 2026
"""

import argparse
import os
from pathlib import Path
import sys


def main():
    """Execute the sparse reconstruction comparison on a captured photo dataset.

    @author Gustavo Ferreira Dias
    @date Nov 22, 2026
    @brief Run matched CPU trials and export three metric colored point clouds.
    """
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--translation-error", type=float, default=0.05,
                        help="fixed translation magnitude in m (test convention: 0.05)")
    parser.add_argument("--rotation-error-deg", type=float, default=2.0,
                        help="fixed rotation magnitude in degrees (test convention: 2)")
    parser.add_argument("--seed", type=int, default=0,
                        help="reproducibility convention: 0")
    parser.add_argument("--threads", type=int, default=1,
                        help="CPU budget for the low-resource workstation: 1")
    parser.add_argument("--surface-spacing", type=float, default=0.10,
                        help="reference sample spacing in m (test convention: 0.10)")
    parser.add_argument("--surface-tolerance", type=float, default=0.10,
                        help="coverage threshold in m (test convention: 0.10)")
    args = parser.parse_args()
    for key in ("OPENBLAS_NUM_THREADS", "OMP_NUM_THREADS", "MKL_NUM_THREADS"):
        os.environ[key] = str(args.threads)
    sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
    from uav_map_sharing.photogrammetry_reconstruction import evaluate_models

    results = evaluate_models(
        args.dataset.resolve(), args.output.resolve(), args.translation_error,
        args.rotation_error_deg, args.seed, args.threads,
        args.surface_spacing, args.surface_tolerance,
    )
    for name, metrics in results["models"].items():
        print(f"{name}: {metrics['registered_images']} images, {metrics['points']} points")


if __name__ == "__main__":
    main()
