"""photogrammetry_metrics.py: evaluate sparse reconstructions in world meters.

Author: Gustavo Ferreira Dias
Date:   Nov 22, 2026
"""

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


def fit_similarity(source, target):
    """Fit an orientation-preserving least squares similarity.

    @author Gustavo Ferreira Dias
    @date Nov 22, 2026
    @brief Recover a metric frame from corresponding camera centers.
    @param source - reconstructed centers as rows
    @param target - corresponding world centers in meters
    @return scale, rotation matrix and translation vector
    """
    source = np.asarray(source)
    target = np.asarray(target)
    x = source - source.mean(axis=0)
    y = target - target.mean(axis=0)
    if min(np.linalg.matrix_rank(x), np.linalg.matrix_rank(y)) < 2:
        raise ValueError("similarity alignment requires noncollinear camera centers")
    left, singular, right = np.linalg.svd(y.T @ x)
    signs = np.ones(3)
    signs[-1] = np.sign(np.linalg.det(left @ right))
    rotation = (left * signs) @ right
    scale = np.dot(singular, signs) / np.sum(x ** 2)
    translation = target.mean(axis=0) - scale * rotation @ source.mean(axis=0)
    return float(scale), rotation, translation


def pose_metrics(estimated, reference, names):
    """Summarize camera accuracy for a specified evaluation set.

    @author Gustavo Ferreira Dias
    @date Nov 22, 2026
    @brief Measure center, orientation and baseline errors in world coordinates.
    @param estimated - camera-to-world transforms indexed by filename
    @param reference - reference transforms indexed by filename
    @param names - filenames used for evaluation
    @return metrics for the selected cameras
    """
    positions = np.array([estimated[n][:3, 3] for n in names])
    truth = np.array([reference[n][:3, 3] for n in names])
    errors = np.linalg.norm(positions - truth, axis=1)
    angles = [
        np.degrees(Rotation.from_matrix(
            estimated[n][:3, :3].T @ reference[n][:3, :3]
        ).magnitude()) for n in names
    ]
    pairs = np.triu_indices(len(names), k=1)
    baselines = np.linalg.norm(truth[pairs[0]] - truth[pairs[1]], axis=1)
    observed = np.linalg.norm(positions[pairs[0]] - positions[pairs[1]], axis=1)
    distinct = baselines > 0
    return {
        "evaluation_images": names,
        "center_rmse_m": float(np.sqrt(np.mean(errors ** 2))),
        "orientation_rmse_deg": float(np.sqrt(np.mean(np.square(angles)))),
        "median_absolute_relative_baseline_error": (
            float(np.median(np.abs(observed[distinct] / baselines[distinct] - 1)))
            if np.any(distinct) else None
        ),
    }


def surface_metrics(points, surfaces, spacing, tolerance):
    """Measure cloud accuracy and sampled coverage of finite rectangles.

    @author Gustavo Ferreira Dias
    @date Nov 22, 2026
    @brief Compare metric points with simulator reference surfaces in both directions.
    @param points - reconstructed world points as rows
    @param surfaces - named planar rectangles with four cyclic world corners
    @param spacing - maximum sample cell edge in meters
    @param tolerance - world distance defining a covered sample or surface inlier
    @return accuracy statistics and coverage for each reference surface
    """
    if not surfaces or len(points) == 0 or min(spacing, tolerance) <= 0:
        raise ValueError("positive spacing, tolerance, points and surfaces required")
    tree = cKDTree(points)
    nearest_surface = np.full(len(points), np.inf)
    coverage = []
    total_area = covered_area = 0.0
    for surface in surfaces:
        corners = np.asarray(surface["corners"], dtype=float)
        origin = corners[0]
        edges = corners[[1, 3]] - origin
        lengths = np.linalg.norm(edges, axis=1)
        if np.any(lengths <= 0) or not np.allclose(corners[2], origin + edges.sum(axis=0)):
            raise ValueError(f"invalid surface rectangle: {surface['name']}")
        unit = edges / lengths[:, None]
        if not np.isclose(unit[0] @ unit[1], 0):
            raise ValueError(f"surface edges must be orthogonal: {surface['name']}")
        offsets = points - origin
        projections = np.clip(offsets @ unit.T, 0, lengths)
        distances = np.linalg.norm(offsets - projections @ unit, axis=1)
        nearest_surface = np.minimum(nearest_surface, distances)
        counts = np.ceil(lengths / spacing).astype(int)
        u, v = np.meshgrid((np.arange(counts[0]) + 0.5) / counts[0],
                           (np.arange(counts[1]) + 0.5) / counts[1])
        samples = origin + u.reshape(-1, 1) * edges[0] + v.reshape(-1, 1) * edges[1]
        sample_distances, _ = tree.query(samples)
        fraction = float(np.mean(sample_distances <= tolerance))
        area = float(np.prod(lengths))
        covered_area += area * fraction
        total_area += area
        coverage.append({"name": surface["name"], "samples": len(samples),
                         "area_m2": area, "covered_fraction": fraction})
    return {
        "median_point_to_surface_m": float(np.median(nearest_surface)),
        "p90_point_to_surface_m": float(np.percentile(nearest_surface, 90)),
        "points_within_tolerance_fraction": float(np.mean(nearest_surface <= tolerance)),
        "reference_area_covered_fraction": covered_area / total_area,
        "surfaces": coverage,
    }
