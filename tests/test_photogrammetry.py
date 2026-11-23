"""Test metric alignment, camera perturbations and finite reference surfaces.

Author: Gustavo Ferreira Dias
Date:   Nov 22, 2026
"""

from unittest import TestCase, skipUnless
from importlib.util import find_spec


@skipUnless(all(find_spec(name) for name in ("numpy", "scipy", "pycolmap")),
            "install requirements-photogrammetry.txt for reconstruction tests")
class PhotogrammetryTests(TestCase):
    """Independent metric examples for the three-way comparison."""

    def test_similarity_restores_metric_frame(self):
        """Recover the known transform of noncollinear coplanar cameras.

        @author Gustavo Ferreira Dias
        @date Nov 22, 2026
        @brief Verify the alignment scale, direction and origin.
        @param self - test instance
        """
        import numpy as np
        from uav_map_sharing.photogrammetry_metrics import fit_similarity

        centers = np.array([[1, 0, 0], [0, 1, 0], [1, 1, 0]])
        rotation = np.array([[0, -1, 0], [1, 0, 0], [0, 0, 1]])
        shift = [2, 3, 4]
        target = 3 * centers @ rotation.T + shift
        scale, estimate, offset = fit_similarity(centers, target)
        self.assertAlmostEqual(scale, 3)
        np.testing.assert_allclose(estimate, rotation, atol=1e-12)
        np.testing.assert_allclose(offset, shift)

    def test_perturbations_keep_requested_magnitudes(self):
        """Check metric displacement and relative orientation for every photo.

        @author Gustavo Ferreira Dias
        @date Nov 22, 2026
        @brief Verify perturbations preserve the original pose dictionary.
        @param self - test instance
        """
        import numpy as np
        from uav_map_sharing.photogrammetry_reconstruction import perturbed_poses

        reference = {"a": np.eye(4), "b": np.eye(4)}
        poses = perturbed_poses(reference, 0.05, 2, 0)
        for name, pose in poses.items():
            self.assertAlmostEqual(np.linalg.norm(pose[:3, 3]), 0.05)
            cosine = (np.trace(pose[:3, :3]) - 1) / 2
            self.assertAlmostEqual(np.degrees(np.arccos(cosine)), 2)
            np.testing.assert_array_equal(reference[name], np.eye(4))

    def test_rectangle_has_finite_edges(self):
        """Measure a point outside the boundary of a planar rectangle.

        @author Gustavo Ferreira Dias
        @date Nov 22, 2026
        @brief Check the distance to the edge of a finite surface.
        @param self - test instance
        """
        import numpy as np
        from uav_map_sharing.photogrammetry_metrics import surface_metrics

        surface = {"name": "square", "corners": [[0, 0, 0], [1, 0, 0],
                                                 [1, 1, 0], [0, 1, 0]]}
        result = surface_metrics(np.array([[2, 0.5, 0]]), [surface], 0.1, 0.1)
        self.assertAlmostEqual(result["median_point_to_surface_m"], 1)
        self.assertEqual(result["reference_area_covered_fraction"], 0)
