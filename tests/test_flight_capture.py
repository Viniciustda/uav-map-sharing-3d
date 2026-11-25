"""Check field survey transforms and the origin of displayed LiDAR beams.

Author: Gustavo Ferreira Dias
Date:   Nov 24, 2026
"""

from math import dist, sqrt
from unittest import TestCase
from unittest.mock import Mock

from uav_map_sharing.flight_capture import FlightCapture, survey_surface
from uav_map_sharing.voxel_map import VoxelMap


class FlightCaptureTests(TestCase):
    """Check evidence against known world-space examples."""

    def test_shape_vertices_use_world_pose(self) -> None:
        """@author Gustavo Ferreira Dias
        @date Nov 24, 2026
        @brief Preserve a translated and rotated triangle in the survey.
        @param self - active test case
        """
        sim = Mock()
        sim.getShapeMesh.return_value = ([0, 0, 0, 1, 0, 0, 0, 1, 0],
                                         [0, 1, 2], [])
        sim.getObjectMatrix.return_value = [0, -1, 0, 2, 1, 0, 0, 3,
                                            0, 0, 1, 4]
        sim.getObjectAlias.return_value = "station_wall"
        self.assertEqual(survey_surface(sim, 4), {
            "name": "station_wall",
            "vertices": [[2, 3, 4], [2, 4, 4], [1, 3, 4]],
            "triangles": [[0, 1, 2]],
        })

    def test_sampled_return_retains_its_optical_origin(self) -> None:
        """@author Gustavo Ferreira Dias
        @date Nov 24, 2026
        @brief Keep the flatter actual beam without biasing all-hit statistics.
        @param self - active test case
        """
        capture = FlightCapture.__new__(FlightCapture)
        capture.bins = {}
        capture.count = 0
        capture.squared_error = capture.maximum_error = 0.0
        grid = VoxelMap(1.0)
        first = (1.5, 0.5, 0.75)
        second = (1.50, 0.50, 0.50)
        capture.observe(1, (0.50, 0.50, 0.50), [first], grid)
        second_origin = (0.60, 0.50, 0.50)
        capture.observe(1, second_origin, [second], grid)
        capture.observe(2, (-1.0, -1.0, -1.0), [(-0.1, -1.0, -1.0)], grid)
        self.assertEqual(len(capture.bins[1]), 1)
        _, start, end = next(iter(capture.bins[1].values()))
        self.assertEqual((start, end), (second_origin, second))
        self.assertEqual(capture.count, 3)
        other_error = dist((-0.1, -1, -1), (-0.5, -0.5, -0.5))
        self.assertAlmostEqual(capture.maximum_error, other_error)
        self.assertAlmostEqual(sqrt(capture.squared_error),
                               sqrt(0.25 ** 2 + other_error ** 2))
