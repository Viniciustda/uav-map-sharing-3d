"""test_swarm_sensor.py: check removal of teammate LiDAR returns.

Author: Vinicius Trindade
Date:   Nov 19, 2026
"""

from unittest import TestCase

from uav_map_sharing.swarm_sensor import static_returns
from uav_map_sharing.voxel_map import VoxelMap


class SwarmSensorTests(TestCase):
    """Check that only moving drone bodies leave the static map.

    @author Vinicius Trindade
    @date Nov 19, 2026
    @brief Preserve nearby stationary returns outside measured model bounds.
    """

    def test_excludes_body_and_keeps_points_beyond_its_height(self) -> None:
        """Separate a teammate return from a nearby static return.

        @author Vinicius Trindade
        @date Nov 19, 2026
        @brief Filter horizontal and vertical model extents together.
        @param self - test case
        """
        body = (1.2, 0.0, 0.4)
        above = (1.2, 0.0, 0.8)
        beside = (1.5, 0.0, 0.4)
        self.assertEqual(
            static_returns(
                [body, above, beside],
                [((1.0, 0.0, 0.4), 0.25, 0.3)],
                0.1,
            ),
            [above, beside],
        )

    def test_excludes_endpoint_whose_voxel_center_is_inside_body(self) -> None:
        """Reject a return just outside the raw body height.

        @author Vinicius Trindade
        @date Nov 19, 2026
        @brief Include the half-voxel vertical quantization distance.
        @param self - test case
        """
        endpoint = (0.5, 0.5, 0.78)
        teammate = ((0.5, 0.5, 0.56), 0.25, 0.2)
        voxel_map = VoxelMap(0.1)
        center = voxel_map.center_of(voxel_map.cell_at(endpoint))
        self.assertLess(abs(center[2] - teammate[0][2]), teammate[2])
        self.assertEqual(static_returns([endpoint], [teammate], 0.1), [])

    def test_excludes_horizontal_voxel_center_inside_body(self) -> None:
        """Reject a return just outside the raw horizontal radius.

        @author Vinicius Trindade
        @date Nov 19, 2026
        @brief Include horizontal voxel-center quantization distance.
        @param self - test case
        """
        endpoint = (0.98, 0.5, 0.5)
        teammate = ((0.76, 0.5, 0.5), 0.2, 0.2)
        voxel_map = VoxelMap(0.1)
        center = voxel_map.center_of(voxel_map.cell_at(endpoint))
        self.assertLess(
            (center[0] - teammate[0][0]) ** 2
            + (center[1] - teammate[0][1]) ** 2,
            teammate[1] ** 2,
        )
        self.assertEqual(static_returns([endpoint], [teammate], 0.1), [])
