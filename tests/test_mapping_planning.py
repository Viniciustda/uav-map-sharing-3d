"""test_mapping_planning.py: verify voxel updates and known-space routes.

Author: Vinicius Trindade
Date:   Nov 17, 2026
"""

import unittest

from uav_map_sharing.coppelia_sensor import transform_points
from uav_map_sharing.path_planner import (
    BoxClearance, plan_known_route, plan_to_frontier, segment_is_safe,
)
from uav_map_sharing.voxel_map import CellState, VoxelMap


class MappingPlanningTests(unittest.TestCase):
    """Check the mapping and planning boundary on small scenes.

    @author Vinicius Trindade
    @date Nov 17, 2026
    @brief Group deterministic mapping and navigation tests.
    """

    def test_cloud_matrix_transforms_points_into_world_frame(self) -> None:
        """Verify rotation and translation of packed cloud coordinates.

        @author Vinicius Trindade
        @date Nov 17, 2026
        @brief Check the coordinate convention used by CoppeliaSim.
        """
        matrix = [0, -1, 0, 2, 1, 0, 0, 3, 0, 0, 1, 4]
        self.assertEqual(
            transform_points([1, 0, 0, 0, 1, 0], matrix),
            [(2, 4, 4), (1, 3, 4)],
        )

    def test_scan_marks_free_and_occupied_at_different_heights(self) -> None:
        """Check that 3D rays preserve their vertical component.

        @author Vinicius Trindade
        @date Nov 17, 2026
        @brief Verify free, occupied, and unknown states after two rays.
        """
        voxel_map = VoxelMap(resolution=1.0)
        voxel_map.integrate_scan(
            (0.5, 0.5, 0.5),
            [(2.5, 0.5, 0.5), (0.5, 0.5, 2.5)],
        )
        self.assertEqual(voxel_map.state((1, 0, 0)), CellState.FREE)
        self.assertEqual(voxel_map.state((0, 0, 1)), CellState.FREE)
        self.assertEqual(voxel_map.state((2, 0, 0)), CellState.OCCUPIED)
        self.assertEqual(voxel_map.state((0, 0, 2)), CellState.OCCUPIED)
        self.assertEqual(voxel_map.state((1, 1, 1)), CellState.UNKNOWN)

    def test_oblique_ray_uses_measured_coordinates(self) -> None:
        """Check a ray that crosses a cell away from its center.

        @author Vinicius Trindade
        @date Nov 17, 2026
        @brief Keep every crossed voxel in the free-space evidence.
        """
        voxel_map = VoxelMap(resolution=1.0)
        voxel_map.integrate_scan((0.9, 0.1, 0.5), [(2.1, 1.9, 0.5)])
        self.assertEqual(voxel_map.state((1, 1, 0)), CellState.FREE)

    def test_ray_ends_on_grid_corner_with_mixed_directions(self) -> None:
        """Stop each axis inside the endpoint voxel.

        @author Gustavo Ferreira Dias
        @date Nov 18, 2026
        @brief Cover simultaneous boundary crossings at a scan endpoint.
        """
        voxel_map = VoxelMap(1.0)
        voxel_map.integrate_scan((0.5, 0.5, 0.5), [(1.0, 0.0, 0.5)])
        self.assertEqual(voxel_map.free_cells, {(0, 0, 0)})
        self.assertEqual(voxel_map.occupied_cells, {(1, 0, 0)})

    def test_route_changes_height_around_a_blocked_cell(self) -> None:
        """Require a known, obstacle-free route with altitude change.

        @author Vinicius Trindade
        @date Nov 17, 2026
        @brief Check A* around a blocked voxel in a sparse 3D corridor.
        """
        voxel_map = VoxelMap(resolution=1.0)
        voxel_map.free_cells.update(
            {(0, 0, 0), (0, 0, 1), (1, 0, 1), (2, 0, 1), (2, 0, 0)}
        )
        voxel_map.occupied_cells.add((1, 0, 0))
        route = plan_known_route(
            voxel_map, (0.5, 0.5, 0.5), (2.5, 0.5, 0.5), 0.0
        )
        self.assertIsNotNone(route)
        self.assertIn((1.5, 0.5, 1.5), route)
        self.assertNotIn((1.5, 0.5, 0.5), route)

    def test_unknown_goal_has_no_confirmed_route(self) -> None:
        """Keep unknown space outside the confirmed-free graph.

        @author Vinicius Trindade
        @date Nov 17, 2026
        @brief Reject a destination that has not been observed.
        """
        voxel_map = VoxelMap(resolution=1.0)
        voxel_map.free_cells.add((0, 0, 0))
        self.assertIsNone(
            plan_known_route(voxel_map, (0.5, 0.5, 0.5), (1.5, 0.5, 0.5), 0.0)
        )

    def test_clearance_measures_distance_to_voxel_surface(self) -> None:
        """Check a margin below the distance to an adjacent obstacle.

        @author Vinicius Trindade
        @date Nov 17, 2026
        @brief Distinguish sub-voxel margins using geometric distance.
        """
        voxel_map = VoxelMap(resolution=1.0)
        voxel_map.free_cells.update({(0, 0, 0), (1, 0, 0)})
        voxel_map.occupied_cells.add((1, 1, 0))
        self.assertIsNotNone(
            plan_known_route(voxel_map, (0.5, 0.5, 0.5), (1.5, 0.5, 0.5), 0.4)
        )
        self.assertIsNone(
            plan_known_route(voxel_map, (0.5, 0.5, 0.5), (1.5, 0.5, 0.5), 0.5)
        )

    def test_unknown_goal_uses_reachable_frontier(self) -> None:
        """Navigate to observed free space near an unknown destination.

        @author Vinicius Trindade
        @date Nov 18, 2026
        @brief Pick the closest reachable frontier to the destination.
        """
        voxel_map = VoxelMap(1.0)
        voxel_map.free_cells.update({(0, 0, 0), (1, 0, 0), (2, 0, 0)})
        route = plan_to_frontier(
            voxel_map, (0.5, 0.5, 0.5), (3.5, 0.5, 0.5), {}
        )
        self.assertEqual(route, [
            (0.5, 0.5, 0.5), (1.5, 0.5, 0.5), (2.5, 0.5, 0.5)
        ])

    def test_robot_center_is_connected_to_mounted_sensor(self) -> None:
        """Connect a robot center below its sensor to measured free space.

        @author Vinicius Trindade
        @date Nov 18, 2026
        @brief Mark the robot's current mounting segment as free.
        """
        voxel_map = VoxelMap(1.0)
        voxel_map.integrate_scan((0.5, 0.5, 2.5), [(2.5, 0.5, 2.5)])
        voxel_map.mark_robot_pose((0.5, 0.5, 0.5), (0.5, 0.5, 2.5))
        self.assertEqual(voxel_map.state((0, 0, 0)), CellState.FREE)
        self.assertEqual(voxel_map.state((0, 0, 1)), CellState.FREE)

    def test_frontier_at_current_cell_does_not_request_motion(self) -> None:
        """Avoid a zero-length movement to the current frontier.

        @author Vinicius Trindade
        @date Nov 18, 2026
        @brief Return no route when observation has no safe next cell.
        """
        voxel_map = VoxelMap(1.0)
        voxel_map.free_cells.add((0, 0, 0))
        self.assertIsNone(plan_to_frontier(
            voxel_map, (0.5, 0.5, 0.5), (5.5, 0.5, 0.5), {}
        ))

    def test_minimum_altitude_excludes_low_frontier(self) -> None:
        """Keep the route above a declared floor clearance.

        @author Vinicius Trindade
        @date Nov 18, 2026
        @brief Filter candidate flight centers below the lower bound.
        """
        voxel_map = VoxelMap(1.0)
        voxel_map.free_cells.update({
            (0, 0, 1), (1, 0, 1), (1, 0, 0), (2, 0, 0)
        })
        route = plan_to_frontier(
            voxel_map, (0.5, 0.5, 1.5), (2.5, 0.5, 0.5), {},
            minimum_altitude=1.0,
        )
        self.assertEqual(route, [(0.5, 0.5, 1.5), (1.5, 0.5, 1.5)])

    def test_new_occupied_cell_invalidates_active_segment(self) -> None:
        """Recheck a waypoint against updated local evidence.

        @author Vinicius Trindade
        @date Nov 18, 2026
        @brief Reject a segment after its intermediate cell becomes occupied.
        """
        voxel_map = VoxelMap(1.0)
        voxel_map.free_cells.update({(0, 0, 0), (1, 0, 0), (2, 0, 0)})
        start = (0.5, 0.5, 0.5)
        end = (2.5, 0.5, 0.5)
        self.assertTrue(segment_is_safe(voxel_map, start, end, {}))
        voxel_map.free_cells.remove((1, 0, 0))
        voxel_map.occupied_cells.add((1, 0, 0))
        self.assertFalse(segment_is_safe(
            voxel_map, start, end, {(1, 0, 0): 0.0}
        ))

    def test_segment_rejects_goal_near_obstacle_face(self) -> None:
        """Check clearance at an off-center point within a free voxel.

        @author Vinicius Trindade
        @date Nov 18, 2026
        @brief Reject an endpoint closer to the obstacle than its voxel center.
        """
        voxel_map = VoxelMap(1.0)
        voxel_map.free_cells.add((0, 0, 0))
        voxel_map.occupied_cells.add((1, 0, 0))
        start = (0.5, 0.5, 0.5)
        end = (0.95, 0.5, 0.5)
        self.assertTrue(segment_is_safe(
            voxel_map, start, end, {(1, 0, 0): 0.04}
        ))
        self.assertFalse(segment_is_safe(
            voxel_map, start, end, {(1, 0, 0): 0.1}
        ))

    def test_segment_rejects_contact_with_inflated_obstacle_boundary(self) -> None:
        """Include the preceding voxel when the margin touches its face.

        @author Vinicius Trindade
        @date Nov 19, 2026
        @brief Guard the lower search bound for both clearance models.
        """
        voxel_map = VoxelMap(1.0)
        voxel_map.free_cells.add((2, 0, 0))
        voxel_map.occupied_cells.add((0, 0, 0))
        point = (2.0, 0.5, 0.5)
        for clearance in (1.0, BoxClearance(1.0, 1.0)):
            self.assertFalse(segment_is_safe(
                voxel_map, point, point, {(0, 0, 0): clearance},
            ))

    def test_segment_rejects_obstacle_at_diagonal_corner(self) -> None:
        """Check clearance between safe endpoints of a diagonal segment.

        @author Vinicius Trindade
        @date Nov 18, 2026
        @brief Reject a path that touches an occupied voxel at mid-segment.
        """
        voxel_map = VoxelMap(1.0)
        voxel_map.free_cells.update({(0, 0, 0), (1, 1, 0)})
        voxel_map.occupied_cells.add((1, 0, 0))
        self.assertFalse(segment_is_safe(
            voxel_map, (0.5, 0.5, 0.5), (1.5, 1.5, 0.5),
            {(1, 0, 0): 0.4},
        ))
