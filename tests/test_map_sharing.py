"""test_map_sharing.py: verify source snapshots and adaptive margins.

Author: Vinicius Trindade
Date:   Nov 18, 2026
"""

import unittest
from unittest.mock import patch

from uav_map_sharing.map_sharing import (
    AlignmentError, MapSnapshot, SharedMapStore, Strategy,
)
from uav_map_sharing.path_planner import (
    plan_known_route, plan_with_clearances, segment_is_safe,
)
from uav_map_sharing.voxel_map import CellState, VoxelMap


class MapSharingTests(unittest.TestCase):
    """Check map provenance and strategy-specific planning views.

    @author Vinicius Trindade
    @date Nov 18, 2026
    @brief Group deterministic map exchange tests.
    """

    def test_repeated_snapshot_is_not_accumulated(self) -> None:
        """Keep one current snapshot from each source.

        @author Vinicius Trindade
        @date Nov 18, 2026
        @brief Ignore repeated and older versions of a source map.
        """
        local = VoxelMap(1.0)
        sender = VoxelMap(1.0)
        sender.occupied_cells.add((2, 0, 0))
        store = SharedMapStore(own_id=1, local_map=local)
        alignment = AlignmentError((0, 0, 0), 0, 0, 0)
        first = MapSnapshot.from_map(2, 1, sender, (0, 0, 0))
        store.receive(first, alignment)
        sender.occupied_cells.add((3, 0, 0))
        store.receive(first, alignment)
        self.assertEqual(store.received[2][0].occupied_cells, {(2, 0, 0)})
        store.receive(MapSnapshot.from_map(2, 2, sender, (0, 0, 0)), alignment)
        self.assertEqual(len(store.received[2][0].occupied_cells), 2)

    def test_transformed_free_cells_are_reused_for_unchanged_snapshot(self) -> None:
        """Transform a received free-space snapshot only once.

        @author Vinicius Trindade
        @date Nov 20, 2026
        @brief Reuse aligned free cells across repeated planning views.
        """
        sender = VoxelMap(1.0)
        sender.free_cells.update({(0, 0, 0), (1, 0, 0)})
        store = SharedMapStore(1, VoxelMap(1.0))
        store.receive(
            MapSnapshot.from_map(2, 1, sender, (0, 0, 0)),
            AlignmentError((1, 0, 0), 0, 1, 0),
        )
        with patch.object(store, "_align_cell", wraps=store._align_cell) as align:
            first, _ = store.planning_view(Strategy.SHARED, 0, 0)
            second, _ = store.planning_view(Strategy.SHARED, 0, 0)
        self.assertEqual(align.call_count, len(sender.free_cells))
        self.assertEqual(first.free_cells, {(1, 0, 0), (2, 0, 0)})
        self.assertEqual(second.free_cells, first.free_cells)

    def test_newer_snapshot_replaces_cached_free_cells(self) -> None:
        """Discard aligned free cells from an older source version.

        @author Vinicius Trindade
        @date Nov 20, 2026
        @brief Refresh remote free space when a newer snapshot arrives.
        """
        sender = VoxelMap(1.0)
        sender.free_cells.add((0, 0, 0))
        store = SharedMapStore(1, VoxelMap(1.0))
        alignment = AlignmentError((1, 0, 0), 0, 1, 0)
        store.receive(MapSnapshot.from_map(2, 1, sender, (0, 0, 0)), alignment)
        with patch.object(store, "_align_cell", wraps=store._align_cell) as align:
            first, _ = store.planning_view(Strategy.SHARED, 0, 0)
            sender.free_cells.clear()
            sender.free_cells.add((3, 0, 0))
            store.receive(
                MapSnapshot.from_map(2, 2, sender, (0, 0, 0)), alignment,
            )
            second, _ = store.planning_view(Strategy.SHARED, 0, 0)
        self.assertEqual(align.call_count, 2)
        self.assertEqual(first.free_cells, {(1, 0, 0)})
        self.assertEqual(second.free_cells, {(4, 0, 0)})

    def test_zero_alignment_preserves_remote_free_cell_indices(self) -> None:
        """Use the source grid directly when frames coincide.

        @author Vinicius Trindade
        @date Nov 20, 2026
        @brief Preserve positive and negative free cells with zero error.
        """
        sender = VoxelMap(0.1)
        sender.free_cells.update({(-3, -2, -1), (0, 0, 0), (4, 5, 6)})
        store = SharedMapStore(1, VoxelMap(0.1))
        store.receive(
            MapSnapshot.from_map(2, 1, sender, (0, 0, 0)),
            AlignmentError((0, 0, 0), 0, 0, 0),
        )
        with patch.object(store, "_align_cell", wraps=store._align_cell) as align:
            first, _ = store.planning_view(Strategy.SHARED, 0, 0)
            second, _ = store.planning_view(Strategy.SHARED, 0, 0)
        self.assertEqual(align.call_count, 0)
        self.assertEqual(first.free_cells, sender.free_cells)
        self.assertEqual(second.free_cells, sender.free_cells)

    def test_local_map_mutation_remains_visible_with_cached_remote_free(self) -> None:
        """Read live local evidence despite cached remote evidence.

        @author Vinicius Trindade
        @date Nov 20, 2026
        @brief Show new local free and occupied cells in the next planning view.
        """
        local = VoxelMap(1.0)
        sender = VoxelMap(1.0)
        sender.free_cells.add((1, 0, 0))
        store = SharedMapStore(1, local)
        store.receive(
            MapSnapshot.from_map(2, 1, sender, (0, 0, 0)),
            AlignmentError((0, 0, 0), 0, 0, 0),
        )
        first, _ = store.planning_view(Strategy.SHARED, 0, 0)
        local.free_cells.add((4, 0, 0))
        local.occupied_cells.add((1, 0, 0))
        second, _ = store.planning_view(Strategy.SHARED, 0, 0)
        self.assertEqual(first.state((4, 0, 0)), CellState.UNKNOWN)
        self.assertEqual(first.state((1, 0, 0)), CellState.FREE)
        self.assertEqual(second.state((4, 0, 0)), CellState.FREE)
        self.assertEqual(second.state((1, 0, 0)), CellState.OCCUPIED)

    def test_alignment_changes_only_received_evidence(self) -> None:
        """Preserve the local map while shifting source data.

        @author Vinicius Trindade
        @date Nov 18, 2026
        @brief Apply translation error only to the other drone's map.
        """
        local = VoxelMap(1.0)
        local.occupied_cells.add((0, 0, 0))
        sender = VoxelMap(1.0)
        sender.occupied_cells.add((2, 0, 0))
        sender.free_cells.add((0, 0, 0))
        store = SharedMapStore(1, local)
        store.receive(
            MapSnapshot.from_map(2, 1, sender, (0, 0, 0)),
            AlignmentError((1, 0, 0), 0, 1, 0),
        )
        local_view, _ = store.planning_view(Strategy.LOCAL, 0, 0)
        shared_view, _ = store.planning_view(Strategy.SHARED, 0, 0)
        self.assertEqual(local_view.occupied_cells, {(0, 0, 0)})
        self.assertEqual(shared_view.occupied_cells, {(0, 0, 0), (3, 0, 0)})
        self.assertEqual(shared_view.state((0, 0, 0)), CellState.OCCUPIED)
        self.assertEqual(local.occupied_cells, {(0, 0, 0)})

    def test_adaptive_margin_grows_with_angular_leverage(self) -> None:
        """Check the geometric response to remote pose uncertainty.

        @author Vinicius Trindade
        @date Nov 18, 2026
        @brief Assign a larger margin to remote obstacles farther from the anchor.
        """
        local = VoxelMap(1.0)
        sender = VoxelMap(1.0)
        sender.occupied_cells.update({(1, 0, 0), (4, 0, 0)})
        store = SharedMapStore(1, local)
        store.receive(
            MapSnapshot.from_map(2, 1, sender, (0.5, 0.5, 0.5)),
            AlignmentError((0, 0, 0), 0, 0.5, 0.2),
        )
        _, shared = store.planning_view(Strategy.SHARED, 0, 0)
        _, fixed = store.planning_view(Strategy.SHARED_FIXED, 0, 0.3)
        _, adaptive = store.planning_view(Strategy.SHARED_ADAPTIVE, 0, 0)
        self.assertAlmostEqual(shared[(1, 0, 0)], 0)
        self.assertAlmostEqual(fixed[(1, 0, 0)] - shared[(1, 0, 0)], 0.3)
        self.assertGreater(adaptive[(4, 0, 0)], adaptive[(1, 0, 0)])

    def test_remote_clearance_tracks_grid_rounding(self) -> None:
        """Only cover the displacement introduced by receiver quantization.

        @author Vinicius Trindade
        @date Nov 19, 2026
        @brief Preserve exact alignment and account for a shifted voxel center.
        """
        sender = VoxelMap(1.0)
        sender.occupied_cells.add((2, 0, 0))
        store = SharedMapStore(1, VoxelMap(1.0))
        store.receive(
            MapSnapshot.from_map(2, 1, sender, (0, 0, 0)),
            AlignmentError((0.1, 0, 0), 0, 0.1, 0),
        )
        _, clearance = store.planning_view(Strategy.SHARED, 0.2, 0)
        self.assertAlmostEqual(clearance[(2, 0, 0)], 0.3)

    def test_ground_voxel_uses_measured_vertical_extent(self) -> None:
        """Allow a short goal at a body-safe altitude above known floor.

        @author Vinicius Trindade
        @date Nov 19, 2026
        @brief Distinguish floor clearance from the larger horizontal radius.
        """
        local = VoxelMap(0.1)
        local.free_cells.add((4, 0, 4))
        local.occupied_cells.add((4, 0, 0))
        store = SharedMapStore(1, local)
        start = (0.48, 0.05, 0.47)
        goal = (0.41, 0.0, 0.41)
        view, spherical = store.planning_view(Strategy.LOCAL, 0.318, 0)
        _, measured = store.planning_view(Strategy.LOCAL, 0.318, 0, 0.269)
        self.assertFalse(segment_is_safe(view, start, goal, spherical))
        self.assertTrue(segment_is_safe(view, start, goal, measured))

    def test_low_obstacle_needs_horizontal_and_vertical_clearance(self) -> None:
        """Reject a low obstacle intersecting the conservative body box.

        @author Vinicius Trindade
        @date Nov 19, 2026
        @brief Cover a mixed horizontal and vertical near-collision.
        """
        local = VoxelMap(0.1)
        local.free_cells.add((0, 3, 2))
        local.occupied_cells.add((0, 0, 0))
        store = SharedMapStore(1, local)
        point = (0.05, 0.32, 0.27)
        view, clearances = store.planning_view(
            Strategy.LOCAL, 0.318, 0, 0.269,
        )
        self.assertFalse(segment_is_safe(view, point, point, clearances))
        center = local.center_of((0, 3, 2))
        self.assertIsNone(plan_with_clearances(
            view, center, center, clearances,
        ))

    def test_error_must_fit_its_declared_bound(self) -> None:
        """Reject an injected offset beyond the stated uncertainty.

        @author Vinicius Trindade
        @date Nov 18, 2026
        @brief Keep experimental error and assumed bound consistent.
        """
        with self.assertRaises(ValueError):
            AlignmentError((1, 0, 0), 0, 0.5, 0)

    def test_local_strategy_preserves_local_obstacle_clearance(self) -> None:
        """Match a route planned directly on the local map.

        @author Vinicius Trindade
        @date Nov 18, 2026
        @brief Avoid adding remote quantization to a local observation.
        """
        local = VoxelMap(1.0)
        local.free_cells.update({(0, 0, 0), (1, 0, 0)})
        local.occupied_cells.add((1, 1, 0))
        store = SharedMapStore(1, local)
        view, clearance = store.planning_view(Strategy.LOCAL, 0, 0)
        start = local.center_of((0, 0, 0))
        goal = local.center_of((1, 0, 0))
        self.assertEqual(
            plan_with_clearances(view, start, goal, clearance),
            plan_known_route(local, start, goal, 0),
        )

    def test_local_evidence_sets_clearance_at_overlapping_cell(self) -> None:
        """Keep locally seen geometry when a remote obstacle overlaps it.

        @author Vinicius Trindade
        @date Nov 18, 2026
        @brief Give local evidence precedence over uncertain remote evidence.
        """
        local = VoxelMap(1.0)
        local.occupied_cells.add((2, 0, 0))
        sender = VoxelMap(1.0)
        sender.occupied_cells.add((2, 0, 0))
        store = SharedMapStore(1, local)
        store.receive(
            MapSnapshot.from_map(2, 1, sender, (0, 0, 0)),
            AlignmentError((0, 0, 0), 0, 1, 0),
        )
        _, clearance = store.planning_view(Strategy.SHARED_ADAPTIVE, 0.1, 0)
        self.assertEqual(clearance[(2, 0, 0)], 0.1)

    def test_local_free_cell_resolves_remote_occupied_conflict(self) -> None:
        """Use the local observation when remote alignment moves an obstacle.

        @author Vinicius Trindade
        @date Nov 18, 2026
        @brief Let confirmed local free space reject a remote false obstacle.
        """
        local = VoxelMap(1.0)
        local.free_cells.add((2, 0, 0))
        sender = VoxelMap(1.0)
        sender.occupied_cells.add((2, 0, 0))
        store = SharedMapStore(1, local)
        store.receive(
            MapSnapshot.from_map(2, 1, sender, (0, 0, 0)),
            AlignmentError((0, 0, 0), 0, 1, 0),
        )
        view, clearance = store.planning_view(Strategy.SHARED_ADAPTIVE, 0, 0)
        self.assertEqual(view.state((2, 0, 0)), CellState.FREE)
        self.assertNotIn((2, 0, 0), clearance)
