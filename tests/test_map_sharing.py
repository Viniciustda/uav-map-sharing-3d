"""test_map_sharing.py: verify source snapshots and adaptive margins.

Author: Vinicius Trindade
Date:   Nov 18, 2026
"""

import unittest
from math import sqrt

from uav_map_sharing.map_sharing import (
    AlignmentError, MapSnapshot, SharedMapStore, Strategy,
)
from uav_map_sharing.path_planner import plan_known_route, plan_with_clearances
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
        self.assertAlmostEqual(shared[(1, 0, 0)], sqrt(3) / 2)
        self.assertAlmostEqual(fixed[(1, 0, 0)] - shared[(1, 0, 0)], 0.3)
        self.assertGreater(adaptive[(4, 0, 0)], adaptive[(1, 0, 0)])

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
