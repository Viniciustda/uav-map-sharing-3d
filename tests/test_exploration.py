"""Verify exploration geometry, map exchange, and route provenance.

Author: Gustavo Ferreira Dias
Date:   Nov 23, 2026
"""

import json
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from unittest import TestCase

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

from run_swarm_navigation import DroneState, _exchange, _plan
from uav_map_sharing import exploration_course
from uav_map_sharing.map_events import MapEventRecorder
from uav_map_sharing.map_sharing import (
    AlignmentError, SharedMapStore, Strategy,
)
from uav_map_sharing.voxel_map import VoxelMap


class ExplorationTests(TestCase):
    """Check observation provenance without starting a simulator."""

    def test_course_uses_model_width_and_distinct_destinations(self) -> None:
        """Check floor placement and the ordered lateral goal offsets.

        @author Gustavo Ferreira Dias
        @date Nov 23, 2026
        @brief Keep collision geometry, world dimensions and goals consistent.
        @param self - test case
        """
        width = 0.4
        obstacles = exploration_course.geometry(width)
        names = {item["name"] for item in obstacles}
        self.assertEqual(len(names), len(obstacles))
        for item in obstacles:
            self.assertEqual(item["center"][2], item["size"][2] / 2)
            self.assertTrue(all(extent > 0 for extent in item["size"]))
        goals = [
            exploration_course.goal(
                identifier, (0.0, 4 * width * index, width), width, 13.0, 0.0
            )
            for index, identifier in enumerate(range(1, 4))
        ]
        self.assertTrue(all(goal[0] > 10 * width for goal in goals))
        self.assertLess(goals[0][1], 0.0)
        self.assertGreater(goals[2][1], 8 * width)

    def test_exchange_records_changes_and_recipients(self) -> None:
        """Observe a newly occupied voxel displacing prior free evidence.

        @author Gustavo Ferreira Dias
        @date Nov 23, 2026
        @brief Verify incremental maps and zero-error source novelty.
        @param self - test case
        """
        first = (0, 0, 0)
        changed = (1, 0, 0)
        peer_cell = (2, 0, 0)
        home = VoxelMap(1.0, {first, changed})
        peer = VoxelMap(1.0, {first}, {peer_cell})
        position = (0.5, 0.5, 0.5)
        states = [
            DroneState(
                identifier, 1, 1, 1, 1, position,
                0.1, 0.1, 0.0, SharedMapStore(identifier, voxel_map),
                position, position,
            )
            for identifier, voxel_map in enumerate((home, peer), 1)
        ]
        alignment = AlignmentError((0.0, 0.0, 0.0), 0.0, 0.0, 0.0)
        with TemporaryDirectory() as directory:
            path = Path(directory) / "map-events.jsonl"
            recorder = MapEventRecorder(path)
            _exchange(states, 1, alignment, recorder)
            home.free_cells.remove(changed)
            home.occupied_cells.add(changed)
            _exchange(states, 2, alignment, recorder, 0.2)
            events = [
                json.loads(line)
                for line in path.read_text(encoding="utf-8").splitlines()
            ]

        self.assertEqual(events[0]["uavs"][0]["free_added"],
                         [list(first), list(changed)])
        update = events[1]["uavs"][0]
        self.assertEqual(events[1]["seconds"], 0.2)
        self.assertEqual(update["position"], list(position))
        self.assertEqual(update["free_removed"], [list(changed)])
        self.assertEqual(update["occupied_added"], [list(changed)])
        self.assertEqual(update["free_voxels"], 1)
        self.assertEqual(
            {
                (event["sender_id"], event["receiver_id"]):
                (event["version"], event["peer_only_occupied_voxels"])
                for event in events[1]["transfers"]
            },
            {(1, 2): (2, 1), (2, 1): (2, 1)},
        )

    def test_route_counts_peer_only_confirmed_cells(self) -> None:
        """Compare evidence along a known route to the receiver's local map.

        @author Gustavo Ferreira Dias
        @date Nov 23, 2026
        @brief Count only peer observations used by the exact planning view.
        @param self - test case
        """
        position = (0.5, 0.5, 0.5)
        goal = (2.5, 0.5, 0.5)
        local_map = VoxelMap(1.0, {(0, 0, 0)})
        remote_map = VoxelMap(1.0, {(1, 0, 0), (2, 0, 0)}, {(0, 8, 0)})
        states = [
            DroneState(
                identifier, 1, 1, 1, 1, goal,
                0.1, 0.1, 0.0, SharedMapStore(identifier, voxel_map),
                position, position,
            )
            for identifier, voxel_map in enumerate((local_map, remote_map), 1)
        ]
        alignment = AlignmentError((0.0, 0.0, 0.0), 0.0, 0.0, 0.0)
        _exchange(states, 1, alignment)
        state = states[0]
        planning_map, clearances = state.store.planning_view(
            Strategy.SHARED, state.radius, 0.0, state.half_height,
        )
        _plan(state, planning_map, clearances, goal, 0.0)
        self.assertNotIn("peer_free_route_voxels", state.planning_events[-1])

        state.record_peer_evidence = True
        _plan(state, planning_map, clearances, goal, 0.0)
        event = state.planning_events[-1]
        self.assertEqual(event["selection"], "known_route")
        self.assertEqual(event["peer_free_route_voxels"], 2)
        self.assertEqual(event["peer_occupied_voxels"], 1)
