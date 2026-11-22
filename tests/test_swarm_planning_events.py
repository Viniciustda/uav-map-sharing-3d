"""test_swarm_planning_events.py: verify recorded route decisions.

Author: Vinicius Trindade
Date:   Nov 19, 2026
"""

from pathlib import Path
import json
import sys
from unittest import TestCase
from unittest.mock import Mock, mock_open, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

from run_swarm_navigation import (
    DroneState, _plan, _write_planning_event, run,
)
from uav_map_sharing.map_sharing import AlignmentError, Strategy
from uav_map_sharing.voxel_map import VoxelMap


class SwarmPlanningEventTests(TestCase):
    """Check that plan records match the route sent to the controller.

    @author Vinicius Trindade
    @date Nov 19, 2026
    @brief Cover known, frontier and unavailable routes.
    """

    def make_state(self, goal: tuple[float, float, float]) -> DroneState:
        """Create a planner state without a simulator process.

        @author Vinicius Trindade
        @date Nov 19, 2026
        @brief Supply the current pose and map to the real planner.
        @param self - test case
        @param goal - exact mission destination
        @return drone state used by one planning decision
        """
        return DroneState(
            identifier=1, drone=1, target=2, sensor=3, parts=4,
            goal=goal, radius=0.0, half_height=0.0,
            minimum_altitude=0.0, store=Mock(),
            position=(0.2, 0.2, 0.2), command_target=(0.2, 0.2, 0.2),
        )

    def test_known_route_records_exact_goal(self) -> None:
        """Preserve the off-center goal in the chosen route.

        @author Vinicius Trindade
        @date Nov 19, 2026
        @brief Match the event route to the controller waypoints.
        @param self - test case
        """
        voxel_map = VoxelMap(1.0, {(0, 0, 0), (1, 0, 0)})
        goal = (1.2, 0.2, 0.2)
        state = self.make_state(goal)
        waypoints = _plan(state, voxel_map, {}, goal, 4.0)
        event = state.planning_events[0]
        self.assertEqual(event["selection"], "known_route")
        self.assertEqual(event["endpoint"], goal)
        self.assertEqual(event["route"][1:], list(waypoints))
        self.assertEqual(event["distance_steps"], 1)
        self.assertEqual(event["remaining_steps"], 0)
        self.assertEqual(event["seconds"], 4.0)

    def test_frontier_and_unavailable_route_records(self) -> None:
        """Keep a frontier choice distinct from having no safe route.

        @author Vinicius Trindade
        @date Nov 19, 2026
        @brief Record the selected frontier and empty-route outcome.
        @param self - test case
        """
        goal = (3.2, 0.2, 0.2)
        frontier_map = VoxelMap(1.0, {(0, 0, 0), (1, 0, 0)})
        frontier_state = self.make_state(goal)
        route = _plan(frontier_state, frontier_map, {}, goal, 5.0)
        event = frontier_state.planning_events[0]
        self.assertEqual(event["selection"], "frontier")
        self.assertEqual(event["endpoint"], (1.5, 0.5, 0.5))
        self.assertEqual(event["route"][1:], list(route))
        self.assertEqual(event["distance_steps"], 1)

        isolated_map = VoxelMap(1.0, {(0, 0, 0)})
        isolated_state = self.make_state(goal)
        self.assertFalse(_plan(isolated_state, isolated_map, {}, goal, 6.0))
        self.assertEqual(
            isolated_state.planning_events[0]["selection"], "no_route"
        )
        self.assertEqual(isolated_state.planning_events[0]["route"], [])

    def test_incremental_record_survives_without_final_result(self) -> None:
        """Write a planning decision before the mission result exists.

        @author Vinicius Trindade
        @date Nov 19, 2026
        @brief Preserve route evidence when a long run later times out.
        @param self - test case
        """
        voxel_map = VoxelMap(1.0, {(0, 0, 0), (1, 0, 0)})
        goal = (3.2, 0.2, 0.2)
        state = self.make_state(goal)
        state.planning_events_output = Path("results/decision-record.jsonl")
        stream = mock_open()
        _plan(state, voxel_map, {}, goal, 5.0)
        with patch.object(Path, "open", stream):
            _write_planning_event(state)
        written = stream().write.call_args.args[0]
        self.assertEqual(json.loads(written)["endpoint"], [1.5, 0.5, 0.5])
        self.assertEqual(json.loads(written)["uav_id"], 1)

    def test_programmatic_run_rejects_event_path_outside_results(self) -> None:
        """Apply the output boundary without using the command-line parser.

        @author Vinicius Trindade
        @date Nov 19, 2026
        @brief Reject an event destination outside the project results.
        @param self - test case
        """
        alignment = AlignmentError((0.0, 0.0, 0.0), 0.0, 0.0, 0.0)
        with self.assertRaisesRegex(ValueError, "inside results"):
            run(
                1, Strategy.LOCAL, 1.0, 1.0, 1.0,
                0.1, 1.0, 1.0, 0.0, 0.0, alignment,
                1.0, "open", planning_events_output=Path("/tmp/events.jsonl"),
            )
