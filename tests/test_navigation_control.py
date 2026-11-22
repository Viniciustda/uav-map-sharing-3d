"""test_navigation_control.py: check flight commands and mission measurements.

Author: Gustavo Ferreira Dias
Date:   Nov 18, 2026
"""

from collections import deque
from unittest import TestCase
from unittest.mock import Mock, call, patch

from scripts import run_navigation
from uav_map_sharing.motion_profile import (
    has_stopped_forward, position_reference,
)
from uav_map_sharing.voxel_map import Point3D, VoxelMap


class NavigationControlTests(TestCase):
    """Exercise the controller against step-indexed positions and LiDAR hits.

    @author Gustavo Ferreira Dias
    @date Nov 18, 2026
    @brief Check control decisions with one sensor sector per simulated second.
    """

    def fly(
        self, positions: list[Point3D], goal: Point3D,
        hits: list[list[Point3D]], collision_step: int | None = None,
    ) -> tuple[dict, list]:
        """Run navigation with explicit readings for each simulator step.

        @author Gustavo Ferreira Dias
        @date Nov 18, 2026
        @brief Collect the mission result and commanded target positions.
        @param self - test case
        @param positions - measured positions starting at the first scan
        @param goal - destination in the same coordinate frame
        @param hits - world-space LiDAR endpoints per step
        @param collision_step - optional one-based step touching the obstacle
        @return result dictionary and calls to set the flight target
        """
        client = Mock()
        sim = client.require.return_value
        sim.handle_world = -1
        sim.simulation_stopped = 0
        sim.getObject.side_effect = str
        sim.getSimulationState.return_value = 0
        sim.getSimulationTimeStep.return_value = 1.0
        sim.getObjectFloatParam.return_value = 0.0
        sim.getSimulationTime.side_effect = lambda: client.step.call_count
        sim.getObjectPosition.side_effect = lambda handle, frame: (
            (0.0, 0.0, 0.0) if handle == "/Floor"
            else positions[client.step.call_count - 1]
        )
        sim.checkCollision.side_effect = lambda collection, handle: (
            int(client.step.call_count == collision_step
                and handle == "/obstacle_1"), None
        )
        scans = zip(positions, hits)
        with (
            patch.object(run_navigation, "RemoteAPIClient",
                         return_value=client),
            patch.object(run_navigation, "_model_radius", return_value=0.6),
            patch.object(run_navigation, "_model_half_height", return_value=0.0),
            patch.object(run_navigation, "read_world_scan", side_effect=scans),
        ):
            result = run_navigation.run(
                goal, 1.0, 1.0, 0.05, len(positions) - 1,
                maximum_speed=1.0, acceleration=2.0,
            )
        sim.stopSimulation.assert_called_once_with()
        return result, sim.setObjectPosition.call_args_list

    def test_new_obstacle_interrupts_motion_to_a_free_waypoint(self) -> None:
        """Hold on reduced clearance and count one stop until the mission ends.

        @author Gustavo Ferreira Dias
        @date Nov 18, 2026
        @brief Recheck clearance after a new observation during flight.
        @param self - test case
        """
        start = (0.5, 0.5, 1.5)
        position = (0.75, 0.5, 1.5)
        goal = (2.5, 0.5, 1.5)
        result, commands = self.fly(
            [start, position, position, position], goal,
            [[(4.5, 0.5, 1.5)], [(1.5, 1.5, 1.5)], [], []],
        )
        self.assertEqual(commands, [
            call("/target", (1.25, 0.5, 1.5), -1),
            call("/target", position, -1),
        ])
        self.assertEqual(result["status"], "no_safe_route")
        self.assertEqual(result["stops"], 1)
        self.assertEqual(result["replans"], 2)
        self.assertEqual(result["distance_meters"], 0.25)
        self.assertEqual(result["flight_seconds"], 2.0)
        self.assertFalse(result["collided"])
        self.assertEqual(len(result["safety_events"]), 1)
        self.assertFalse(result["safety_events"][0]["segment_safe"])

    def test_blocked_segment_waits_for_drone_to_settle(self) -> None:
        """Allow the drone to regain its hold position before replanning.

        @author Gustavo Ferreira Dias
        @date Nov 18, 2026
        @brief Count one stop while the drone brakes and returns to its hold.
        @param self - test case
        """
        start, hold = (0.5, 0.5, 1.5), (0.75, 0.5, 1.5)
        drift = (0.87, 0.5, 1.5)
        positions = [start, hold, drift, hold, hold]
        hits = [[(4.5, 0.5, 1.5)], [(1.5, 1.5, 1.5)], [], [], []]
        result, commands = self.fly(positions, (2.5, 0.5, 1.5), hits)
        self.assertEqual(commands[-1], call("/target", hold, -1))
        self.assertEqual(len(commands), 2)
        self.assertEqual(result["status"], "no_safe_route")
        self.assertEqual(result["stops"], 1)
        self.assertEqual(result["flight_seconds"], 3.0)

    def test_route_reaches_exact_goal_on_last_step(self) -> None:
        """Complete a known route even when arrival coincides with the limit.

        @author Gustavo Ferreira Dias
        @date Nov 18, 2026
        @brief Verify the goal waypoint, elapsed time and distance.
        @param self - test case
        """
        goal = (2.5, 0.5, 1.5)
        positions = [(0.5, 0.5, 1.5), (1.25, 0.5, 1.5), goal, goal]
        result, commands = self.fly(
            positions, goal, [[(4.5, 0.5, 1.5)], [], [], []]
        )
        self.assertEqual(commands, [
            call("/target", (1.25, 0.5, 1.5), -1),
            call("/target", (2.25, 0.5, 1.5), -1),
            call("/target", goal, -1),
        ])
        self.assertEqual(result["status"], "arrived")
        self.assertEqual(result["replans"], 1)
        self.assertEqual(result["stops"], 0)
        self.assertEqual(result["distance_meters"], 2.0)
        self.assertEqual(result["flight_seconds"], 3.0)
        self.assertEqual(result["waypoints_reached"], 1)
        self.assertEqual(
            [sample["position"] for sample in result["flight_trace"]],
            positions[1:],
        )
        self.assertEqual(result["flight_trace"][-1]["target"], goal)

    def test_collision_precedes_arrival(self) -> None:
        """Mark a contact on the arrival step as a failed mission.

        @author Gustavo Ferreira Dias
        @date Nov 18, 2026
        @brief Check that the contact is counted even at the requested goal.
        @param self - test case
        """
        positions = [(0.5, 0.5, 1.5), (1.5, 0.5, 1.5)]
        result, _ = self.fly(
            positions, positions[-1], [[(4.5, 0.5, 1.5)], []],
            collision_step=2,
        )
        self.assertEqual(result["status"], "collision")
        self.assertTrue(result["collided"])
        self.assertEqual(result["distance_meters"], 1.0)

    def test_collision_during_initial_scan_ends_mission(self) -> None:
        """Report contact before the first motion command.

        @author Gustavo Ferreira Dias
        @date Nov 18, 2026
        @brief Keep initial scan collisions in the mission outcome.
        @param self - test case
        """
        positions = [(0.5, 0.5, 1.5), (1.5, 0.5, 1.5)]
        result, commands = self.fly(
            positions, positions[-1], [[(4.5, 0.5, 1.5)], []],
            collision_step=1,
        )
        self.assertEqual(result["status"], "collision")
        self.assertTrue(result["collided"])
        self.assertEqual(result["flight_seconds"], 0.0)
        self.assertEqual(commands, [])

    def test_turn_waits_for_measured_speed(self) -> None:
        """Hold the corner until the measured braking distance fits.

        @author Gustavo Ferreira Dias
        @date Nov 18, 2026
        @brief Reject a fast crossing of the turn and then release it at rest.
        @param self - test case
        """
        start = (0.5, 0.5, 1.5)
        turn = (1.5, 0.5, 1.5)
        goal = (1.5, 1.5, 1.5)
        positions = [start, (0.65, 0.5, 1.5), turn, turn,
                     (1.5, 1.25, 1.5), goal, goal]
        hits = [[(3.5, 0.5, 1.5), (3.5, 3.5, 1.5)]] + [[]] * 6
        result, commands = self.fly(positions, goal, hits)
        self.assertEqual(commands, [
            call("/target", (1.25, 0.5, 1.5), -1),
            call("/target", turn, -1), call("/target", turn, -1),
            call("/target", (1.5, 1.25, 1.5), -1),
            call("/target", goal, -1), call("/target", goal, -1),
        ])
        self.assertEqual(result["status"], "arrived")
        self.assertEqual(result["stops"], 0)
        arrivals = result["segment_arrivals"]
        self.assertEqual([segment["seconds"] for segment in arrivals],
                         [3.0, 6.0])

    def test_long_segment_falls_back_to_safe_prefix(self) -> None:
        """Use the available part of a straight corridor up to a new obstacle.

        @author Gustavo Ferreira Dias
        @date Nov 18, 2026
        @brief Preserve a safe first step when the distant segment is blocked.
        @param self - test case
        """
        voxel_map = VoxelMap(1.0)
        voxel_map.free_cells.update({(x, 0, 1) for x in range(4)})
        voxel_map.occupied_cells.add((2, 1, 1))
        points = deque(voxel_map.center_of((x, 0, 1)) for x in range(1, 4))
        count = run_navigation._straight_prefix(
            voxel_map, (0.5, 0.5, 1.5), points, {(2, 1, 1): 0.6}, 0.0,
        )
        self.assertEqual(count, 1)

    def test_short_segment_uses_a_triangular_profile(self) -> None:
        """Verify acceleration and braking on a segment below cruise length.

        @author Gustavo Ferreira Dias
        @date Nov 18, 2026
        @brief Check reference positions before, at and after peak speed.
        @param self - test case
        """
        start, end = (0.0, 0.0, 0.0), (0.0, 0.0, 1.0)
        for elapsed, height in [(0.5, 0.125), (1.0, 0.5),
                                (1.5, 0.875), (2.5, 1.0)]:
            self.assertEqual(position_reference(start, end, elapsed, 2.0, 1.0),
                             (0.0, 0.0, height))

    def test_turn_requires_old_direction_to_stop(self) -> None:
        """Keep a turn pending while the drone still advances along it.

        @author Vinicius Trindade
        @date Nov 18, 2026
        @brief Distinguish small forward drift from reversal at a corner.
        @param self - test case
        """
        start, end = (0.0, 0.0, 0.0), (1.0, 0.0, 0.0)
        previous = (1.01, 0.0, 0.0)
        self.assertFalse(has_stopped_forward(
            start, end, previous, (1.02, 0.1, 0.0)
        ))
        self.assertTrue(has_stopped_forward(
            start, end, previous, (1.01, 0.1, 0.0)
        ))
        self.assertTrue(has_stopped_forward(
            start, end, previous, (1.00, 0.1, 0.0)
        ))

    def test_frontier_endpoint_waits_for_braking_room(self) -> None:
        """Treat the end of an exploration route as a possible turn.

        @author Vinicius Trindade
        @date Nov 18, 2026
        @brief Keep the last frontier waypoint until motion settles.
        @param self - test case
        """
        start = (0.5, 0.5, 1.5)
        frontier = (1.5, 0.5, 1.5)
        positions = [start, (1.39, 0.5, 1.5), (1.51, 0.5, 1.5),
                     (1.51, 0.5, 1.5)]
        with patch.object(run_navigation, "_plan_waypoints",
                          return_value=deque([frontier])):
            result, _ = self.fly(
                positions, (3.5, 0.5, 1.5),
                [[(4.5, 0.5, 1.5)], [], [], []],
            )
        self.assertEqual(result["segment_arrivals"][0]["seconds"], 3.0)
