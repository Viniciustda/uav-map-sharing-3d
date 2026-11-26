from pathlib import Path
from types import SimpleNamespace
import sys
from unittest import TestCase
from unittest.mock import Mock, call

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

from run_swarm_navigation import _reserve_swarm_step
from uav_map_sharing.peer_avoidance import reserve_motions


class PeerAvoidanceTests(TestCase):
    """Check collision decisions for representative body trajectories."""

    def test_crossing_paths_hold_the_later_uav(self) -> None:
        """Reserve a crossing that is clear of the later start position."""
        starts = [(-1, 0, 1), (0, -1, 1)]
        proposed = [(1, 0, 1), (0, 1, 1)]
        extents = [(0.1, 0.1, 0.1)] * 2

        approved, held = reserve_motions(starts, proposed, extents)

        self.assertEqual(approved, [proposed[0], starts[1]])
        self.assertEqual(held, [1])

    def test_moving_apart_does_not_conflict(self) -> None:
        """Approve both bodies when their separation increases."""
        starts = [(-1, 0, 1), (1, 0, 1)]
        proposed = [(-2, 0, 1), (2, 0, 1)]
        extents = [(0.25, 0.25, 0.25)] * 2

        self.assertEqual(reserve_motions(starts, proposed, extents),
                         (proposed, []))

    def test_same_crossing_point_at_different_times_is_safe(self) -> None:
        """Approve two paths that visit their intersection at different times."""
        starts = [(-2, 0, 1), (0, -1, 1)]
        proposed = [(2, 0, 1), (0, 3, 1)]
        extents = [(0.1, 0.1, 0.1)] * 2

        self.assertEqual(reserve_motions(starts, proposed, extents),
                         (proposed, []))

    def test_stationary_teammate_blocks_a_move(self) -> None:
        """Protect a held teammate from a body that moves toward it."""
        starts = [(0, 0, 1), (2, 0, 1)]
        proposed = [(1.5, 0, 1), starts[1]]
        extents = [(0.25, 0.25, 0.25)] * 2

        self.assertEqual(reserve_motions(starts, proposed, extents),
                         (starts, [0]))

    def test_crossing_xy_paths_at_different_heights(self) -> None:
        """Approve horizontal crossings separated in altitude."""
        starts = [(-1, 0, 1), (0, -1, 2)]
        proposed = [(1, 0, 1), (0, 1, 2)]
        extents = [(0.1, 0.1, 0.2)] * 2

        self.assertEqual(reserve_motions(starts, proposed, extents),
                         (proposed, []))

    def test_head_on_route_holds_both_bodies(self) -> None:
        """Accept a safe deadlock when both paths end at the other start."""
        starts = [(0, 0, 1), (2, 0, 1)]
        proposed = [(2, 0, 1), (0, 0, 1)]
        extents = [(0.25, 0.25, 0.25)] * 2

        self.assertEqual(reserve_motions(starts, proposed, extents),
                         (starts, [0, 1]))

    def test_rejects_initial_contact(self) -> None:
        """Reject an initial state already touching at body boundaries."""
        with self.assertRaisesRegex(ValueError, "initial UAV"):
            reserve_motions(
                [(0, 0, 1), (0.5, 0, 1)],
                [(0, 0, 1), (0.5, 0, 1)],
                [(0.25, 0.25, 0.25)] * 2,
            )

    def test_rejects_invalid_input_geometry(self) -> None:
        """Reject mismatched, nonfinite and negative inputs."""
        with self.assertRaises(ValueError):
            reserve_motions([(0, 0, 1)], [], [(1, 1, 1)])
        with self.assertRaises(ValueError):
            reserve_motions([(0, 0, 1)], [(float("nan"), 0, 1)],
                            [(1, 1, 1)])
        with self.assertRaises(ValueError):
            reserve_motions([(0, 0, 1)], [(0, 0, 1)], [(-1, 1, 1)])


class SwarmReservationTests(TestCase):
    """Check that reservations gate simulator commands."""

    def test_conflicting_reference_is_held_and_ramped_from_current_pose(self) -> None:
        """Apply approved endpoints only after the shared reservation."""
        sim = Mock(handle_world=-1)
        starts = [(-1, 0, 1), (0, -1, 1)]
        proposed = [(1, 0, 1), (0, 1, 1)]
        states = [
            SimpleNamespace(
                position=start, command_target=end,
                reference_offset=(0, 0, 0), radius=0.1,
                body_half_height=0.1, status="running",
                peer_waiting=False, stops=0, safety_events=[],
                segment_start=None, segment_time=0.0,
                drone=index + 1, target=index + 11,
            )
            for index, (start, end) in enumerate(zip(starts, proposed))
        ]
        commands = [(True, proposed[0]), (True, proposed[1])]

        _reserve_swarm_step(
            sim, states, commands, now=1.0, start_time=0.0, dt=0.05,
        )

        self.assertEqual(commands, [(True, proposed[0]), (False, None)])
        self.assertEqual(states[1].command_target, starts[1])
        self.assertEqual(states[1].segment_start, starts[1])
        self.assertEqual(states[1].segment_time, 1.05)
        self.assertEqual(states[1].stops, 1)
        self.assertEqual(states[1].safety_events[0]["reason"],
                         "peer_reservation")
        self.assertEqual(sim.setObjectPosition.call_args_list, [
            call(11, proposed[0], -1), call(1, proposed[0], -1),
            call(12, starts[1], -1), call(2, starts[1], -1),
        ])
