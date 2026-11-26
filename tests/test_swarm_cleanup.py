from pathlib import Path
import sys
from unittest import TestCase
from unittest.mock import Mock, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

import run_swarm_navigation
from uav_map_sharing.map_sharing import AlignmentError, Strategy


class SwarmCleanupTests(TestCase):
    """Check normal and timed-out simulator cleanup."""

    def run_stub(self, timeout: bool) -> tuple[Mock, dict | None]:
        """Run the swarm entry point with a short mocked simulator cycle."""
        client = Mock()
        sim = client.require.return_value
        sim.handle_world = -1
        sim.getObject.return_value = 1
        sim.getObjectPosition.return_value = (0.0, 0.0, 0.5)
        sim.getObjectFloatParam.return_value = 0.1
        sim.getSimulationTimeStep.return_value = 1.0
        sim.getSimulationTime.side_effect = (1.0, 3.0, 3.0)
        if timeout:
            client.step.side_effect = TimeoutError("wall limit")
            sim.stopSimulation.side_effect = RuntimeError("broken socket")
        alignment = AlignmentError((0.0, 0.0, 0.0), 0.0, 0.0, 0.0)
        with (
            patch.object(run_swarm_navigation, "RemoteAPIClient",
                         return_value=client),
            patch.object(run_swarm_navigation, "_model_radius",
                         return_value=0.1),
            patch.object(run_swarm_navigation, "_model_half_height",
                         return_value=0.1),
            patch.object(run_swarm_navigation, "_observe_static"),
            patch.object(run_swarm_navigation, "_collided", return_value=False),
            patch.object(run_swarm_navigation, "_exchange"),
        ):
            result = run_swarm_navigation.run(
                1, Strategy.LOCAL, 0.1, 1.0, 1.0, 0.05,
                0.1, 0.1, 0.0, 0.0, alignment, 5.0, "open",
            )
        return sim, result

    def test_success_stops_simulation(self) -> None:
        """Stop the simulator when a mission returns normally."""
        sim, result = self.run_stub(False)
        self.assertEqual(result["drones"][0]["status"], "time_limit")
        sim.stopSimulation.assert_called_once_with()

    def test_timeout_keeps_original_error(self) -> None:
        """Leave the failed socket to the owning session on timeout."""
        with self.assertRaisesRegex(TimeoutError, "wall limit"):
            self.run_stub(True)
