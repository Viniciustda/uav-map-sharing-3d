"""test_flight_control.py: verify frame conversion and kinematic setup.

Author: Vinicius Trindade
Date:   Nov 20, 2026
"""

from pathlib import Path
import sys
from unittest import TestCase
from unittest.mock import Mock, call, patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))

import create_swarm_scene
from uav_map_sharing.flight_control import (
    command_reference, configure_kinematic_model,
)


class FlightControlTests(TestCase):
    """Check body and target commands in both motion modes.

    @author Vinicius Trindade
    @date Nov 20, 2026
    @brief Verify fixed reference transforms and scene setup order.
    """

    def test_kinematic_command_moves_body_and_target_by_offset(self) -> None:
        """Move the sensor reference while preserving the mounted offset.

        @author Vinicius Trindade
        @date Nov 20, 2026
        @brief Send the same translated body point to target and drone.
        @param self - test case
        """
        sim = Mock(handle_world=-1)

        command_reference(
            sim, drone=1, target=2, reference=(1.0, 2.0, 0.625),
            offset=(0.0, 0.0, 0.25), kinematic=True,
        )

        self.assertEqual(sim.setObjectPosition.call_args_list, [
            call(2, (1.0, 2.0, 0.375), -1),
            call(1, (1.0, 2.0, 0.375), -1),
        ])

    def test_dynamic_command_moves_only_the_target(self) -> None:
        """Leave the stock dynamics in charge of the body response.

        @author Vinicius Trindade
        @date Nov 20, 2026
        @brief Apply the zero-offset body reference only to the target.
        @param self - test case
        """
        sim = Mock(handle_world=-1)

        command_reference(
            sim, drone=1, target=2, reference=(1.0, 2.0, 0.5),
            offset=(0.0, 0.0, 0.0), kinematic=False,
        )

        sim.setObjectPosition.assert_called_once_with(
            2, (1.0, 2.0, 0.5), -1,
        )

    def test_kinematic_setup_disables_original_scripts(self) -> None:
        """Disable only scripts present in the drone tree at setup time.

        @author Vinicius Trindade
        @date Nov 20, 2026
        @brief Preserve the future LiDAR model's acquisition scripts.
        @param self - test case
        """
        sim = Mock()
        sim.sceneobject_script = 3
        sim.modelproperty_not_dynamic = 8
        sim.getObjectsInTree.return_value = [11, 12]
        sim.getModelProperty.return_value = 2

        configure_kinematic_model(sim, drone=1)

        sim.getObjectsInTree.assert_called_once_with(1, 3)
        self.assertEqual(sim.setBoolProperty.call_args_list, [
            call(11, "scriptDisabled", True),
            call(12, "scriptDisabled", True),
        ])
        sim.setModelProperty.assert_called_once_with(1, 10)

    def test_scene_disables_drone_before_attaching_lidar(self) -> None:
        """Set up the drone before its new sensor enters the model tree.

        @author Vinicius Trindade
        @date Nov 20, 2026
        @brief Check the ordering that keeps range scripts enabled.
        @param self - test case
        """
        sim = Mock()
        sim.simulation_stopped = 0
        sim.getSimulationState.return_value = 0
        sim.handle_scene = -1
        sim.sceneobject_script = 3
        sim.modelproperty_not_dynamic = 8
        sim.objfloatparam_modelbbox_min_x = 1
        sim.objfloatparam_modelbbox_max_x = 2
        sim.getObjectsInTree.side_effect = lambda root, kind=None: (
            [] if root == -1 else [21]
        )
        sim.getModelProperty.return_value = 2
        sim.getObjectFloatParam.side_effect = lambda handle, parameter: (
            0.0 if parameter == 1 else 0.4
        )
        sim.loadModel.side_effect = [10, 20]
        sim.getObject.return_value = 30
        sim.saveScene.return_value = b"scene"
        client = Mock()
        client.require.return_value = sim

        with (
            patch.object(create_swarm_scene, "RemoteAPIClient",
                         return_value=client),
            patch.object(create_swarm_scene, "configure_range_sensor"),
            patch.object(create_swarm_scene, "configure_sensor_frequency"),
            patch.object(Path, "mkdir"),
            patch.object(Path, "write_bytes"),
        ):
            create_swarm_scene.create_scene(
                Path("/sim"), Path("/unused/scene.ttt"), 1,
                scenario="open", motion_model="kinematic",
            )

        calls = sim.mock_calls
        disable_index = calls.index(
            call.setBoolProperty(21, "scriptDisabled", True)
        )
        lidar_load_index = next(
            index for index, entry in enumerate(calls)
            if entry[0] == "loadModel" and "velodyne" in entry.args[0]
        )
        self.assertLess(disable_index, lidar_load_index)
