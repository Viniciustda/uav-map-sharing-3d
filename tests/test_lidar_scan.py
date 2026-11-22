"""test_lidar_scan.py: verify range packets and voxel evidence.

Author: Vinicius Trindade
Date:   Nov 20, 2026
"""

from math import ceil, pi
from struct import pack, unpack
from unittest import TestCase
from unittest.mock import Mock

from uav_map_sharing.lidar_scan import (
    RangeScanReader, configure_range_sensor, configure_sensor_frequency, decode_rays,
)
from uav_map_sharing.voxel_map import CellState, VoxelMap


IDENTITY = [1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0]


class LidarScanTests(TestCase):
    """Check ray classification and acquisition-frame integration.

    @author Vinicius Trindade
    @date Nov 20, 2026
    @brief Exercise range packets without a simulator process.
    """

    def test_rotation_controller_receives_requested_frequency(self) -> None:
        """Apply the selected rate only to the rotation controller.

        @author Vinicius Trindade
        @date Nov 21, 2026
        @brief Preserve sensor callbacks while setting rotation frequency.
        @param self - test case
        """
        sim = Mock()
        sim.getSimulationTimeStep.return_value = 0.05
        sim.getObjectsInTree.return_value = [10, 11]
        sim.getScriptStringParam.side_effect = [
            "function init()\n frequency=5 -- 5 Hz\n"
            " h=simVision.createVelodyneVPL16(handles,frequency)\nend",
            "simVision.velodyneDataFromWorkImg()",
        ]
        configure_sensor_frequency(sim, 1, 10.0)
        sim.setScriptStringParam.assert_called_once()
        self.assertEqual(sim.setScriptStringParam.call_args.args[0], 10)
        self.assertIn("frequency=10 ", sim.setScriptStringParam.call_args.args[2])

    def test_rotation_rate_cannot_exceed_simulation_sampling(self) -> None:
        """Reject a rate that skips a complete scan within one step.

        @author Vinicius Trindade
        @date Nov 21, 2026
        @brief Validate the simulator sampling bound before editing scripts.
        @param self - test case
        """
        sim = Mock()
        sim.getSimulationTimeStep.return_value = 0.05
        with self.assertRaises(ValueError):
            configure_sensor_frequency(sim, 1, 21.0)
        sim.setScriptStringParam.assert_not_called()

    def test_float32_far_clip_is_a_miss(self) -> None:
        """Keep a finite hit distinct from a rounded far-clip sample.

        @author Vinicius Trindade
        @date Nov 20, 2026
        @brief Classify the CoppeliaSim float32 range boundary as free space.
        @param self - test case
        """
        maximum_range = 1.1
        far_clip = unpack("f", pack("f", maximum_range))[0]
        packet = [2, 1, 0.5, 0, 0, 0.5, far_clip, 0, 0, far_clip]

        hits, misses = decode_rays(packet, IDENTITY, maximum_range)

        self.assertEqual(hits, [(0.5, 0, 0)])
        self.assertEqual(misses, [(maximum_range, 0, 0)])

    def test_hit_beyond_mapping_horizon_becomes_a_truncated_miss(self) -> None:
        """Avoid recording a distant obstacle outside the mapped radius.

        @author Vinicius Trindade
        @date Nov 20, 2026
        @brief Clip a finite return at the selected mapping horizon.
        @param self - test case
        """
        packet = [1, 1, 8, 0, 0, 8]

        hits, misses = decode_rays(
            packet, IDENTITY, maximum_range=100, mapping_range=3,
        )

        self.assertEqual(hits, [])
        self.assertEqual(misses, [(3, 0, 0)])

    def test_sensor_miss_is_truncated_along_its_beam(self) -> None:
        """Limit free-space evidence to the configured mapping radius.

        @author Vinicius Trindade
        @date Nov 20, 2026
        @brief Scale a diagonal range-limit ray to the shorter horizon.
        @param self - test case
        """
        packet = [1, 1, 60, 80, 0, 100]

        hits, misses = decode_rays(
            packet, IDENTITY, maximum_range=100, mapping_range=5,
        )

        self.assertEqual(hits, [])
        self.assertEqual(misses, [(3, 4, 0)])

    def test_reader_uses_acquisition_pose_and_deduplicates_each_sensor(self) -> None:
        """Use the saved quadrant transform even after the sensor moves.

        @author Vinicius Trindade
        @date Nov 20, 2026
        @brief Keep one packet per sensor and acquisition timestamp.
        @param self - test case
        """
        sim = Mock()
        sim.sceneobject_visionsensor = 1
        sim.visionfloatparam_far_clipping = 2
        sim.getObjectsInTree.return_value = [11, 12]
        sim.getObjectFloatParam.return_value = 2.0
        matrix = [1, 0, 0, 5, 0, 1, 0, 6, 0, 0, 1, 7]
        packet = [1, 1, 1, 0, 0, 1]
        sim.readVisionSensor.side_effect = lambda sensor: [
            1, [], packet, [3.0, *matrix],
        ]
        reader = RangeScanReader(sim, 10)

        first = reader.read(sim)
        second = reader.read(sim)

        self.assertEqual(len(first), 2)
        self.assertEqual(first[0], ((5, 6, 7), [(6, 6, 7)], []))
        self.assertEqual(first[1], first[0])
        self.assertEqual(second, [])
        sim.getObjectMatrix.assert_not_called()

        sim.readVisionSensor.side_effect = lambda sensor: [
            1, [], packet, [4.0 if sensor == 11 else 3.0, *matrix],
        ]
        self.assertEqual(len(reader.read(sim)), 1)

    def test_reader_skips_uninitialized_sensor_result(self) -> None:
        """Wait for a valid vision packet before decoding rays.

        @author Vinicius Trindade
        @date Nov 20, 2026
        @brief Accept an integer status before the first acquisition.
        @param self - test case
        """
        sim = Mock()
        sim.sceneobject_visionsensor = 1
        sim.visionfloatparam_far_clipping = 2
        sim.getObjectsInTree.return_value = [11]
        sim.getObjectFloatParam.return_value = 2.0
        sim.readVisionSensor.side_effect = [
            -1,
            [1, [], [1, 1, 1, 0, 0, 1], [0.05, *IDENTITY]],
        ]
        reader = RangeScanReader(sim, 10)

        self.assertEqual(reader.read(sim), [])
        self.assertEqual(
            reader.read(sim),
            [((0, 0, 0), [(1, 0, 0)], [])],
        )

    def test_reader_applies_mapping_horizon_after_sensor_range_reset(self) -> None:
        """Keep the requested map radius when the model reports its old range.

        @author Vinicius Trindade
        @date Nov 20, 2026
        @brief Forward the separate mapping horizon to packet decoding.
        @param self - test case
        """
        sim = Mock()
        sim.sceneobject_visionsensor = 1
        sim.visionfloatparam_far_clipping = 2
        sim.getObjectsInTree.return_value = [11]
        sim.getObjectFloatParam.return_value = 100.0
        sim.readVisionSensor.return_value = [
            1, [], [1, 1, 8, 0, 0, 8], [0.05, *IDENTITY],
        ]
        reader = RangeScanReader(sim, 10, mapping_range=3.0)

        self.assertEqual(reader.read(sim), [((0, 0, 0), [], [(3.0, 0, 0)])])

    def test_miss_endpoint_is_free_and_hit_remains_occupied(self) -> None:
        """Keep a hit occupied when a longer miss crosses its voxel.

        @author Vinicius Trindade
        @date Nov 20, 2026
        @brief Preserve occupied evidence while marking a miss endpoint free.
        @param self - test case
        """
        voxel_map = VoxelMap(1.0)
        voxel_map.integrate_scan(
            (0.5, 0.5, 0.5), [(2.5, 0.5, 0.5)], [(3.5, 0.5, 0.5)],
        )

        self.assertEqual(voxel_map.state((1, 0, 0)), CellState.FREE)
        self.assertEqual(voxel_map.state((2, 0, 0)), CellState.OCCUPIED)
        self.assertEqual(voxel_map.state((3, 0, 0)), CellState.FREE)

    def test_configuration_preserves_channels_and_stores_acquisition(self) -> None:
        """Configure only the sensor model's range and packet script.

        @author Vinicius Trindade
        @date Nov 20, 2026
        @brief Set ray density from voxel spacing and include the scan pose.
        @param self - test case
        """
        sim = Mock()
        sim.sceneobject_visionsensor = 1
        sim.sceneobject_script = 2
        sim.visionfloatparam_far_clipping = 3
        sim.scriptstringparam_text = 4
        sim.getObjectsInTree.side_effect = lambda root, kind: (
            [11] if (root, kind) == (10, 1) else [12]
        )
        sim.getScriptStringParam.return_value = (
            "local x=velodyneDataFromWorkImg({1000,16})\nreturn retVal"
        )

        configure_range_sensor(sim, 10, resolution=0.25, maximum_range=2.0)

        sim.setObjectFloatParam.assert_called_once_with(11, 3, 2.0)
        source = sim.setScriptStringParam.call_args.args[2]
        self.assertIn(f"{{{ceil((pi / 2) * 2.0 / 0.25) + 1},16}}", source)
        self.assertIn("sim.getObjectMatrix(inData.handle,sim.handle_world)", source)
        self.assertIn("retVal.packedPackets", source)
