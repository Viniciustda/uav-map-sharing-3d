"""test_evaluation.py: check the deterministic evaluation schedule.

Author: Vinicius Trindade
Date:   Nov 20, 2026
"""

import argparse
from copy import deepcopy
from importlib.util import module_from_spec, spec_from_file_location
import json
from math import sin
from pathlib import Path
import unittest
from unittest.mock import patch


SCRIPT = Path(__file__).resolve().parents[1] / "scripts" / "run_evaluation.py"
SPECIFICATION = spec_from_file_location("run_evaluation", SCRIPT)
EVALUATION = module_from_spec(SPECIFICATION)
SPECIFICATION.loader.exec_module(EVALUATION)


class EvaluationTests(unittest.TestCase):
    """Check the planned conditions without launching the simulator.

    @author Vinicius Trindade
    @date Nov 20, 2026
    @brief Verify the geometry and manifest fields used by the metric scripts.
    """

    def test_six_conditions_include_each_strategy_once(self) -> None:
        """Cover the planned scene, error, width and offset variations.

        @author Vinicius Trindade
        @date Nov 20, 2026
        @brief Keep the twenty-four trial schedule complete and unique.
        @param self - test case
        """
        cases = EVALUATION.planned_cases()
        self.assertEqual(len(cases), 24)
        self.assertEqual(len({case["result"] for case in cases}), 24)
        for name in EVALUATION.CONDITION_NAMES:
            self.assertEqual(
                {case["strategy"] for case in cases if case["condition"] == name},
                set(EVALUATION.STRATEGIES),
            )
        self.assertEqual(
            [case["alignment_scale"] for case in cases
             if case["condition"] == "occluded_zero_error"],
            [0.0] * len(EVALUATION.STRATEGIES),
        )

    def test_alignment_displaces_half_voxel_at_horizon(self) -> None:
        """Derive translation and rotation from the supplied resolution.

        @author Vinicius Trindade
        @date Nov 20, 2026
        @brief Keep the nonzero error geometry tied to one voxel edge.
        @param self - test case
        """
        resolution = 0.1
        arguments = argparse.Namespace(
            voxel_resolution=resolution, drone_count=3,
            maximum_time=35.0, startup_timeout=120.0,
            run_timeout=1200.0, headless=False,
            goal_distance_widths=5.0,
            output_directory=Path("results/evaluation"),
        )
        settings = EVALUATION.requested_settings(arguments)
        horizon = settings["horizon_voxels"] * resolution
        self.assertEqual(settings["translation"], [resolution / 2, 0.0, 0.0])
        self.assertAlmostEqual(
            2 * horizon * sin(settings["yaw"] / 2), resolution / 2,
        )
        self.assertEqual(settings["fixed_margin"], resolution)
        self.assertEqual(settings["sensor_range_widths"], 10.0)

    def test_resume_rejects_incompatible_recorded_parameters(self) -> None:
        """Keep stale results out of a resumed comparison.

        @author Vinicius Trindade
        @date Nov 20, 2026
        @brief Check motion, range, goal and duration against the manifest.
        @param self - test case
        """
        arguments = argparse.Namespace(
            voxel_resolution=0.1, drone_count=1, maximum_time=35.0,
            startup_timeout=120.0, run_timeout=1200.0, headless=False,
            goal_distance_widths=5.0,
            output_directory=Path("results/evaluation"),
        )
        settings = EVALUATION.requested_settings(arguments)
        case = EVALUATION.planned_cases()[0]
        result = {
            "scenario": case["scenario"],
            "strategy": case["strategy"],
            "motion_model": "kinematic",
            "navigation_reference": "lidar_origin",
            "drone_count": 1,
            "voxel_resolution": 0.1,
            "tracking_margin": 0.0,
            "maximum_speed": 0.5,
            "acceleration": 0.13,
            "obstacle_width_widths": 1.0,
            "lateral_start_offset_widths": 0.0,
            "fixed_margin": 0.1,
            "sensor_range_meters": 4.0,
            "simulation_seconds": 20.0,
            "alignment": {
                "translation": [0.05, 0.0, 0.0],
                "yaw": settings["yaw"],
                "translation_bound": 0.05,
                "yaw_bound": settings["yaw_bound"],
            },
            "drones": [{
                "uav_id": 1,
                "initial_position": [0.0, 0.0, 0.6],
                "goal": [2.0, 0.0, 0.6],
            }],
        }
        path = Path("unused-result.json")
        with patch.object(Path, "read_text", return_value=json.dumps(result)):
            self.assertEqual(EVALUATION.read_result(path, case, settings), result)
        invalid_values = (
            ("maximum_speed", 0.4),
            ("acceleration", 0.2),
            ("tracking_margin", 0.1),
            ("sensor_range_meters", 5.0),
            ("simulation_seconds", 40.0),
        )
        for field, value in invalid_values:
            incompatible = deepcopy(result)
            incompatible[field] = value
            with self.subTest(field=field):
                with patch.object(
                    Path, "read_text", return_value=json.dumps(incompatible),
                ):
                    with self.assertRaises(ValueError):
                        EVALUATION.read_result(path, case, settings)
        incompatible = deepcopy(result)
        incompatible["drones"][0]["goal"][0] = 1.6
        with patch.object(
            Path, "read_text", return_value=json.dumps(incompatible),
        ):
            with self.assertRaises(ValueError):
                EVALUATION.read_result(path, case, settings)


if __name__ == "__main__":
    unittest.main()
