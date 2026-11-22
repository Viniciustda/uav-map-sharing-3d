"""test_turn_response.py: check turn-braking measurements.

Author: Vinicius Trindade
Date:   Nov 18, 2026
"""

from unittest import TestCase

from scripts.measure_turn_response import summarize_braking


class TurnResponseTests(TestCase):
    """Check the report for a reversal and a finite observation window.

    @author Vinicius Trindade
    @date Nov 18, 2026
    @brief Verify braking measurements independently of the simulator.
    """

    def test_reports_first_reversal_and_peak_advance(self) -> None:
        """Choose the first nonpositive velocity after a positive advance.

        @author Vinicius Trindade
        @date Nov 18, 2026
        @brief Measure overshoot from the fixed target and starting pose.
        @param self - test case
        """
        samples = [
            {"hold_seconds": 0.05, "position": (0.60, 0, 0),
             "x_velocity_mps": 0.2},
            {"hold_seconds": 0.10, "position": (0.62, 0, 0),
             "x_velocity_mps": 0.1},
            {"hold_seconds": 0.15, "position": (0.61, 0, 0),
             "x_velocity_mps": -0.1},
        ]
        report = summarize_braking(samples, 0.58, 0.59)
        self.assertTrue(report["reversed"])
        self.assertEqual(report["reversal_seconds"], 0.15)
        self.assertEqual(report["reversal_x"], 0.61)
        self.assertAlmostEqual(report["maximum_advance_after_hold_meters"],
                               0.03)
        self.assertAlmostEqual(report["maximum_overshoot_past_turn_meters"],
                               0.04)

    def test_reports_no_reversal_before_duration_limit(self) -> None:
        """Preserve the maximum observed advance when braking is incomplete.

        @author Vinicius Trindade
        @date Nov 18, 2026
        @brief Leave reversal time and position empty without a sign change.
        @param self - test case
        """
        samples = [
            {"hold_seconds": 0.05, "position": (0.60, 0, 0),
             "x_velocity_mps": 0.2},
            {"hold_seconds": 0.10, "position": (0.61, 0, 0),
             "x_velocity_mps": 0.1},
        ]
        report = summarize_braking(samples, 0.58, 0.59)
        self.assertFalse(report["reversed"])
        self.assertIsNone(report["reversal_seconds"])
        self.assertIsNone(report["reversal_x"])
        self.assertAlmostEqual(report["maximum_advance_after_hold_meters"],
                               0.02)

    def test_preserves_peak_before_an_immediate_reversal(self) -> None:
        """Include the pose at the fixed-target command in the peak.

        @author Vinicius Trindade
        @date Nov 18, 2026
        @brief Avoid understating overshoot when x reverses on the first step.
        @param self - test case
        """
        samples = [
            {"hold_seconds": 0.05, "position": (0.61, 0, 0),
             "x_velocity_mps": -0.2},
        ]
        report = summarize_braking(samples, 0.58, 0.62)
        self.assertEqual(report["maximum_x"], 0.62)
        self.assertEqual(report["maximum_advance_after_hold_meters"], 0)
        self.assertAlmostEqual(report["maximum_overshoot_past_turn_meters"],
                               0.04)
