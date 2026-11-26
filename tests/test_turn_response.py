from unittest import TestCase

from scripts.measure_turn_response import summarize_braking


class TurnResponseTests(TestCase):
    """Check the report for a reversal and a finite observation window."""

    def test_reports_first_reversal_and_peak_advance(self) -> None:
        """Choose the first nonpositive velocity after a positive advance."""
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
        """Preserve the maximum observed advance when braking is incomplete."""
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
        """Include the pose at the fixed-target command in the peak."""
        samples = [
            {"hold_seconds": 0.05, "position": (0.61, 0, 0),
             "x_velocity_mps": -0.2},
        ]
        report = summarize_braking(samples, 0.58, 0.62)
        self.assertEqual(report["maximum_x"], 0.62)
        self.assertEqual(report["maximum_advance_after_hold_meters"], 0)
        self.assertAlmostEqual(report["maximum_overshoot_past_turn_meters"],
                               0.04)
