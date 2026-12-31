"""Tests for the generated cumulative spline trajectory wrappers."""

import unittest

import gtsam
import numpy as np


class TestCumulativeSplineTrajectory(unittest.TestCase):
    """Exercise value sampling through the production C++ implementation."""

    def test_cardinal_basis_weights(self):
        """The wrapped cardinal basis exposes the production cubic weights."""
        weights = gtsam.CardinalSplineBasis.CalculateWeights(4, 3.5)
        np.testing.assert_allclose(
            weights, [1.0 / 48.0, 23.0 / 48.0, 23.0 / 48.0, 1.0 / 48.0]
        )
        self.assertAlmostEqual(np.sum(weights), 1.0)

    def test_pose2_value_and_derivative(self):
        """The Pose2 wrapper samples constant controls and tangent rates."""
        trajectory = gtsam.CumulativeSplineTrajectoryPose2()
        for y in (0.0, 0.0, 2.0, 2.0):
            trajectory.addControlPoint(gtsam.Pose2(0.0, y, 0.0))

        actual = trajectory.sampleTrajectory(3.5)
        expected = gtsam.Pose2(0.0, 1.0, 0.0)
        self.assertTrue(actual.equals(expected, 1e-9))

        tangent_rate = trajectory.sampleTrajectoryDerivative(3.5)
        np.testing.assert_allclose(tangent_rate, [0.0, 1.5, 0.0], atol=1e-9)

    def test_pose2_turn_in_place(self):
        """Drive 1 m, turn left 90 degrees in place, drive 1 m: end at (1, 1)."""
        trajectory = gtsam.CumulativeSplineTrajectoryPose2()
        for x, y, theta in ((0, 0, 0), (1, 0, 0), (1, 0, np.pi / 2), (1, 1, np.pi / 2)):
            trajectory.addControlPoint(gtsam.Pose2(x, y, theta))

        # Every increment is complete at time 6, so a sample window that skips
        # the first control points must not change the result.
        expected = gtsam.Pose2(1, 1, np.pi / 2)
        full = trajectory.sampleTrajectory(6.0)
        windowed = trajectory.sampleTrajectory(6.0, 5.0, 6.0)
        self.assertTrue(full.equals(expected, 1e-9), f"full: {full}")
        self.assertTrue(windowed.equals(expected, 1e-9), f"windowed: {windowed}")

    def test_wrapper_configuration(self):
        """The generated wrapper exposes density and front padding."""
        trajectory = gtsam.CumulativeSplineTrajectoryPose3(10.0, True)
        self.assertEqual(trajectory.density(), 10.0)
        self.assertTrue(trajectory.padFront())


if __name__ == "__main__":
    unittest.main()
