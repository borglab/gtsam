"""Tests for simultaneous factor input substitution."""

import unittest

import numpy as np

import gtsam
from gtsam import expressions as e


class TestExpressionInputs(unittest.TestCase):
    def test_two_inputs(self):
        noise = gtsam.noiseModel.Unit.Create(3)
        original = gtsam.BetweenFactorPoint3(1, 2, np.zeros(3), noise)
        self.assertIs(e.bind(original, {}), original)
        factor = e.bind(original, {
            1: e.Vector3.constant(np.ones(3)),
            2: e.add(e.Vector3(3), e.Vector3(4)),
        })
        values = gtsam.Values()
        values.insert(3, 2 * np.ones(3))
        values.insert(4, 3 * np.ones(3))
        self.assertEqual(list(factor.keys()), [3, 4])
        self.assertAlmostEqual(factor.error(values), 24.0)
        A, _ = factor.linearize(values).jacobian()
        np.testing.assert_allclose(A, np.hstack([np.eye(3), np.eye(3)]))

    def test_rotation_only(self):
        noise = gtsam.noiseModel.Unit.Create(6)
        original = gtsam.PriorFactorPose3(1, gtsam.Pose3(), noise)
        mount = e.pose(e.Rot3(2), e.Vector3.constant(np.zeros(3)))
        factor = e.bind(original, {1: e.compose(e.Pose3(1), mount)})
        values = gtsam.Values()
        values.insert(1, gtsam.Pose3())
        values.insert(2, gtsam.Rot3.Rz(0.1))
        self.assertAlmostEqual(factor.error(values), 0.005)
        self.assertEqual(factor.linearize(values).jacobian()[0].shape, (6, 9))


if __name__ == "__main__":
    unittest.main()
