"""
GTSAM Copyright 2010-2026, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved

See LICENSE for the license information.

Unit tests for the non-holonomic constraint (NHC) factors.
"""

# pylint: disable=invalid-name, no-name-in-module, no-member

import pickle
import unittest

import numpy as np

import gtsam
from gtsam.symbol_shorthand import M, V, X
from gtsam.utils.test_case import GtsamTestCase


class TestNhcFactor(GtsamTestCase):
    """Calls the wrapped NHC factors through Python."""

    def setUp(self):
        self.angular_velocity = np.array([0.01, -0.02, 0.05])
        self.lever_arm = np.array([-1.3, 0.1, 0.2])
        self.model = gtsam.noiseModel.Isotropic.Sigma(2, 0.1)
        self.mount_rotation = gtsam.Rot3.RzRyRx(0.02, -0.01, 0.03)
        self.pose = gtsam.Pose3(gtsam.Rot3.RzRyRx(0.1, -0.2, 0.3),
                                gtsam.Point3(1, 2, 3))

    def test_nhc_factor_accessors_and_error(self):
        """Accessors round-trip; the error is lateral and vertical velocity."""
        factor = gtsam.NhcFactor(X(0), V(0), self.angular_velocity,
                                 self.lever_arm, self.model,
                                 self.mount_rotation)
        np.testing.assert_allclose(factor.angularVelocity(),
                                   self.angular_velocity)
        np.testing.assert_allclose(factor.leverArm(), self.lever_arm)
        self.gtsamAssertEquals(factor.mountRotation(), self.mount_rotation)

        aligned = gtsam.NhcFactor(X(0), V(0), np.zeros(3), np.zeros(3),
                                  self.model)
        velocity = self.pose.rotation().rotate(np.array([5.0, 0.2, -0.3]))
        np.testing.assert_allclose(aligned.evaluateError(self.pose, velocity),
                                   [0.2, -0.3], atol=1e-9)

    def test_keyed_frame_matches_fixed_factor(self):
        """A keyed Pose3 and the same fixed frame have identical residuals."""
        velocity = np.array([2.0, 0.3, -0.1])
        frame = gtsam.Pose3(self.mount_rotation, self.lever_arm)
        fixed = gtsam.NhcFactor(X(0), V(0), self.angular_velocity,
                                frame, self.model)
        estimated = gtsam.NhcFactor(X(0), V(0), self.angular_velocity,
                                    M(0), self.model)
        self.gtsamAssertEquals(fixed.body_P_vehicle(), frame)
        self.assertEqual(list(estimated.keys()), [X(0), V(0), M(0)])
        values = gtsam.Values()
        values.insert(X(0), self.pose)
        values.insert(V(0), velocity)
        values.insert(M(0), frame)
        expected = fixed.evaluateError(self.pose, velocity)
        np.testing.assert_allclose(estimated.unwhitenedError(values),
                                   expected, atol=1e-12)
        np.testing.assert_allclose(estimated.evaluateError(self.pose, velocity, frame),
                                   expected, atol=1e-12)
        with self.assertRaises(RuntimeError):
            estimated.body_P_vehicle()

    @unittest.skipUnless(hasattr(gtsam.Pose3, "serialize"),
                         "Serialization not enabled")
    def test_serialization(self):
        """Fixed and keyed variants round-trip through serialize() and pickle."""
        reference = gtsam.Pose3(self.mount_rotation, self.lever_arm)
        factors = [
            gtsam.NhcFactor(X(0), V(0), self.angular_velocity, reference, self.model),
            gtsam.NhcFactor(X(0), V(0), self.angular_velocity, M(0), self.model),
        ]
        for factor in factors:
            self.assertIsInstance(factor.serialize(), str)
            self.gtsamAssertEquals(pickle.loads(pickle.dumps(factor)), factor)


if __name__ == "__main__":
    unittest.main()
