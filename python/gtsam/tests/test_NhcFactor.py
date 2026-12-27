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
from gtsam.symbol_shorthand import L, M, V, X
from gtsam.utils.test_case import GtsamTestCase


class TestNhcFactor(GtsamTestCase):
    """Calls the wrapped NHC factors through Python."""

    def setUp(self):
        self.angular_velocity = np.array([0.01, -0.02, 0.05])
        self.lever_arm = np.array([-1.3, 0.1, 0.2])
        self.model = gtsam.noiseModel.Isotropic.Sigma(2, 0.1)
        self.mount_rotation = gtsam.Rot3.RzRyRx(0.02, -0.01, 0.03)
        self.mount_angles = np.array([-0.01, 0.03])  # [pitch, yaw]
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

    def test_calib_matches_fixed_factor(self):
        """Keyed and fixed factors agree at the same [pitch, yaw] mount."""
        velocity = np.array([2.0, 0.3, -0.1])
        base_mount = gtsam.Rot3.Rx(np.pi / 2.0)
        mount_rot = gtsam.NhcFactor.MountRotation(self.mount_angles, base_mount)
        self.gtsamAssertEquals(
            mount_rot,
            base_mount.compose(
                gtsam.Rot3.Ypr(self.mount_angles[1], self.mount_angles[0], 0.0)))
        fixed = gtsam.NhcFactor(X(0), V(0), self.angular_velocity,
                                self.lever_arm, self.model, mount_rot)
        calib = gtsam.NhcFactor(X(0), V(0), self.angular_velocity,
                                self.lever_arm, M(0), base_mount, self.model)
        self.gtsamAssertEquals(calib.mountRotation(), base_mount)
        values = gtsam.Values()
        values.insert(X(0), self.pose)
        values.insert(V(0), velocity)
        values.insert(M(0), self.mount_angles)
        np.testing.assert_allclose(fixed.evaluateError(self.pose, velocity),
                                   calib.unwhitenedError(values), atol=1e-12)
        legacy = gtsam.NhcFactorCalib(X(0), V(0), M(0), self.angular_velocity,
                                      self.lever_arm, self.model, base_mount)
        np.testing.assert_allclose(
            legacy.evaluateError(self.pose, velocity, self.mount_angles),
            calib.unwhitenedError(values), atol=1e-12)
        self.assertAlmostEqual(legacy.error(values), calib.error(values))
        values.insert(L(0), self.lever_arm)
        joint = gtsam.NhcFactor(X(0), V(0), self.angular_velocity,
                                L(0), M(0), base_mount, self.model)
        self.assertAlmostEqual(fixed.error(values), joint.error(values))

    def test_calib_forward_backward_ambiguity(self):
        """Flipping [-pitch, yaw + pi] negates the forward axis and keeps error."""
        mount_angles = np.array([-0.05, 0.08])
        flipped_angles = np.array([-mount_angles[0], mount_angles[1] + np.pi])
        mount_rotation = gtsam.NhcFactor.MountRotation(mount_angles)
        flipped_rotation = gtsam.NhcFactor.MountRotation(flipped_angles)
        np.testing.assert_allclose(
            flipped_rotation.rotate(np.array([1.0, 0.0, 0.0])),
            -mount_rotation.rotate(np.array([1.0, 0.0, 0.0])), atol=1e-12)

        calib = gtsam.NhcFactor(X(0), V(0), self.angular_velocity,
                                self.lever_arm, M(0), self.model)
        velocity = np.array([2.0, 0.3, -0.1])
        values = gtsam.Values()
        values.insert(X(0), self.pose)
        values.insert(V(0), velocity)
        values.insert(M(0), mount_angles)
        flipped_values = gtsam.Values(values)
        flipped_values.update(M(0), flipped_angles)
        self.assertAlmostEqual(calib.error(values), calib.error(flipped_values))

    @unittest.skipUnless(hasattr(gtsam.Pose3, "serialize"),
                         "Serialization not enabled")
    def test_serialization(self):
        """Fixed and keyed variants round-trip through serialize() and pickle."""
        factors = [
            gtsam.NhcFactor(X(0), V(0), self.angular_velocity, self.lever_arm,
                            self.model, self.mount_rotation),
            gtsam.NhcFactor(X(0), V(0), self.angular_velocity,
                            self.lever_arm, M(0), self.model),
            gtsam.NhcFactorCalib(X(0), V(0), M(0), self.angular_velocity,
                                 self.lever_arm, self.model),
        ]
        for factor in factors:
            self.assertIsInstance(factor.serialize(), str)
            self.gtsamAssertEquals(pickle.loads(pickle.dumps(factor)), factor)


if __name__ == "__main__":
    unittest.main()
