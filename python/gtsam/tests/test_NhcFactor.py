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
from gtsam import Pose3Calibration as Calib
from gtsam.symbol_shorthand import M, V, X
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
        frame = Calib(
            M(0), gtsam.Pose3(base_mount, self.lever_arm), [Calib.Pitch, Calib.Yaw])
        calib = gtsam.NhcFactor(X(0), V(0), self.angular_velocity, frame, self.model)
        self.gtsamAssertEquals(calib.mountRotation(), base_mount)
        values = gtsam.Values()
        values.insert(X(0), self.pose)
        values.insert(V(0), velocity)
        values.insert(M(0), self.mount_angles)
        np.testing.assert_allclose(fixed.evaluateError(self.pose, velocity),
                                   calib.unwhitenedError(values), atol=1e-12)

    def test_pitch_and_x(self):
        """Corrections follow the specified axis order."""
        reference = gtsam.Pose3(self.mount_rotation, self.lever_arm)
        frame = Calib(M(0), reference, [Calib.Pitch, Calib.Tx])
        values = gtsam.Values()
        values.insert(M(0), np.array([0.1, -0.2]))
        self.assertEqual(frame.dim(), 2)
        expected = gtsam.Pose3(self.mount_rotation.compose(gtsam.Rot3.Ry(0.1)),
                               self.lever_arm + np.array([-0.2, 0, 0]))
        self.gtsamAssertEquals(frame.resolve(values), expected)

    def test_shared_translation(self):
        """Reuse one angle/offset configuration for two distinct epochs."""
        reference = gtsam.Pose3(self.mount_rotation, self.lever_arm)
        calib = Calib(reference)
        calib.add([Calib.Pitch, Calib.Yaw])
        calib.add([Calib.Tx])
        values = gtsam.Values()
        values.insert(M(2), 0.25)
        for i in range(2):
            angles = (i + 1) * self.mount_angles
            values.insert(M(i), angles)
            keys = [M(i), M(2)]
            frame = calib.resolve(values, keys)
            np.testing.assert_allclose(frame.translation(),
                                       self.lever_arm + [0.25, 0, 0])
            rotation = gtsam.NhcFactor.MountRotation(angles, self.mount_rotation)
            self.gtsamAssertEquals(frame.rotation(), rotation)
            factor = gtsam.NhcFactor(X(i), V(i), keys, self.angular_velocity,
                                     calib, self.model)
            self.assertEqual(list(factor.keys()), [X(i), V(i)] + keys)

    def test_calib_forward_backward_ambiguity(self):
        """Flipping [-pitch, yaw + pi] negates the forward axis and keeps error."""
        mount_angles = np.array([-0.05, 0.08])
        flipped_angles = np.array([-mount_angles[0], mount_angles[1] + np.pi])
        mount_rotation = gtsam.NhcFactor.MountRotation(mount_angles)
        flipped_rotation = gtsam.NhcFactor.MountRotation(flipped_angles)
        np.testing.assert_allclose(
            flipped_rotation.rotate(np.array([1.0, 0.0, 0.0])),
            -mount_rotation.rotate(np.array([1.0, 0.0, 0.0])), atol=1e-12)

        frame = Calib(
            M(0), gtsam.Pose3(gtsam.Rot3(), self.lever_arm), [Calib.Pitch, Calib.Yaw])
        calib = gtsam.NhcFactor(X(0), V(0), self.angular_velocity, frame, self.model)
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
        reference = gtsam.Pose3(self.mount_rotation, self.lever_arm)
        frame = Calib(M(0), reference, [Calib.Pitch, Calib.Tx])
        factors = [
            gtsam.NhcFactor(X(0), V(0), self.angular_velocity, reference, self.model),
            gtsam.NhcFactor(X(0), V(0), self.angular_velocity, frame, self.model),
        ]
        for factor in factors:
            self.assertIsInstance(factor.serialize(), str)
            self.gtsamAssertEquals(pickle.loads(pickle.dumps(factor)), factor)


if __name__ == "__main__":
    unittest.main()
