"""
GTSAM Copyright 2010-2026, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved

See LICENSE for the license information

Carrier phase binding tests.
"""
import unittest

import numpy as np

import gtsam


class TestCarrierPhaseFactor(unittest.TestCase):
    def test_cycle_ambiguity(self):
        origin = np.zeros(3)
        satellite = np.array([0., 0., 10.])
        pose = gtsam.Pose3()
        noise = gtsam.noiseModel.Isotropic.Sigma(1, 0.1)
        args = (0, 1, 2, 10., satellite)
        phase = gtsam.CarrierPhaseFactor(
            *args, satelliteClockBias=0., wavelength=0.25, model=noise)
        ecef = gtsam.CarrierPhaseFactorArm(
            *args, gtsam.gnss.LeverArm(origin), 0., 0.25, noise)
        local = gtsam.CarrierPhaseFactorArm(
            *args, gtsam.gnss.LeverArm(origin, pose), 0., 0.25, noise)
        self.assertIsNone(ecef.arm().ecef_T_nav)
        self.assertTrue(local.arm().ecef_T_nav.equals(pose, 1e-12))
        for factor, state in [(phase, origin), (ecef, pose), (local, pose)]:
            values = gtsam.Values()
            values.insert(0, state)
            values.insert(1, 0.)
            values.insert(2, 3.)
            np.testing.assert_allclose(factor.unwhitenedError(values), [0.75])

    def test_shared_arm(self):
        """Reuse the same antenna geometry across scalar and differenced rows."""
        origin = np.zeros(3)
        sat = np.array([0., 0., 10.])
        target = np.array([10., 0., 0.])
        offset = np.array([1., 0., 0.])
        pose = gtsam.Pose3(gtsam.Rot3(), -offset)
        noise = gtsam.noiseModel.Unit.Create(1)
        arm = gtsam.gnss.LeverArm(offset, np.array([0., 0., 1.]))
        code = gtsam.UndifferencedPseudorangeFactorArm(
            0, 1, 2, 3, 10., sat, arm, 2., 1., 0., noise)
        phase = gtsam.UndifferencedCarrierPhaseFactorArm(
            0, 1, 2, 3, 4, 10., sat, code.arm(), 2., 1., 0.25, 0., noise)
        corrected = gtsam.DifferentialPseudorangeFactorArm(
            0, 1, 2, 10., sat, arm, 0., noise)
        dd = gtsam.DoubleDifferenceCarrierPhaseFactorArm(
            0, 1, 2, 10., 10., 10., 10., sat, target, sat, target,
            origin, 0.25, arm, noise)
        values = gtsam.Values()
        values.insert(0, pose)
        values.insert(1, 0.)
        values.insert(2, 0.)
        values.insert(3, 0.)
        values.insert(4, 3.)
        np.testing.assert_allclose(code.unwhitenedError(values), [0.])
        np.testing.assert_allclose(phase.unwhitenedError(values), [0.75])
        values.update(2, 1.)
        np.testing.assert_allclose(corrected.unwhitenedError(values), [-1.])
        values.update(1, 3.)
        np.testing.assert_allclose(dd.unwhitenedError(values), [0.5])
        np.testing.assert_array_equal(dd.arm().leverVelocity, [0., 1., 0.])


if __name__ == "__main__":
    unittest.main()
