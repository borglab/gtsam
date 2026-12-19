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
        obs = gtsam.gnss.ObservationCarrierPhase(
            gtsam.gnss.CarrierPhase(0.25, satellite, 0.), 10., 0.1)
        phase = gtsam.CarrierPhaseFactor(0, 1)
        ecef = gtsam.CarrierPhaseFactorArm(0, 1, gtsam.gnss.LeverArm(origin))
        local = gtsam.CarrierPhaseFactorArm(
            0, 1, gtsam.gnss.LeverArm(origin, pose))
        for factor in (phase, ecef, local):
            factor.add(2, obs)
        self.assertIsNone(ecef.arm().ecef_T_nav)
        self.assertTrue(local.arm().ecef_T_nav.equals(pose, 1e-12))
        for factor, state in [(phase, origin), (ecef, pose), (local, pose)]:
            values = gtsam.Values()
            values.insert(0, state)
            values.insert(1, 0.)
            values.insert(2, 3.)
            np.testing.assert_allclose(factor.unwhitenedError(values), [0.75])

    def test_shared_arm(self):
        """Reuse the same antenna geometry across code, phase and differenced rows."""
        origin = np.zeros(3)
        sat = np.array([0., 0., 10.])
        target = np.array([10., 0., 0.])
        offset = np.array([1., 0., 0.])
        pose = gtsam.Pose3(gtsam.Rot3(), -offset)
        arm = gtsam.gnss.LeverArm(offset, np.array([0., 0., 1.]))
        code = gtsam.UndifferencedPseudorangeFactorArm(0, 1, 2, arm)
        code.add(3, gtsam.gnss.ObservationAtmosphericPseudorange(
            gtsam.gnss.AtmosphericPseudorange(gtsam.gnss.Pseudorange(sat), 2., 1.),
            10., 1.))
        phase = gtsam.UndifferencedCarrierPhaseFactorArm(0, 1, 2, code.arm())
        phase.add(3, 4, gtsam.gnss.ObservationAtmosphericCarrierPhase(
            gtsam.gnss.AtmosphericCarrierPhase(
                gtsam.gnss.CarrierPhase(0.25, sat), 2., 1.), 10., 1.))
        corrected = gtsam.DifferentialPseudorangeFactorArm(0, 1, arm)
        corrected.add(2, gtsam.gnss.ObservationPseudorange(
            gtsam.gnss.Pseudorange(sat), 10., 1.))
        dd = gtsam.DoubleDifferenceCarrierPhaseFactorArm(0, arm)
        dd.add(1, gtsam.gnss.ObservationDifferencedCarrierPhase(
            gtsam.gnss.DifferencedCarrierPhase(0.25, origin, sat, sat), 0., 0.))
        dd.add(2, gtsam.gnss.ObservationDifferencedCarrierPhase(
            gtsam.gnss.DifferencedCarrierPhase(0.25, origin, target, target), 0., 1.))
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
