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
        obs = (gtsam.gnss.CarrierPhase(0.25, satellite, 0.), 10., 0.1)
        phase = gtsam.CarrierPhaseFactor(0, 1)
        ecef = gtsam.CarrierPhaseFactorArm(0, 1, gtsam.gnss.LeverArm(origin))
        local = gtsam.CarrierPhaseFactorArm(
            0, 1, gtsam.gnss.LeverArm(origin, pose))
        for factor in (phase, ecef, local):
            factor.add(2, *obs)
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
        code.add(
            3,
            gtsam.gnss.AtmosphericPseudorange(gtsam.gnss.Pseudorange(sat), 2., 1.),
            10.,
            1.)
        phase = gtsam.UndifferencedCarrierPhaseFactorArm(0, 1, 2, code.arm())
        phase.add(
            3, 4,
            gtsam.gnss.AtmosphericCarrierPhase(
                gtsam.gnss.CarrierPhase(0.25, sat), 2., 1.),
            10., 1.)
        corrected = gtsam.DifferentialPseudorangeFactorArm(0, 1, arm)
        corrected.add(2, gtsam.gnss.Pseudorange(sat), 10., 1.)
        dd = gtsam.DoubleDifferenceCarrierPhaseFactorArm(0, arm)
        dd.add(
            1, gtsam.gnss.DifferencedCarrierPhase(0.25, origin, sat, sat),
            0., 0.)
        dd.add(
            2, gtsam.gnss.DifferencedCarrierPhase(0.25, origin, target, target),
            0., 1.)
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

    def test_named_constructors(self):
        """Named constructors supply the wavelength of their signal."""
        origin, satellite = np.zeros(3), np.array([0., 0., 10.])
        values = gtsam.Values()
        for key, value in enumerate([origin, 0., 1.]):
            values.insert(key, value)
        for name, channel, frequency in [
                ("GpsL1", (), 1575.42e6), ("GpsL2", (), 1227.60e6),
                ("GpsL5", (), 1176.45e6), ("GalileoE1", (), 1575.42e6),
                ("GalileoE5a", (), 1176.45e6), ("GalileoE5b", (), 1207.14e6),
                ("GalileoE5", (), 1191.795e6), ("GalileoE6", (), 1278.75e6),
                ("BeidouB1I", (), 1561.098e6), ("BeidouB1C", (), 1575.42e6),
                ("BeidouB2a", (), 1176.45e6), ("BeidouB2b", (), 1207.14e6),
                ("BeidouB3I", (), 1268.52e6), ("QzssL1", (), 1575.42e6),
                ("QzssL2", (), 1227.60e6), ("QzssL5", (), 1176.45e6),
                ("GlonassG1", (-7,), 1598.0625e6),
                ("GlonassG2", (6,), 1248.625e6)]:
            with self.subTest(signal=name):
                phase = getattr(gtsam.gnss.CarrierPhase, "With" + name)
                difference = getattr(
                    gtsam.gnss.DifferencedCarrierPhase, "With" + name)
                for model in (phase(*channel, satellite), difference(
                        *channel, origin, satellite, satellite)):
                    self.assertAlmostEqual(
                        model.wavelength, 299792458. / frequency, places=12)
                # One cycle and no clock bias leave one wavelength.
                factor = gtsam.CarrierPhaseFactor(0, 1)
                factor.add(2, phase(*channel, satellite), 10.)
                np.testing.assert_allclose(
                    factor.unwhitenedError(values), [299792458. / frequency])
        with self.assertRaises(ValueError):
            gtsam.gnss.CarrierPhase.WithGlonassG1(7, satellite)


if __name__ == "__main__":
    unittest.main()
