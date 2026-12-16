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
        arm = gtsam.CarrierPhaseFactorArm(*args, origin, 0., 0.25, noise)
        local = gtsam.CarrierPhaseFactorArm(*args, origin, pose, 0., 0.25, noise)
        for factor, state in [(phase, origin), (arm, pose), (local, pose)]:
            np.testing.assert_allclose(factor.evaluateError(state, 0., 3.), [0.75])


if __name__ == "__main__":
    unittest.main()
