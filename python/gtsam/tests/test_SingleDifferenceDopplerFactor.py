"""
GTSAM Copyright 2010-2026, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved

See LICENSE for the license information.

Unit tests for the single-difference Doppler factors.
"""

# pylint: disable=invalid-name, no-name-in-module, no-member

import unittest

import numpy as np

import gtsam
from gtsam.utils.test_case import GtsamTestCase

SAT_POS_TARGET = np.array([15524471.18, -6304441.44, 20851474.88])
SAT_POS_REF = np.array([-5824269.46, -22935011.27, -12195522.22])
SAT_VEL_TARGET = np.array([-1200.0, 2400.0, 800.0])
SAT_VEL_REF = np.array([-1300.0, 2500.0, 900.0])
RECEIVER_POS = np.array([-3961900.0, 3349000.0, 3698215.0])
LAMBDA = 0.190293672798365
SIGMA = 0.05


class TestSingleDifferenceDopplerFactor(GtsamTestCase):
    """Calls the wrapped single-difference Doppler factors through Python."""

    def _factor(self):
        return gtsam.SingleDifferenceDopplerFactor(
            0, -1500.0, -1400.0, LAMBDA, LAMBDA, SAT_POS_TARGET,
            SAT_VEL_TARGET, SAT_POS_REF, SAT_VEL_REF, RECEIVER_POS, 1.2e-9,
            0.8e-9, gtsam.noiseModel.Isotropic.Sigma(1, SIGMA))

    def test_error_at_rest(self):
        """With zero velocity the error is the offset alone."""
        factor = self._factor()
        values = gtsam.Values()
        values.insert(0, np.zeros(3))
        expected = 0.5 * (factor.offset() / SIGMA) ** 2
        self.assertAlmostEqual(factor.error(values), expected, places=6)

    def test_arm_reduces_without_rotation(self):
        """An identity pose and zero angular rate match the plain factor."""
        plain = self._factor()
        arm = gtsam.SingleDifferenceDopplerFactorArm(
            1, 0, -1500.0, -1400.0, LAMBDA, LAMBDA, SAT_POS_TARGET,
            SAT_VEL_TARGET, SAT_POS_REF, SAT_VEL_REF, RECEIVER_POS,
            np.array([0.5, 0.1, -0.3]), np.zeros(3), 1.2e-9, 0.8e-9,
            gtsam.noiseModel.Isotropic.Sigma(1, SIGMA))

        plain_values = gtsam.Values()
        plain_values.insert(0, np.zeros(3))
        arm_values = gtsam.Values()
        arm_values.insert(1, gtsam.Pose3())
        arm_values.insert(0, np.zeros(3))
        self.assertAlmostEqual(plain.error(plain_values), arm.error(arm_values),
                               places=9)

    def test_arm_nav_constructs(self):
        """The ecef_T_nav constructor and error are usable from Python."""
        ecef_t_nav = gtsam.Pose3(gtsam.Rot3.Ypr(0.3, -0.2, 0.5),
                                 gtsam.Point3(1, 2, 3))
        factor = gtsam.SingleDifferenceDopplerFactorArm(
            1, 0, -1500.0, -1400.0, LAMBDA, LAMBDA, SAT_POS_TARGET,
            SAT_VEL_TARGET, SAT_POS_REF, SAT_VEL_REF, RECEIVER_POS,
            np.array([0.5, 0.1, -0.3]), ecef_t_nav,
            np.array([0.01, -0.02, 0.05]), 1.2e-9, 0.8e-9,
            gtsam.noiseModel.Isotropic.Sigma(1, SIGMA))
        values = gtsam.Values()
        values.insert(1, gtsam.Pose3(gtsam.Rot3.Ypr(0.1, -0.2, 0.3),
                                     gtsam.Point3(1, 2, 3)))
        values.insert(0, np.array([0.3, -0.1, 0.05]))
        self.assertGreater(factor.error(values), 0.0)


if __name__ == "__main__":
    unittest.main()
