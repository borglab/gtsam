"""
GTSAM Copyright 2010-2019, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved

See LICENSE for the license information

Scenario unit tests.
Author: Frank Dellaert & Duy Nguyen Ta (Python)
"""
from __future__ import print_function

import math
import unittest

import numpy as np

import gtsam
from gtsam.utils.test_case import GtsamTestCase

# pylint: disable=invalid-name, E1101


class TestScenario(GtsamTestCase):
    def test_chebyshev_imu(self):
        """A quadratic position gives constant acceleration at IMU midpoints."""
        poses = [
            gtsam.Pose3(gtsam.Rot3.Rz(t / 2), np.array([t**2, 0.0, 0.0]))
            for t in gtsam.Chebyshev2.Points(5, 0.0, 2.0)
        ]
        motion = gtsam.ChebyshevScenario(start=0.0, end=2.0, poses=poses)
        del poses
        self.assertEqual(motion.duration(), 2.0)
        params = gtsam.PreintegrationParams.MakeSharedU(9.81)
        runner = gtsam.ScenarioRunner(motion, params, 0.01, gtsam.imuBias.ConstantBias())
        t = 0.375
        np.testing.assert_allclose(motion.navState(t).velocity(), [2 * t, 0, 0])
        np.testing.assert_allclose(runner.actualAngularVelocity(t), [0, 0, 0.5])
        np.testing.assert_allclose(
            runner.actualSpecificForce(t),
            [2 * np.cos(t / 2), -2 * np.sin(t / 2), 9.81],
        )

    def test_chebyshev_interval(self):
        """Out-of-range queries use the nearest endpoint and its derivatives."""
        poses = [gtsam.Pose3(gtsam.Rot3(), np.array([x, 0, 0])) for x in (0, 1, 4)]
        motion = gtsam.ChebyshevScenario(1.0, 3.0, poses)
        self.gtsamAssertEquals(motion.pose(0.0), poses[0])
        self.gtsamAssertEquals(motion.pose(4.0), poses[-1])
        np.testing.assert_allclose(motion.velocity_n(4.0), [4, 0, 0])
        with self.assertRaises(ValueError):
            gtsam.ChebyshevScenario(1.0, 1.0, poses)

    def setUp(self):
        pass

    def test_loop(self):
        # Forward velocity 2m/s
        # Pitch up with angular velocity 6 degree/sec (negative in FLU)
        v = 2
        w = math.radians(6)
        W = np.array([0, -w, 0])
        V = np.array([v, 0, 0])
        scenario = gtsam.ConstantTwistScenario(W, V)

        T = 30
        np.testing.assert_almost_equal(W, scenario.omega_b(T))
        np.testing.assert_almost_equal(V, scenario.velocity_b(T))
        np.testing.assert_almost_equal(
            np.cross(W, V), scenario.acceleration_b(T))

        # R = v/w, so test if loop crests at 2*R
        R = v / w
        T30 = scenario.pose(T)
        xyz = T30.rotation().xyz()
        if xyz[0] < 0:
            xyz = -xyz
        np.testing.assert_almost_equal(
            np.array([math.pi, 0, math.pi]), xyz)
        self.gtsamAssertEquals(gtsam.Point3(
            0, 0, 2.0 * R), T30.translation(), 1e-9)


if __name__ == '__main__':
    unittest.main()
