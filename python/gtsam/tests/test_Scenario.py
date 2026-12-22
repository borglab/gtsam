"""
GTSAM Copyright 2010-2019, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved

See LICENSE for the license information

Scenario unit tests.
Author: Frank Dellaert & Duy Nguyen Ta (Python)
"""
from __future__ import print_function

from collections import UserDict
import math
import unittest

import numpy as np

import gtsam
from gtsam.utils.test_case import GtsamTestCase

# pylint: disable=invalid-name, E1101


class TestScenario(GtsamTestCase):
    def test_chebyshev_imu(self):
        """A circular trajectory has constant body rate and lateral acceleration."""
        samples = {
            t: gtsam.NavState(
                gtsam.Rot3.Rz(t),
                np.array([np.sin(t), 1 - np.cos(t), 0.0]),
                np.array([np.cos(t), np.sin(t), 0.0]),
            )
            for t in (1.0, 0.0, 0.3)
        }
        motion = gtsam.ChebyshevScenario(samples=samples)
        del samples
        self.assertEqual(motion.duration(), 1.0)
        params = gtsam.PreintegrationParams.MakeSharedU(9.81)
        runner = gtsam.ScenarioRunner(motion, params, 0.01, gtsam.imuBias.ConstantBias())
        for t in (0.0, 0.375, 1.0):
            np.testing.assert_allclose(
                motion.navState(t).velocity(), [np.cos(t), np.sin(t), 0], atol=1e-10
            )
            np.testing.assert_allclose(
                runner.actualAngularVelocity(t), [0, 0, 1], atol=1e-10
            )
            np.testing.assert_allclose(
                runner.actualSpecificForce(t), [0, 1, 9.81], atol=1e-10
            )

    def test_chebyshev_timestamps(self):
        """Invalid keys must be caught before ordered map insertion."""
        state = gtsam.NavState()
        for invalid in (math.nan, math.inf, -math.inf):
            for index in range(3):
                times = [0.0, 1.0]
                times.insert(index, invalid)
                with self.subTest(times=times):
                    with self.assertRaisesRegex(ValueError, "finite"):
                        gtsam.ChebyshevScenario(dict.fromkeys(times, state))

        samples = UserDict({1.0: state, 0.0: state})
        self.assertEqual(gtsam.ChebyshevScenario(samples).duration(), 1.0)
        samples[math.nan] = state
        with self.assertRaisesRegex(ValueError, "finite"):
            gtsam.ChebyshevScenario(samples)

        # These distinct Python integers round to the same double.
        with self.assertRaisesRegex(ValueError, "distinct"):
            gtsam.ChebyshevScenario(dict.fromkeys([0, 2**53, 2**53 + 1], state))

    def test_chebyshev_interval(self):
        """Gal3 samples carry their own times and must be ordered."""
        samples = [
            gtsam.Gal3(gtsam.Rot3(), np.array([t**2, 0, 0]),
                       np.array([2 * t, 0, 0]), t)
            for t in (1.0, 1.25, 3.0)
        ]
        motion = gtsam.ChebyshevScenario(samples)
        with self.assertRaises(ValueError):
            gtsam.ChebyshevScenario(samples[::-1])
        del samples
        np.testing.assert_allclose(motion.pose(0.0).translation(), [1, 0, 0])
        np.testing.assert_allclose(motion.pose(4.0).translation(), [9, 0, 0])
        np.testing.assert_allclose(motion.velocity_n(4.0), [6, 0, 0])
        np.testing.assert_allclose(motion.acceleration_n(2.0), [2, 0, 0])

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
