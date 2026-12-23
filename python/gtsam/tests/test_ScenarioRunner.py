"""
GTSAM Copyright 2010-2019, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved

See LICENSE for the license information

ScenarioRunner unit tests.
Author: Frank Dellaert & Duy Nguyen Ta (Python)
"""
import math
import unittest

import numpy as np

import gtsam
from gtsam.utils.test_case import GtsamTestCase


class TestScenarioRunner(GtsamTestCase):
    def setUp(self):
        self.g = 10  # simple gravity constant

    def test_loop_runner(self):
        # Forward velocity 2m/s
        # Pitch up with angular velocity 6 degree/sec (negative in FLU)
        v = 2
        w = math.radians(6)
        W = np.array([0, -w, 0])
        V = np.array([v, 0, 0])
        scenario = gtsam.ConstantTwistScenario(W, V)

        dt = 0.1
        params = gtsam.PreintegrationParams.MakeSharedU(self.g)
        bias = gtsam.imuBias.ConstantBias()
        runner = gtsam.ScenarioRunner(
            scenario, params, dt, bias)

        # Test specific force at time 0: a is pointing up
        t = 0.0
        a = w * v
        np.testing.assert_almost_equal(
            np.array([0, 0, a + self.g]), runner.actualSpecificForce(t))

    def test_sensor_frame_and_lever_arm(self):
        omega_b = np.array([0.0, 0.0, 2.0])
        scenario = gtsam.ConstantTwistScenario(omega_b, np.zeros(3))
        params = gtsam.PreintegrationParams.MakeSharedU(self.g)
        body_R_sensor = gtsam.Rot3.Yaw(math.pi / 2.0)
        params.setBodyPSensor(
            gtsam.Pose3(body_R_sensor, np.array([1.0, 0.0, 0.0])))
        runner = gtsam.ScenarioRunner(
            scenario, params, 0.01, gtsam.imuBias.ConstantBias())

        np.testing.assert_allclose(
            body_R_sensor.unrotate(omega_b),
            runner.actualAngularVelocity(0.0))
        expected_force_b = np.array([-4.0, 0.0, self.g])
        np.testing.assert_allclose(
            body_R_sensor.unrotate(expected_force_b),
            runner.actualSpecificForce(0.0))

    def test_rotating_earth_with_angular_acceleration(self):
        position = np.array([5.0, 0.0, 0.0])
        zero = np.zeros(3)
        samples = {
            t: gtsam.NavState(gtsam.Rot3.Yaw(t * t), position, zero)
            for t in (0.0, 0.4, 1.0)
        }
        scenario = gtsam.ChebyshevScenario(samples)
        params = gtsam.PreintegrationParams.MakeSharedU(self.g)
        params.setOmegaCoriolis(np.array([0.0, 0.0, 0.2]))
        sensor_rotation = gtsam.Rot3.Yaw(math.pi / 2)
        params.setBodyPSensor(gtsam.Pose3(sensor_rotation, np.array([1., 0., 0.])))
        bias = gtsam.imuBias.ConstantBias()
        runner = gtsam.ScenarioRunner(scenario, params, 0.015625, bias)
        np.testing.assert_allclose(scenario.alpha_b(0), [0, 0, 2], atol=1e-10)
        np.testing.assert_allclose(runner.actualAngularVelocity(0), [0, 0, 0.2])
        np.testing.assert_allclose(
            runner.actualSpecificForce(0),
            sensor_rotation.unrotate(np.array([-0.24, 2, self.g])), atol=1e-10)

        # A stationary receiver has zero tangential acceleration, so the
        # preintegrator's lever-arm correction is complete.
        stationary = gtsam.ConstantTwistScenario(
            zero, zero, gtsam.Pose3(gtsam.Rot3(), position))
        expected = stationary.navState(1)
        errors = []
        for dt in (1 / 8, 1 / 64):
            runner = gtsam.ScenarioRunner(stationary, params, dt, bias)
            predicted = runner.predict(runner.integrate(1))
            errors.append(np.linalg.norm(expected.localCoordinates(predicted)))
        self.assertLess(errors[1], max(errors[0] / 4, 1e-9))
        self.assertLess(errors[1], 5e-4)


if __name__ == '__main__':
    unittest.main()
