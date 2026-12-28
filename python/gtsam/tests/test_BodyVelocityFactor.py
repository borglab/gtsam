"""
GTSAM Copyright 2010-2026, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved

See LICENSE for the license information

Wrapper unit tests for BodyVelocityFactor and BodyVelocityFactorCalib.
Author: DLuminary
"""

import pickle
import unittest

import numpy as np

import gtsam
from gtsam.symbol_shorthand import P, S, V, X
from gtsam.utils.test_case import GtsamTestCase


class TestBodyVelocityFactor(GtsamTestCase):
    """Test the wrapped factors for the velocity of a body-fixed sensor."""

    MODEL = gtsam.noiseModel.Isotropic.Sigma(3, 0.1)

    def setUp(self):
        self.pose = gtsam.Pose3(gtsam.Rot3.Ypr(0.7, -0.2, 0.3),
                                np.array([1.0, 2.0, 3.0]))
        self.velocity = np.array([14.0, -11.5, 3.7])
        self.omega = np.array([0.4, -0.3, 0.5])
        self.body_P_sensor = gtsam.Pose3(gtsam.Rot3.Ypr(0.4, -0.7, 0.2),
                                         np.array([1.5, -0.3, 0.6]))
        self.predicted = self.body_P_sensor.rotation().matrix().T @ (
            self.pose.rotation().matrix().T @ self.velocity +
            np.cross(self.omega, self.body_P_sensor.translation()))

    def values(self):
        """Values of a body pose and velocity."""
        values = gtsam.Values()
        values.insert(X(0), self.pose)
        values.insert(V(0), self.velocity)
        return values

    def test_error_in_sensor_frame(self):
        """The error is the predicted sensor velocity minus the measurement."""
        measured = np.array([10.0, 1.0, -2.0])
        factor = gtsam.BodyVelocityFactor(X(0), V(0), measured, self.MODEL,
                                          self.omega, self.body_P_sensor)
        np.testing.assert_allclose(
            factor.evaluateError(self.pose, self.velocity),
            self.predicted - measured, atol=1e-12)
        np.testing.assert_allclose(
            gtsam.BodyVelocityFactor.SensorVelocity(
                self.pose, self.velocity, self.omega, self.body_P_sensor),
            self.predicted, atol=1e-12)
        np.testing.assert_allclose(
            gtsam.VelocityAtFrame(
                self.pose, self.velocity, self.omega, self.body_P_sensor),
            self.predicted, atol=1e-12)
        np.testing.assert_array_equal(factor.measured(), measured)
        np.testing.assert_array_equal(factor.angularVelocity(), self.omega)
        self.gtsamAssertEquals(factor.body_P_sensor(), self.body_P_sensor)

    def test_sensor_velocity_jacobians(self):
        """The optional Jacobians match numerical derivatives."""
        H_pose, H_sensor = (np.zeros((3, 6), order="F") for _ in range(2))
        H_velocity = np.zeros((3, 3), order="F")
        predict = gtsam.VelocityAtFrame
        predict(self.pose, self.velocity, self.omega, self.body_P_sensor,
                H_pose, H_velocity, H_sensor)
        step = 1e-6
        for i, delta in enumerate(step * np.eye(6)):
            numerical = (predict(self.pose.retract(delta), self.velocity,
                                 self.omega, self.body_P_sensor) -
                         self.predicted) / step
            np.testing.assert_allclose(H_pose[:, i], numerical, atol=1e-4)
            numerical = (predict(self.pose, self.velocity, self.omega,
                                 self.body_P_sensor.retract(delta)) -
                         self.predicted) / step
            np.testing.assert_allclose(H_sensor[:, i], numerical, atol=1e-4)
        np.testing.assert_allclose(H_velocity @ self.velocity,
                                   predict(self.pose, self.velocity,
                                           np.zeros(3), self.body_P_sensor),
                                   atol=1e-12)

    def test_measures_body_velocity(self):
        """A sensor at the body origin needs no angular velocity or pose."""
        body_velocity = self.pose.rotation().unrotate(self.velocity)
        factor = gtsam.BodyVelocityFactor(X(0), V(0), body_velocity,
                                          self.MODEL)
        np.testing.assert_allclose(
            factor.evaluateError(self.pose, self.velocity), np.zeros(3),
            atol=1e-12)

    def test_requires_angular_velocity_with_sensor_pose(self):
        """Forgetting the angular velocity of a mounted sensor is an error."""
        mounted = gtsam.BodyVelocityFactor(X(0), V(0), self.predicted,
                                           self.MODEL,
                                           body_P_sensor=self.body_P_sensor,
                                           angularVelocity=self.omega)
        np.testing.assert_allclose(
            mounted.evaluateError(self.pose, self.velocity), np.zeros(3),
            atol=1e-12)
        with self.assertRaises(TypeError):
            gtsam.BodyVelocityFactor(X(0), V(0), self.predicted, self.MODEL,
                                     body_P_sensor=self.body_P_sensor)
        with self.assertRaises(TypeError):
            gtsam.BodyVelocityFactorCalib(X(0), V(0), P(0), S(0),
                                          self.predicted, self.MODEL)

    def test_unmeasured_component_matches_nhc_factor(self):
        """Zero lateral and vertical velocity, with zero precision for the
        forward component, is the non-holonomic constraint."""
        nhc = gtsam.NhcFactor(
            X(0), V(0), self.omega, self.body_P_sensor.translation(),
            gtsam.noiseModel.Diagonal.Precisions(np.array([100.0, 25.0])),
            self.body_P_sensor.rotation())
        factor = gtsam.BodyVelocityFactor(
            X(0), V(0), np.zeros(3),
            gtsam.noiseModel.Diagonal.Precisions(np.array([0.0, 100.0, 25.0])),
            self.omega, self.body_P_sensor)
        self.assertAlmostEqual(factor.error(self.values()),
                               nhc.error(self.values()), places=6)
        np.testing.assert_allclose(
            factor.linearize(self.values()).information(),
            nhc.linearize(self.values()).information(), atol=1e-6)

    def test_calib_scales_the_prediction(self):
        """The calibrating factor adds the sensor pose and the scale."""
        measured = np.array([10.0, 1.0, -2.0])
        factor = gtsam.BodyVelocityFactorCalib(X(0), V(0), P(0), S(0),
                                               measured, self.MODEL,
                                               self.omega)
        np.testing.assert_allclose(
            factor.evaluateError(self.pose, self.velocity, self.body_P_sensor,
                                 1.1), 1.1 * self.predicted - measured,
            atol=1e-12)

    def test_calib_recovers_mounting_and_scale(self):
        """Known motion in several directions determines both."""
        graph, initial = gtsam.NonlinearFactorGraph(), gtsam.Values()
        tight = gtsam.noiseModel.Isotropic.Sigma
        for i, velocity in enumerate(
                np.array([[20.0, 0, 0], [15, 5, 0], [18, -4, 3], [10, 0, -4]])):
            measured = 1.03 * gtsam.BodyVelocityFactor.SensorVelocity(
                self.pose, velocity, self.omega, self.body_P_sensor)
            graph.add(gtsam.PriorFactorPose3(X(i), self.pose, tight(6, 1e-4)))
            graph.add(gtsam.PriorFactorVector(V(i), velocity, tight(3, 1e-4)))
            graph.add(gtsam.BodyVelocityFactorCalib(
                X(i), V(i), P(0), S(0), measured, self.MODEL, self.omega))
            initial.insert(X(i), self.pose)
            initial.insert(V(i), velocity)
        # What is known beforehand: the angles to 0.2 rad, the lever arm to a
        # millimeter, and the scale to 10 percent.
        nominal = gtsam.Pose3(
            self.body_P_sensor.rotation().retract(np.array([0.1, -0.1, 0.1])),
            self.body_P_sensor.translation())
        graph.add(gtsam.PriorFactorPose3(
            P(0), nominal, gtsam.noiseModel.Diagonal.Sigmas(
                np.array([0.2, 0.2, 0.2, 1e-3, 1e-3, 1e-3]))))
        graph.add(gtsam.PriorFactorDouble(S(0), 1.0, tight(1, 0.1)))
        initial.insert(P(0), nominal)
        initial.insert(S(0), 1.0)
        result = gtsam.LevenbergMarquardtOptimizer(graph, initial).optimize()
        self.gtsamAssertEquals(result.atPose3(P(0)).rotation(),
                               self.body_P_sensor.rotation(), 5e-3)
        self.assertAlmostEqual(result.atDouble(S(0)), 1.03, places=3)

    def test_rejects_wrong_noise_dimension(self):
        """The noise model needs one dimension per velocity component."""
        factor = gtsam.BodyVelocityFactor(
            X(0), V(0), np.zeros(3), gtsam.noiseModel.Isotropic.Sigma(2, 0.1))
        with self.assertRaises(ValueError):
            factor.linearize(self.values())
        with self.assertRaises(ValueError):
            factor.error(self.values())

    def test_no_empty_construction(self):
        """The C++ default constructors are for deserialization only."""
        for name in ("BodyVelocityFactor", "BodyVelocityFactorCalib"):
            with self.subTest(name), self.assertRaises(TypeError):
                getattr(gtsam, name)()

    @unittest.skipUnless(hasattr(gtsam.BodyVelocityFactor, "serialize"),
                         "Serialization not enabled")
    def test_pickle(self):
        """Pickling preserves all fields of both factors, also with tiny
        precisions for unmeasured components."""
        measured = np.array([10.0, 1.0, -2.0])
        forward = gtsam.noiseModel.Diagonal.Precisions(
            np.array([100.0, 1e-12, 1e-12]))
        factor = gtsam.BodyVelocityFactor(X(0), V(0), measured, forward,
                                          self.omega, self.body_P_sensor)
        calib = gtsam.BodyVelocityFactorCalib(X(0), V(0), P(0), S(0),
                                              measured, self.MODEL,
                                              self.omega)
        for original in (factor, calib):
            restored = pickle.loads(pickle.dumps(original))
            self.assertTrue(restored.equals(original, 1e-12))
            self.assertEqual(list(restored.keys()), list(original.keys()))


if __name__ == "__main__":
    unittest.main()
