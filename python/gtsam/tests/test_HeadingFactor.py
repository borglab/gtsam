"""
GTSAM Copyright 2010-2026, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved

See LICENSE for the license information

Wrapper unit tests for heading factors on rotation-bearing state types.
"""

import pickle
import unittest

import numpy as np

import gtsam
from gtsam.utils.test_case import GtsamTestCase


class TestHeadingFactor(GtsamTestCase):
    """Test the wrapped heading factor variants."""

    MODEL = gtsam.noiseModel.Isotropic.Sigma(1, 0.1)

    def test_ned_compass_heading_ignores_tilt(self):
        """By default, the heading is the NED compass heading of body x."""
        factor = gtsam.HeadingFactorRot3(0, 0.9, self.MODEL)
        for pitch, roll in [(0.0, 0.0), (0.4, -0.8), (-1.2, 2.5)]:
            rotation = gtsam.Rot3.Ypr(0.9, pitch, roll)
            self.assertAlmostEqual(factor.heading(rotation), 0.9, places=12)
            np.testing.assert_allclose(factor.evaluateError(rotation), [0.0],
                                       atol=1e-12)

    def test_enu_compass_heading(self):
        """In ENU, north and down give the same clockwise compass heading."""
        factor = gtsam.HeadingFactorPose3(0, 0.0, self.MODEL,
                                          gtsam.Unit3(1, 0, 0),
                                          gtsam.Unit3(0, 1, 0),
                                          gtsam.Unit3(0, 0, -1))
        pose = gtsam.Pose3(gtsam.Rot3.Ypr(0.6, 0.3, -0.2),
                           np.array([1.0, 2.0, 3.0]))
        self.assertAlmostEqual(factor.heading(pose.rotation()),
                               np.pi / 2 - 0.6, places=12)
        self.gtsamAssertEquals(factor.nReference(), gtsam.Unit3(0, 1, 0),
                               1e-12)
        self.gtsamAssertEquals(factor.nAxis(), gtsam.Unit3(0, 0, -1), 1e-12)

    def test_error_is_wrapped(self):
        """The error is the shorter signed angle from the measured heading."""
        factor = gtsam.HeadingFactorRot3(0, np.pi - 0.01, self.MODEL)
        np.testing.assert_allclose(
            factor.evaluateError(gtsam.Rot3.Yaw(-np.pi + 0.01)), [0.02],
            atol=1e-12)

    def test_navstate_error_with_robust_model(self):
        """The factor accepts any noise model and evaluates through Values."""
        robust = gtsam.noiseModel.Robust.Create(
            gtsam.noiseModel.mEstimator.Huber.Create(1.345), self.MODEL)
        factor = gtsam.HeadingFactorNavState(0, 0.4, robust)
        state = gtsam.NavState(gtsam.Rot3.Yaw(0.5), np.array([1.0, 2.0, 3.0]),
                               np.array([0.1, 0.2, 0.3]))
        values = gtsam.Values()
        values.insert(0, state)
        # The whitened error is 1, inside the Huber threshold: 0.5 * 1^2.
        self.assertAlmostEqual(factor.error(values), 0.5, places=12)
        np.testing.assert_allclose(factor.evaluateError(state), [0.1],
                                   atol=1e-12)

    def test_heading_jacobian(self):
        """heading() fills its optional Jacobian with the derivative."""
        factor = gtsam.HeadingFactorRot3(0, 0.0, self.MODEL,
                                         gtsam.Unit3(0.9, 0.2, -0.4))
        rotation = gtsam.Rot3.Ypr(0.8, -0.35, 0.5)
        H = np.zeros((1, 3))
        factor.heading(rotation, H)
        step = 1e-6
        numerical = np.array([[
            (factor.heading(rotation.retract(step * axis)) -
             factor.heading(rotation.retract(-step * axis))) / (2 * step)
            for axis in np.eye(3)
        ]])
        np.testing.assert_allclose(H, numerical, atol=1e-8)

    def test_optimization_reaches_measured_heading(self):
        """A tight heading measurement overrides a loose pose prior."""
        graph = gtsam.NonlinearFactorGraph()
        prior = gtsam.Pose3(gtsam.Rot3.Ypr(0.3, 0.1, -0.2),
                            np.array([1.0, 2.0, 3.0]))
        graph.add(gtsam.PriorFactorPose3(
            0, prior, gtsam.noiseModel.Isotropic.Sigma(6, 0.5)))
        graph.add(gtsam.HeadingFactorPose3(
            0, 0.6, gtsam.noiseModel.Isotropic.Sigma(1, 1e-3)))
        initial = gtsam.Values()
        initial.insert(0, prior)
        result = gtsam.LevenbergMarquardtOptimizer(graph, initial).optimize()
        heading = gtsam.HeadingFactorRot3(0, 0.0, self.MODEL).heading(
            result.atPose3(0).rotation())
        self.assertAlmostEqual(heading, 0.6, places=4)

    def test_rejects_reference_along_axis(self):
        """The zero-heading reference must be perpendicular to the axis."""
        with self.assertRaises(ValueError):
            gtsam.HeadingFactorRot3(0, 0.0, self.MODEL, gtsam.Unit3(1, 0, 0),
                                    gtsam.Unit3(1, 0, 1), gtsam.Unit3(0, 0, 1))

    def test_requires_measurement(self):
        """No wrapped factor can be built without a key and a measurement."""
        for name in ("HeadingFactor", "HeadingFactorCalib"):
            for value in ("Rot3", "Pose3", "NavState", "Gal3", "Se23",
                          "ExtendedPose3d"):
                with self.subTest(name + value), self.assertRaises(TypeError):
                    getattr(gtsam, name + value)()

    @unittest.skipUnless(hasattr(gtsam.HeadingFactorPose3, "serialize"),
                         "Serialization not enabled")
    def test_pickle(self):
        """Pickling preserves the measurement and all directions."""
        factor = gtsam.HeadingFactorPose3(3, 0.7, self.MODEL,
                                          gtsam.Unit3(0, 1, 0),
                                          gtsam.Unit3(0, 1, 0),
                                          gtsam.Unit3(0, 0, -1))
        restored = pickle.loads(pickle.dumps(factor))
        self.assertTrue(restored.equals(factor, 1e-12))
        self.assertEqual(restored.measured(), 0.7)

    def test_calib_error_is_heading_error_plus_offset(self):
        """The calibrated error adds the offset to the heading error."""
        heading = gtsam.HeadingFactorPose3(0, 3.0, self.MODEL)
        calibrated = gtsam.HeadingFactorCalibPose3(0, 1, 3.0, self.MODEL)
        pose = gtsam.Pose3(gtsam.Rot3.Ypr(0.8, -0.35, 0.5),
                           np.array([1.0, -2.0, 3.0]))
        for offset in (-0.3, 0.0, 0.05, 2.0):
            expected = np.remainder(
                heading.evaluateError(pose)[0] + offset + np.pi,
                2 * np.pi) - np.pi
            self.assertAlmostEqual(
                calibrated.evaluateError(pose, offset)[0], expected, places=12)

    def test_calib_estimates_offset(self):
        """Readings at known attitudes determine the offset."""
        offset_key = gtsam.symbol_shorthand.O(0)
        graph = gtsam.NonlinearFactorGraph()
        initial = gtsam.Values()
        for k, yaw in enumerate((-1.0, -0.3, 0.4, 1.1)):
            pose = gtsam.Pose3(gtsam.Rot3.Ypr(yaw, 0.1, -0.05),
                               np.array([float(k), 0.0, 0.0]))
            graph.add(gtsam.PriorFactorPose3(
                k, pose, gtsam.noiseModel.Isotropic.Sigma(6, 1e-4)))
            graph.add(gtsam.HeadingFactorCalibPose3(
                k, offset_key, yaw + 0.05,
                gtsam.noiseModel.Isotropic.Sigma(1, 0.01)))
            initial.insert(k, pose)
        graph.add(gtsam.PriorFactorDouble(
            offset_key, 0.0, gtsam.noiseModel.Isotropic.Sigma(1, 0.5)))
        initial.insert(offset_key, 0.0)
        result = gtsam.LevenbergMarquardtOptimizer(graph, initial).optimize()
        self.assertAlmostEqual(result.atDouble(offset_key), 0.05, places=4)

    @unittest.skipUnless(
        hasattr(gtsam.HeadingFactorCalibNavState, "serialize"),
        "Serialization not enabled")
    def test_calib_pickle(self):
        """Pickling preserves both keys and the measurement."""
        factor = gtsam.HeadingFactorCalibNavState(3, 4, 0.7, self.MODEL,
                                                  gtsam.Unit3(0, 1, 0))
        restored = pickle.loads(pickle.dumps(factor))
        self.assertTrue(restored.equals(factor, 1e-12))
        self.assertEqual(list(restored.keys()), [3, 4])


if __name__ == "__main__":
    unittest.main()
