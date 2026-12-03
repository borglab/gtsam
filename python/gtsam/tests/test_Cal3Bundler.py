"""
GTSAM Copyright 2010-2019, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved

See LICENSE for the license information

Cal3Bundler unit tests.
"""
import unittest

import numpy as np
from gtsam.utils.test_case import GtsamTestCase

import gtsam


class TestCal3Bundler(GtsamTestCase):

    def setUp(self):
        self.K = gtsam.Cal3Bundler(500.0, -0.1, 0.01, 320.0, 240.0)
        self.p = np.array([0.1, 0.2])

    def test_vector(self):
        """vector() holds the 3 parameters (f, k1, k2) that dim() counts."""
        self.gtsamAssertEquals(self.K.vector(), np.array([500.0, -0.1, 0.01]))

    def test_uncalibrate_applies_distortion(self):
        """Cal3Bundler.uncalibrate must include the k1 and k2 radial terms."""
        r2 = self.p @ self.p
        g = 1.0 + self.K.k1() * r2 + self.K.k2() * r2 * r2
        expected = np.array([320.0, 240.0]) + 500.0 * g * self.p
        self.gtsamAssertEquals(self.K.uncalibrate(self.p), expected, 1e-9)

    def test_uncalibrate_matches_camera_projection(self):
        """Uncalibrating intrinsic coordinates agrees with PinholeCamera."""
        camera = gtsam.PinholeCameraCal3Bundler(gtsam.Pose3(), self.K)
        point = np.array([0.3, 0.6, 3.0])
        self.gtsamAssertEquals(self.K.uncalibrate(self.p),
                               camera.project(point), 1e-9)

    def test_calibrate_inverts_uncalibrate(self):
        """Cal3Bundler.calibrate undoes the distortion of uncalibrate."""
        uv = self.K.uncalibrate(self.p)
        self.gtsamAssertEquals(self.K.calibrate(uv), self.p, 1e-6)

    def test_calibrate_matches_camera_projection(self):
        """Calibrating a PinholeCamera projection gives back the intrinsic point."""
        camera = gtsam.PinholeCameraCal3Bundler(gtsam.Pose3(), self.K)
        point = np.array([0.3, 0.6, 3.0])
        self.gtsamAssertEquals(self.K.calibrate(camera.project(point)),
                               point[:2] / point[2], 1e-6)

    def test_calibrate_jacobians(self):
        """calibrate accepts a 2x3 Dcal for Cal3Bundler's 3 parameters."""
        uv = self.K.uncalibrate(self.p)
        Dcal = np.zeros((2, 3), order="F")
        Dp = np.zeros((2, 2), order="F")
        pn = self.K.calibrate(uv, Dcal, Dp)
        self.gtsamAssertEquals(pn, self.K.calibrate(uv), 1e-12)

        eps = 1e-6
        num_cal = np.zeros((2, 3))
        for i in range(3):
            d = np.zeros(3)
            d[i] = eps
            num_cal[:, i] = (self.K.retract(d).calibrate(uv) -
                             self.K.retract(-d).calibrate(uv)) / (2 * eps)
        self.gtsamAssertEquals(Dcal, num_cal, 1e-5)

    def test_cal3f_vector(self):
        """Cal3f.vector() holds its single parameter, matching dim()."""
        K = gtsam.Cal3f(500.0, 320.0, 240.0)
        self.gtsamAssertEquals(K.vector(), np.array([500.0]))

    def test_uncalibrate_jacobians(self):
        """The Jacobians have 3 columns for Cal3Bundler's 3 parameters."""
        Dcal = np.zeros((2, 3), order="F")
        Dp = np.zeros((2, 2), order="F")
        uv = self.K.uncalibrate(self.p, Dcal, Dp)
        self.gtsamAssertEquals(uv, self.K.uncalibrate(self.p), 1e-12)

        eps = 1e-6
        num_cal = np.zeros((2, 3))
        for i in range(3):
            d = np.zeros(3)
            d[i] = eps
            num_cal[:, i] = (self.K.retract(d).uncalibrate(self.p) -
                             self.K.retract(-d).uncalibrate(self.p)) / (2 * eps)
        num_p = np.zeros((2, 2))
        for i in range(2):
            d = np.zeros(2)
            d[i] = eps
            num_p[:, i] = (self.K.uncalibrate(self.p + d) -
                           self.K.uncalibrate(self.p - d)) / (2 * eps)
        self.gtsamAssertEquals(Dcal, num_cal, 1e-5)
        self.gtsamAssertEquals(Dp, num_p, 1e-5)


if __name__ == "__main__":
    unittest.main()
