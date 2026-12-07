"""
GTSAM Copyright 2010-2026, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved

See LICENSE for the license information

StereoCamera unit tests.
"""
import unittest

import numpy as np

import gtsam
from gtsam.utils.test_case import GtsamTestCase

# Stereo camera of Dümbgen, Holmes and Barfoot (WAFR 2024): focal length F in
# pixels, baseline B in meters and principal point (CU, CV).
F, B, CU, CV = 1077.0, 0.12, 640.0, 360.0


class TestStereoCamera(GtsamTestCase):
    """Test StereoCamera back-projection with the propagated covariance."""

    def setUp(self):
        calibration = gtsam.Cal3_S2Stereo(F, F, 0.0, CU, CV, B)
        self.camera = gtsam.StereoCamera(gtsam.Pose3(), calibration)
        self.measurement = gtsam.StereoPoint2(712.4, 668.9, 301.7)

    def test_backprojectWithCovariance(self):
        """Both overloads match the closed form of Holmes et al. (T-RO 2024).

        The closed form uses y = (u, v, d): the pixel coordinates relative to
        the principal point and the disparity d = uL - uR. Independent noise
        sigma on (uL, uR, v) gives y the covariance
        sigma^2 [[1, 0, 1], [0, 1, 0], [1, 0, 2]], and the point (B / d) (u, v, F)
        has the Jacobian G with respect to y.
        """
        sigma = 1.5
        z = self.measurement
        u, v, d = z.uL() - CU, z.v() - CV, z.uL() - z.uR()
        G = B / d * np.array([[1.0, 0.0, -u / d],
                              [0.0, 1.0, -v / d],
                              [0.0, 0.0, -F / d]])
        y_covariance = sigma**2 * np.array([[1.0, 0.0, 1.0],
                                            [0.0, 1.0, 0.0],
                                            [1.0, 0.0, 2.0]])

        for noise in (sigma, sigma**2 * np.eye(3)):
            with self.subTest(noise=type(noise).__name__):
                point, covariance = self.camera.backprojectWithCovariance(z, noise)
                np.testing.assert_allclose(point, B / d * np.array([u, v, F]),
                                           rtol=1e-12)
                np.testing.assert_allclose(covariance, G @ y_covariance @ G.T,
                                           rtol=1e-12)


if __name__ == "__main__":
    unittest.main()
