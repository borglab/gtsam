"""Regression tests for the KITTI IMU and GPS example."""

import unittest

import numpy as np

import gtsam
from gtsam.examples.navigation import IMUKittiExampleGPS as kitti


class TestIMUKittiExampleGPS(unittest.TestCase):
    def test_bias_noise_per_interval(self):
        calibration, imu, gps = kitti.loadKittiData()
        diagonal = gtsam.noiseModel.Diagonal
        isam = kitti.optimize(
            gps[:5], imu, diagonal.Precisions(np.array([0., 0., 0., 1., 1., 1.])),
            diagonal.Sigmas(np.full(3, 1000.)),
            diagonal.Sigmas(np.array([0.1] * 3 + [5e-5] * 3)),
            diagonal.Precisions(np.array([0.] * 3 + [1. / 0.07] * 3)),
            calibration, first_gps_pose=1, gps_skip=1)

        graph = isam.getFactorsUnsafe()
        factors = [graph.at(i) for i in range(graph.size())]
        sigmas = [f.noiseModel().sigmas() for f in factors
                  if isinstance(f, gtsam.BetweenFactorConstantBias)]
        per_sample = np.array([calibration.accelerometer_bias_sigma] * 3 +
                              [calibration.gyroscope_bias_sigma] * 3)
        np.testing.assert_allclose(sigmas, np.sqrt([[101], [100], [100]]) * per_sample)
