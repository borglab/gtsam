"""
GTSAM Copyright 2010, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved

See LICENSE for the license information

Tests for merging consecutive IMU measurements and factors in Python.
"""

import unittest

import numpy as np

import gtsam
from gtsam.symbol_shorthand import B, G, V, X


class TestImuMerge(unittest.TestCase):
    def setUp(self):
        self.params = gtsam.PreintegrationParams.MakeSharedU()
        self.params.setAccelerometerCovariance(np.diag([0.01, 0.02, 0.03]))
        self.params.setGyroscopeCovariance(np.diag([0.001, 0.002, 0.003]))
        self.params.setIntegrationCovariance(1e-5 * np.eye(3))
        self.bias = gtsam.imuBias.ConstantBias(
            np.array([0.01, -0.02, 0.03]), np.array([0.0, 0.0, 0.002]))

    def integrate_intervals(self, pim_type):
        first, second, serial = (
            pim_type(self.params, self.bias) for _ in range(3))
        first_samples = (([0.3, -0.1, 9.7], 0.2, 0.02),
                         ([0.1, 0.3, 9.8], 0.4, 0.01))
        second_samples = (([-0.2, 0.4, 9.9], -0.3, 0.04),
                          ([0.5, -0.2, 9.6], 0.1, 0.03))
        for pim, samples in ((first, first_samples), (second, second_samples)):
            for acceleration, yaw_rate, duration in samples:
                acceleration = np.array(acceleration)
                angular_velocity = np.array([0.0, 0.0, yaw_rate])
                pim.integrateMeasurement(acceleration, angular_velocity, duration)
                serial.integrateMeasurement(acceleration, angular_velocity, duration)
        return first, second, serial

    def assert_matches_serial(self, merged, serial):
        self.assertAlmostEqual(merged.deltaTij(), serial.deltaTij())
        np.testing.assert_allclose(
            merged.preintegrated(), serial.preintegrated(), atol=1e-12)
        actual, expected = merged.preintMeasCov(), serial.preintMeasCov()
        if isinstance(merged, gtsam.PreintegratedImuMeasurementsTangent):
            # Tangent propagation linearizes each rotation step, so splitting
            # the samples changes the covariance slightly for nonzero yaw.
            relative_error = np.linalg.norm(actual - expected) / np.linalg.norm(expected)
            self.assertLess(relative_error, 1e-5)
        else:
            np.testing.assert_allclose(actual, expected, atol=1e-12, rtol=1e-8)

    def test_merge_measurements(self):
        for pim_type in (
            gtsam.PreintegratedImuMeasurements,
            gtsam.PreintegratedImuMeasurementsTangent,
            gtsam.PreintegratedImuMeasurementsManifold,
            gtsam.PreintegratedImuMeasurementsLieGroup,
            gtsam.PreintegratedImuMeasurementsG,
        ):
            with self.subTest(pim_type=pim_type.__name__):
                first, second, serial = self.integrate_intervals(pim_type)
                merged = pim_type.Merge(pim01=first, pim12=second)
                self.assertIs(type(merged), pim_type)
                self.assert_matches_serial(merged, serial)
                self.assertAlmostEqual(first.deltaTij(), 0.03)
                self.assertAlmostEqual(second.deltaTij(), 0.07)
                other_params = gtsam.PreintegrationParams.MakeSharedU()
                other = pim_type(other_params, self.bias)
                with self.assertRaisesRegex(ValueError, "different params"):
                    pim_type.Merge(first, other)

    def test_merge_factors(self):
        for factor_type, pim_type, gravity_args in (
            (gtsam.ImuFactor, gtsam.PreintegratedImuMeasurements, ()),
            (gtsam.GalileanImuFactor, gtsam.PreintegratedImuMeasurementsG, ()),
            (gtsam.ImuFactorWithGravityDirection,
             gtsam.PreintegratedImuMeasurements, (G(0),)),
            (gtsam.ImuFactorWithGravityVector,
             gtsam.PreintegratedImuMeasurements, (G(0),)),
        ):
            with self.subTest(factor_type=factor_type.__name__):
                first, second, serial = self.integrate_intervals(pim_type)
                start_keys, end_keys = (X(0), V(0)), (X(2), V(2))
                middle_keys = (X(1), V(1))
                shared_keys = (B(0), *gravity_args)
                f01 = factor_type(*start_keys, *middle_keys, *shared_keys, first)
                f12 = factor_type(*middle_keys, *end_keys, *shared_keys, second)
                merged = factor_type.Merge(f01=f01, f12=f12)
                self.assertIs(type(merged), factor_type)
                self.assertEqual(merged.keys(), [*start_keys, *end_keys, *shared_keys])
                self.assert_matches_serial(merged.preintegratedMeasurements(), serial)
                measurements = pim_type.Merge(first, second)
                expected = factor_type(*start_keys, *end_keys, *shared_keys, measurements)
                self.assertTrue(merged.equals(expected, 1e-12))

                with self.assertRaisesRegex(ValueError, "intermediate .* keys"):
                    factor_type.Merge(f12, f01)
                for factors in ((None, f12), (f01, None)):
                    with self.assertRaisesRegex(
                            ValueError, "both factors must be non-null"):
                        factor_type.Merge(*factors)

    def test_merge_rejects_inconsistent_gravity(self):
        first, second, _ = self.integrate_intervals(
            gtsam.PreintegratedImuMeasurements)
        factor_type = gtsam.ImuFactorWithGravityDirection
        f01 = factor_type(X(0), V(0), X(1), V(1), B(0), G(0), first, 1.62)
        f12 = factor_type(X(1), V(1), X(2), V(2), B(0), G(0), second, 1.62)
        merged = factor_type.Merge(f01, f12)
        self.assertAlmostEqual(merged.gravityMagnitude(), 1.62)

        for gravity_key, magnitude, message in (
            (G(1), 1.62, "gravity keys"),
            (G(0), 9.81, "gravity magnitudes"),
        ):
            incompatible = factor_type(
                X(1), V(1), X(2), V(2), B(0), gravity_key, second, magnitude)
            with self.assertRaisesRegex(ValueError, message):
                factor_type.Merge(f01, incompatible)


if __name__ == "__main__":
    unittest.main()
