"""
GTSAM Copyright 2010, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved

See LICENSE for the license information

Tests for preintegrated IMU measurements.
"""

import unittest

import numpy as np

import gtsam
from gtsam.utils.test_case import GtsamTestCase


class TestPreintegratedImuMeasurements(GtsamTestCase):
    """Tests the common API of both preintegration backends."""

    def test_error_mode_defaults_and_explicit_compatibility(self):
        """Fresh standard and Combined parameters default to Logmap."""
        params = (
            gtsam.PreintegrationParams(np.zeros(3)),
            gtsam.PreintegrationParams.MakeSharedD(9.81),
            gtsam.PreintegrationParams.MakeSharedU(9.81),
            gtsam.PreintegrationCombinedParams(np.zeros(3)),
            gtsam.PreintegrationCombinedParams.MakeSharedD(9.81),
            gtsam.PreintegrationCombinedParams.MakeSharedU(9.81),
        )

        for value in params:
            self.assertEqual(
                gtsam.ImuFactorErrorMode.Logmap,
                value.getImuFactorErrorMode(),
            )
            value.setImuFactorErrorMode(
                gtsam.ImuFactorErrorMode.ComponentWise)
            self.assertEqual(
                gtsam.ImuFactorErrorMode.ComponentWise,
                value.getImuFactorErrorMode(),
            )
            value.setImuFactorErrorMode(gtsam.ImuFactorErrorMode.Legacy)
            self.assertEqual(
                gtsam.ImuFactorErrorMode.Legacy,
                value.getImuFactorErrorMode(),
            )

    def test_preintegrated_coordinates(self):
        """The raw measurements agree with the component accessors."""
        params = gtsam.PreintegrationParams.MakeSharedD(9.81)
        pim = gtsam.PreintegratedImuMeasurements(params)
        pim.integrateMeasurement(
            np.array([0.1, -0.2, 9.7]),
            np.array([0.02, -0.03, 0.01]),
            0.1,
        )

        expected = np.concatenate(
            (
                gtsam.Rot3.Logmap(pim.deltaRij()),
                pim.deltaPij(),
                pim.deltaVij(),
            )
        )
        np.testing.assert_allclose(pim.preintegrated(), expected, atol=1e-12)

    def test_residual_covariance_accessors(self):
        """Standard and combined PIMs expose residual-chart covariance."""
        params = gtsam.PreintegrationParams.MakeSharedD(9.81)
        combined_params = gtsam.PreintegrationCombinedParams.MakeSharedD(9.81)
        pims = (
            (gtsam.PreintegratedImuMeasurements(params), (9, 9)),
            (gtsam.PreintegratedCombinedMeasurements(combined_params),
             (15, 15)),
        )

        for pim, expected_shape in pims:
            for _ in range(10):
                pim.integrateMeasurement(
                    np.array([0.3, -0.2, 9.7]),
                    np.array([0.15, -0.1, 1.0]),
                    0.02,
                )

            covariance = pim.residualCovariance()
            self.assertEqual(expected_shape, covariance.shape)
            np.testing.assert_allclose(covariance, covariance.T, atol=1e-12)

    def _deskew_pims(self):
        """Create standard and combined PIMs with the same yaw trajectory."""
        yaw_rate, duration = 0.4, 2.0
        params = gtsam.PreintegrationParams.MakeSharedD(9.81)
        standard = gtsam.PreintegratedImuMeasurements(params)
        standard.integrateMeasurement(
            np.zeros(3), np.array([0.0, 0.0, yaw_rate]), duration)

        combined_params = gtsam.PreintegrationCombinedParams.MakeSharedD(9.81)
        combined = gtsam.PreintegratedCombinedMeasurements(combined_params)
        combined.integrateMeasurement(
            np.zeros(3), np.array([0.0, 0.0, yaw_rate]), duration)
        return yaw_rate, duration, (standard, combined)

    def test_deskew_numpy_layouts_and_combined_smoke(self):
        """Deskew accepts C/F NumPy matrices for standard and combined PIMs."""
        yaw_rate, duration, pims = self._deskew_pims()
        c_points = np.arange(24, dtype=float).reshape(6, 4) / 10.0
        f_points = np.asfortranarray(c_points)
        times = np.array([duration, 0.0, duration / 2.0, duration / 4.0])
        velocity = np.array([0.5, -0.2, 0.1])

        for pim in pims:
            implicit = pim.deskewPoints(c_points)
            self.assertEqual(c_points.shape, implicit.shape)
            implicit_with_velocity = pim.deskewPoints(
                c_points, velocity_i=velocity)
            for column in range(c_points.shape[1]):
                time = duration * column / c_points.shape[1]
                rotation = gtsam.Rot3.Expmap(
                    np.array([0.0, 0.0, yaw_rate * time]))
                for row in (0, 3):
                    expected = rotation.rotate(c_points[row:row + 3, column])
                    expected += velocity * time
                    np.testing.assert_allclose(
                        implicit_with_velocity[row:row + 3, column], expected,
                        atol=1e-8)
            np.testing.assert_allclose(
                pim.deskewPointsAtTimes(c_points, times),
                pim.deskewPointsAtTimes(f_points, times),
                atol=1e-12,
                rtol=0.0,
            )
            translated = pim.deskewPointsAtTimes(
                c_points, times, velocity)
            for column, time in enumerate(times):
                rotation = gtsam.Rot3.Expmap(
                    np.array([0.0, 0.0, yaw_rate * time]))
                for row in (0, 3):
                    expected = rotation.rotate(c_points[row:row + 3, column])
                    expected += velocity * time
                    np.testing.assert_allclose(
                        translated[row:row + 3, column], expected, atol=1e-8)
            with self.assertRaises(TypeError):
                pim.deskewPointsAtTimes(c_points.tolist(), times)

    def test_deskew_validation(self):
        """Deskew rejects invalid shapes, time counts, and interval times."""
        _, duration, (pim, _) = self._deskew_pims()
        self.assertEqual((0, 3), pim.deskewPoints(np.empty((0, 3))).shape)
        with self.assertRaises(ValueError):
            pim.deskewPoints(np.zeros((4, 2)))
        with self.assertRaises(ValueError):
            pim.deskewPointsAtTimes(np.zeros((3, 2)), np.zeros(1))
        with self.assertRaises(IndexError):
            pim.deskewPointsAtTimes(
                np.zeros((3, 1)), np.array([-1e-6]))
        with self.assertRaises(IndexError):
            pim.deskewPointsAtTimes(
                np.zeros((3, 1)), np.array([duration + 1e-6]))

    @staticmethod
    def _batch_pims():
        """Create factories for every wrapped standard and combined PIM
        class, each with a nonzero bias estimate."""
        bias = gtsam.imuBias.ConstantBias(np.array([0.01, -0.02, 0.03]),
                                          np.array([0.001, 0.002, -0.001]))
        params = gtsam.PreintegrationParams.MakeSharedD(9.81)
        combined_params = gtsam.PreintegrationCombinedParams.MakeSharedD(9.81)
        standard = ("PreintegratedImuMeasurements",
                    "PreintegratedImuMeasurementsManifold",
                    "PreintegratedImuMeasurementsTangent",
                    "PreintegratedImuMeasurementsLieGroup",
                    "PreintegratedImuMeasurementsG")
        combined = ("PreintegratedCombinedMeasurements",
                    "PreintegratedCombinedMeasurementsManifold",
                    "PreintegratedCombinedMeasurementsLieGroup",
                    "PreintegratedCombinedMeasurementsG")
        return [(name, lambda cls=getattr(gtsam, name), p=p: cls(p, bias))
                for names, p in ((standard, params),
                                 (combined, combined_params))
                for name in names]

    def _assert_bitwise_equal(self, actual, expected):
        """Assert two PIMs are bitwise identical, including predictions."""
        other_bias = gtsam.imuBias.ConstantBias(
            np.array([0.05, 0.0, -0.02]), np.array([0.003, -0.001, 0.002]))
        self.assertEqual(expected.deltaTij(), actual.deltaTij())
        for field in ("deltaPij", "deltaVij", "preintMeasCov"):
            np.testing.assert_array_equal(getattr(actual, field)(),
                                          getattr(expected, field)())
        np.testing.assert_array_equal(actual.deltaRij().matrix(),
                                      expected.deltaRij().matrix())
        # Predicting with another bias also exercises the bias Jacobians.
        expected_state = expected.predict(gtsam.NavState(), other_bias)
        actual_state = actual.predict(gtsam.NavState(), other_bias)
        np.testing.assert_array_equal(actual_state.pose().matrix(),
                                      expected_state.pose().matrix())
        np.testing.assert_array_equal(actual_state.velocity(),
                                      expected_state.velocity())

    def test_integrate_measurements_matches_sample_loop(self):
        """Batch integration of columns equals integrating each sample."""
        rng = np.random.default_rng(7)
        accelerations = np.array([0.3, -0.2, 9.7]) + rng.normal(
            0.0, 0.5, size=(50, 3))
        angular_velocities = rng.normal(0.0, 0.3, size=(50, 3))
        time_steps = rng.uniform(0.004, 0.006, size=50)
        # Column-major, row-major, and every-other-column views of the samples.
        layouts = (
            (accelerations.T, angular_velocities.T),
            (np.ascontiguousarray(accelerations.T),
             np.ascontiguousarray(angular_velocities.T)),
            (np.repeat(accelerations.T, 2, axis=1)[:, ::2],
             np.repeat(angular_velocities.T, 2, axis=1)[:, ::2]),
        )

        for name, create in self._batch_pims():
            with self.subTest(name):
                expected = create()
                for acceleration, angular_velocity, time_step in zip(
                        accelerations, angular_velocities, time_steps):
                    expected.integrateMeasurement(acceleration,
                                                  angular_velocity, time_step)
                # Time steps may be a 1-D array, a row, or a column; the
                # measurements may be strided views.
                for acc, gyro in layouts:
                    for steps in (time_steps, time_steps[np.newaxis, :],
                                  time_steps[:, np.newaxis]):
                        actual = create()
                        actual.integrateMeasurements(acc, gyro, steps)
                        # Bitwise identical, not merely close.
                        self._assert_bitwise_equal(actual, expected)

    def test_integrate_measurements_validation(self):
        """Malformed batches raise before integrating any column: wrong shapes
        with ValueError, non-float64 arrays with TypeError, and time steps that
        are not positive and finite with RuntimeError, like
        integrateMeasurement for dt <= 0."""
        accelerations = np.tile([[0.0], [0.0], [9.81]], (1, 2))
        angular_velocities = np.zeros((3, 2))
        time_steps = np.full(2, 0.01)
        wrong_shapes = (
            # Four time steps for four samples: only the shape is wrong.
            (np.zeros((3, 4)), np.zeros((3, 4)), np.full((2, 2), 0.01)),
            (accelerations, angular_velocities, np.full(3, 0.01)),
            (np.zeros((4, 2)), angular_velocities, time_steps),
            (accelerations, np.zeros((4, 2)), time_steps),
            (np.zeros((3, 3)), angular_velocities, time_steps),
            (accelerations, np.zeros((3, 3)), time_steps),
        )
        # View arguments are not converted, like those of deskewPoints, so
        # complex or integer arrays are rejected instead of being copied.
        wrong_types = (
            (accelerations.astype(complex), angular_velocities, time_steps),
            (accelerations, angular_velocities.astype(int), time_steps),
            (accelerations, angular_velocities, time_steps + 0.01j),
        )
        bad_time_steps = (np.array([0.01, 0.0]), np.array([0.01, -0.01]),
                          np.array([0.01, np.nan]), np.array([0.01, np.inf]),
                          np.array([0.01, -np.inf]))
        for name, create in self._batch_pims():
            with self.subTest(name):
                pim = create()
                for batch in wrong_shapes:
                    with self.assertRaises(ValueError):
                        pim.integrateMeasurements(*batch)
                for batch in wrong_types:
                    with self.assertRaises(TypeError):
                        pim.integrateMeasurements(*batch)
                for steps in bad_time_steps:
                    with self.assertRaises(RuntimeError):
                        pim.integrateMeasurements(accelerations,
                                                  angular_velocities, steps)
                self.assertEqual(0.0, pim.deltaTij())

    def test_integrate_measurements_infinity_keeps_estimate(self):
        """An infinite time step after a valid one raises without changing an
        estimate that already holds measurements."""
        accelerations = np.tile([[0.1], [0.0], [9.81]], (1, 2))
        angular_velocities = np.tile([[0.0], [0.0], [0.1]], (1, 2))
        for name, create in self._batch_pims():
            with self.subTest(name):
                pim = create()
                pim.integrateMeasurements(accelerations, angular_velocities,
                                          np.full(2, 0.01))
                expected = create()
                expected.integrateMeasurements(accelerations,
                                               angular_velocities,
                                               np.full(2, 0.01))
                with self.assertRaises(RuntimeError):
                    pim.integrateMeasurements(accelerations,
                                              angular_velocities,
                                              np.array([0.01, np.inf]))
                self._assert_bitwise_equal(pim, expected)

    def test_integrate_measurements_empty_batch(self):
        """An empty batch leaves the measurements unchanged."""
        for name, create in self._batch_pims():
            with self.subTest(name):
                pim = create()
                pim.integrateMeasurements(np.zeros((3, 0)), np.zeros((3, 0)),
                                          np.zeros(0))
                self.assertEqual(0.0, pim.deltaTij())


if __name__ == "__main__":
    unittest.main()
