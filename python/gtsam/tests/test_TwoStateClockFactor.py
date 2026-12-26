"""
GTSAM Copyright 2010-2026, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved

See LICENSE for the license information

TwoStateClockFactor / TwoStateClockFactorScalar python binding unit tests.
"""
import math
import pickle
import unittest

import numpy as np

import gtsam
from gtsam.symbol_shorthand import B, C, D
from gtsam.utils.test_case import GtsamTestCase


class TestTwoStateClockFactor(GtsamTestCase):
    """Tests Python bindings for TwoStateClockFactor and TwoStateClockFactorScalar."""

    def test_residual_and_dt(self):
        model = gtsam.noiseModel.Unit.Create(2)
        dt = 2.0
        vector_factor = gtsam.TwoStateClockFactor(C(0), C(1), dt, model)
        scalar_factor = gtsam.TwoStateClockFactorScalar(
            B(0), D(0), B(1), D(1), dt, model)

        self.assertAlmostEqual(vector_factor.dt(), dt, places=15)
        self.assertAlmostEqual(scalar_factor.dt(), dt, places=15)

        previous = np.array([1e-6, 3e-9])
        current = np.array([1.007e-6, 5e-9])
        expected = np.array([1e-9, 2e-9])
        np.testing.assert_allclose(
            vector_factor.evaluateError(previous, current),
            expected,
            rtol=0.0,
            atol=1e-20,
        )
        np.testing.assert_allclose(
            scalar_factor.evaluateError(
                previous[0], previous[1], current[0], current[1]),
            expected,
            rtol=0.0,
            atol=1e-20,
        )

    def test_spectral_and_allan_covariance(self):
        dt = 2.0
        bias_density = 1e-19
        drift_density = 4e-19
        vector_factor = gtsam.TwoStateClockFactor(
            C(0), C(1), dt, bias_density, drift_density)
        scalar_factor = gtsam.TwoStateClockFactorScalar.FromAllan(
            B(0), D(0), B(1), D(1), dt, 2.0 * bias_density,
            drift_density / (2.0 * math.pi * math.pi))

        expected = np.array([
            [bias_density * dt + drift_density * dt**3 / 3.0,
             0.5 * drift_density * dt**2],
            [0.5 * drift_density * dt**2, drift_density * dt],
        ])
        for factor in (vector_factor, scalar_factor):
            np.testing.assert_allclose(
                factor.noiseModel().covariance() / 1e-19,
                expected / 1e-19,
                rtol=1e-12,
                atol=1e-12,
            )

    def test_weighted_error_through_values(self):
        dt = 2.0
        bias_density = 1e-19
        drift_density = 4e-19
        vector_factor = gtsam.TwoStateClockFactor(
            C(0), C(1), dt, bias_density, drift_density)
        scalar_factor = gtsam.TwoStateClockFactorScalar.FromAllan(
            B(0), D(0), B(1), D(1), dt, 2.0 * bias_density,
            drift_density / (2.0 * math.pi * math.pi))

        previous = np.array([1e-6, 3e-9])
        residual = np.array([1e-9, -2e-9])
        current = np.array([
            previous[0] + dt * previous[1] + residual[0],
            previous[1] + residual[1],
        ])
        values = gtsam.Values()
        values.insert(C(0), previous)
        values.insert(C(1), current)
        values.insertDouble(B(0), float(previous[0]))
        values.insertDouble(D(0), float(previous[1]))
        values.insertDouble(B(1), float(current[0]))
        values.insertDouble(D(1), float(current[1]))

        expected_twice_error = 170.0 / 7.0
        for factor in (vector_factor, scalar_factor):
            self.assertAlmostEqual(
                2.0 * factor.error(values), expected_twice_error, places=10)

    def test_invalid_inputs_throw(self):
        model = gtsam.noiseModel.Unit.Create(2)
        with self.assertRaises((ValueError, RuntimeError)):
            gtsam.TwoStateClockFactor(C(0), C(0), 1.0, model)
        with self.assertRaises((ValueError, RuntimeError)):
            gtsam.TwoStateClockFactorScalar(
                B(0), D(0), B(1), D(0), 1.0, model)
        for bad_dt in (0.0, -1.0, math.inf, math.nan):
            with self.assertRaises((ValueError, RuntimeError)):
                gtsam.TwoStateClockFactor(C(0), C(1), bad_dt, model)
            with self.assertRaises((ValueError, RuntimeError)):
                gtsam.TwoStateClockFactor.FromAllan(
                    C(0), C(1), bad_dt, 2e-19, 1e-20)
        with self.assertRaises((ValueError, RuntimeError)):
            gtsam.TwoStateClockFactor(C(0), C(1), 1.0, -1e-19, 4e-19)
        with self.assertRaises((ValueError, RuntimeError)):
            gtsam.TwoStateClockFactorScalar(
                B(0), D(0), B(1), D(1), 1.0, 1e-19, 0.0)
        with self.assertRaises((ValueError, RuntimeError)):
            gtsam.TwoStateClockFactor.FromAllan(
                C(0), C(1), 1.0, -2e-19, 1e-20)
        with self.assertRaises((ValueError, RuntimeError)):
            gtsam.TwoStateClockFactorScalar.FromAllan(
                B(0), D(0), B(1), D(1), 1.0, 2e-19, 0.0)

    @unittest.skipUnless(
        hasattr(gtsam.TwoStateClockFactor, "serialize"),
        "Serialization not enabled",
    )
    def test_serialization_and_pickle(self):
        vector_factor = gtsam.TwoStateClockFactor.FromAllan(
            C(0), C(1), 1.5, 2e-19, 1e-20)
        scalar_factor = gtsam.TwoStateClockFactorScalar(
            B(0), D(0), B(1), D(1), 2.0, 1e-19, 4e-19)

        self.assertTrue(
            vector_factor.equals(pickle.loads(pickle.dumps(vector_factor)), 1e-12))
        self.assertTrue(
            scalar_factor.equals(pickle.loads(pickle.dumps(scalar_factor)), 1e-12))

        graph = gtsam.NonlinearFactorGraph()
        graph.add(vector_factor)
        graph.add(scalar_factor)
        restored = gtsam.NonlinearFactorGraph()
        restored.deserialize(graph.serialize())
        self.assertTrue(graph.equals(restored, 1e-12))


if __name__ == "__main__":
    unittest.main()
