"""
GTSAM Copyright 2010-2026, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved

See LICENSE for the license information

Python tests for the Galilean equivariant filter (Delama et al., RSS 2026):
GNSS-aided INS with an unknown GNSS delay.
Author: Moses Adewolu
"""
import math
import unittest

import numpy as np

import gtsam
from gtsam.utils.test_case import GtsamTestCase
from gtsam_unstable import galilean as gal

GRAVITY = np.array([0.0, 0.0, -9.81])
AT_REST = np.array([0.0, 0.0, 9.81])  # specific force at rest


def strapdown(T, w, gN, dt):
    """Exact discrete dynamics (eq. 25) with zero bias:
    F+ = exp(-gN dt) F exp(w dt)."""
    return gtsam.Gal3.Expmap(-gN * dt) * T * gtsam.Gal3.Expmap(w * dt)


def simulate(true_delay, duration, params=None, seed=9):
    """Circular flight with a vertical wave: 200 Hz IMU, 20 Hz GNSS delayed by
    true_delay. The filter starts from delay 0 with wrong pose and velocity.
    Returns (filter, final truth, rejected count)."""
    dt, sigma_gyr, sigma_acc, sigma_gnss = 0.005, 1e-3, 1e-2, 0.02
    rng = np.random.default_rng(seed)
    p = params if params is not None else gal.GalileanFilterParams()
    p.gravity = GRAVITY
    p.antennaLever = np.array([0.0, 0.1, -0.05])
    p.gyroNoiseDensity = sigma_gyr * math.sqrt(dt)
    p.accelNoiseDensity = sigma_acc * math.sqrt(dt)
    p.gyroBiasRandomWalk = 1e-4
    p.accelBiasRandomWalk = 3e-4
    p.bufferWindow = max(0.6, true_delay + 0.2)

    gN = gal.EarthInput(GRAVITY, np.zeros(3))
    radius, rate = 10.0, 0.5
    T = gtsam.Gal3(gtsam.Rot3(), np.array([radius, 0, 0]),
                   np.array([0, radius * rate, 1.0]), 0.0)
    truth, inputs = [T], []

    P0 = np.diag(np.r_[[0.05**2] * 3, [0.25] * 3, [1.0] * 3,
                       max(0.15, true_delay)**2, [1e-6] * 3, [1e-4] * 3,
                       [1e-8] * 4])
    f = gal.GalileanFilter(
        p,
        gtsam.Gal3(gtsam.Rot3.RzRyRx(0.02, -0.02, 0.03),
                   np.array([radius + 0.5, -0.4, 0.3]),
                   np.array([0.2, radius * rate - 0.3, 1.1]), 0.0),
        0.0, np.zeros(10), P0)

    def truth_at(s):  # exact under zero-order hold
        k = int(math.floor(s / dt + 1e-9))
        return strapdown(truth[k], inputs[k], gN, s - k * dt)

    rejected = 0
    for k in range(int(duration / dt)):
        t = k * dt
        acc_world = np.array([-radius * rate**2 * math.cos(rate * t),
                              -radius * rate**2 * math.sin(rate * t),
                              -2.0 * math.sin(2.0 * t)])
        omega = np.array([0.4 * math.sin(0.9 * t), 0.3 * math.cos(0.6 * t),
                          0.2 + 0.2 * math.sin(0.3 * t)])
        imu = gal.IMUInput(omega, T.rotation().unrotate(acc_world - GRAVITY), t)
        inputs.append(imu.extended())
        T = strapdown(T, inputs[-1], gN, dt)
        truth.append(T)

        f.predict(gal.IMUInput(imu.gyr + sigma_gyr * rng.standard_normal(3),
                               imu.acc + sigma_acc * rng.standard_normal(3)),
                  dt)
        now = (k + 1) * dt
        if (k + 1) % 10 == 0 and now > true_delay + dt:
            Td = truth_at(now - true_delay)
            y = (Td.rotation().rotate(p.antennaLever) + Td.translation() +
                 sigma_gnss * rng.standard_normal(3))
            if not f.update(gal.GnssMeasurement(
                    y, np.eye(3) * sigma_gnss**2, now)):
                rejected += 1
    return f, T, rejected


def exercised_filter(seed=7, steps=120):
    """Filter driven by random IMU so the estimate is non-trivial."""
    rng = np.random.default_rng(seed)
    p = gal.GalileanFilterParams()
    p.gravity = GRAVITY
    f = gal.GalileanFilter(
        p, gtsam.Gal3(gtsam.Rot3.RzRyRx(0.1, -0.2, 0.7), np.array([1, 2, 3.0]),
                      np.array([4, -1, 0.5]), 0.0),
        0.083, np.zeros(10), np.eye(20) * 0.01)
    for _ in range(steps):
        f.predict(gal.IMUInput(0.3 * rng.standard_normal(3),
                               AT_REST + rng.standard_normal(3)), 0.005)
    return f


class TestGal3GnssEqFTypes(GtsamTestCase):
    """Wrapped helper types."""

    def test_imu_extended(self):
        imu = gal.IMUInput(np.array([1, 2, 3.0]), np.array([4, 5, 6.0]), 0.5)
        np.testing.assert_allclose(imu.extended(),
                                   [1, 2, 3, 4, 5, 6, 0, 0, 0, 1])
        self.assertEqual(imu.stamp, 0.5)

    def test_earth_input(self):
        gN = gal.EarthInput(GRAVITY, np.array([1e-4, 0, 0]))
        np.testing.assert_allclose(gN, [1e-4, 0, 0, 0, 0, 9.81, 0, 0, 0, 1])

    def test_params_matrices(self):
        p = gal.GalileanFilterParams()
        p.gyroNoiseDensity = 2.0
        p.delayProcessVariance = 0.5
        p.initialDelaySigma = 0.3
        self.assertEqual(p.inputNoise().shape, (20, 20))
        self.assertAlmostEqual(p.inputNoise()[0, 0], 4.0)
        self.assertAlmostEqual(p.stateProcessNoise()[9, 9], 0.5)
        self.assertAlmostEqual(p.initialCovariance()[9, 9], 0.09)

    def test_upsilon_buffer_extrapolates_at_both_ends(self):
        """Outside its history the buffer holds the end input (review fix):
        Upsilon is continuous in delta instead of clamped."""
        rng = np.random.default_rng(3)
        buf = gal.UpsilonBuffer(1.0)
        ws = [rng.standard_normal(10) * 0.5 for _ in range(20)]
        for w in ws:
            buf.push(w, 0.01)
        span = buf.span()
        self.assertAlmostEqual(span, 0.2)
        self.gtsamAssertEquals(buf.at(0.0), gtsam.Gal3(), 1e-12)
        # delta < 0: last input held past "now".
        self.gtsamAssertEquals(buf.at(-0.05),
                               gtsam.Gal3.Expmap(ws[-1] * -0.05), 1e-12)
        # delta > span: first input held before the history.
        self.gtsamAssertEquals(
            buf.at(span + 0.1),
            gtsam.Gal3.Expmap(ws[0] * 0.1) * buf.at(span), 1e-12)
        # Continuity at both ends.
        for edge in (0.0, span):
            lo, hi = buf.at(edge - 1e-7), buf.at(edge + 1e-7)
            self.assertLess(np.linalg.norm(lo.localCoordinates(hi)), 1e-5)


class TestGal3GnssEqF(GtsamTestCase):
    """GalileanFilter behaviour."""

    def test_guards_before_initialization(self):
        f = gal.GalileanFilter(gal.GalileanFilterParams())
        self.assertFalse(f.isInitialized())
        f.predict(gal.IMUInput(np.ones(3), np.ones(3)), 0.01)
        self.assertTrue(f.buffer().empty())
        self.assertFalse(f.update(gal.GnssMeasurement(np.ones(3), np.eye(3))))

    def test_initialize_from_imu(self):
        p = gal.GalileanFilterParams()
        p.initialDelay = 0.05
        f = gal.GalileanFilter(p)
        acc = gtsam.Rot3.RzRyRx(0.3, -0.2, 0.0).unrotate(AT_REST)
        f.initializeFromIMU(gal.IMUInput(np.zeros(3), acc))
        self.assertTrue(f.isInitialized())
        np.testing.assert_allclose(f.attitude().rotate(acc), AT_REST,
                                   atol=1e-9)
        self.assertAlmostEqual(f.delay(), 0.05)
        np.testing.assert_allclose(f.errorCovariance(), p.initialCovariance())

    def test_initialize_from_nav_state(self):
        p = gal.GalileanFilterParams()
        p.initialDelay = 0.1
        f = gal.GalileanFilter(p)
        T0 = gtsam.Gal3(gtsam.Rot3.Yaw(0.4), np.array([1, 2, 3.0]),
                        np.array([4, 5, 6.0]), 0.0)
        b = np.zeros(10)
        b[:3] = [0.01, -0.02, 0.03]
        f.initialize(T0, b)
        self.gtsamAssertEquals(f.navState(), T0, 1e-9)
        self.assertAlmostEqual(f.delay(), 0.1)
        np.testing.assert_allclose(f.gyroBias(), b[:3])

    def test_nav_state_consistency(self):
        """T(t - delta) Upsilon(delta) = Gamma(delta) T(t)."""
        f = exercised_filter()
        self.assertAlmostEqual(f.navState().time(), 0.0, places=9)
        self.gtsamAssertEquals(
            f.Gamma(f.delay()) * f.navState(),
            f.delayedNavState() * f.buffer().at(f.delay()), 1e-9)

    def test_rejects_invalid_covariance(self):
        f = exercised_filter()
        bad = np.eye(3)
        bad[0, 0] = -1.0
        with self.assertRaises(ValueError):
            f.update(gal.GnssMeasurement(np.ones(3), bad))

    def test_rejects_nonfinite_gnss(self):
        """Review fix: NaN/inf positions change nothing."""
        f = exercised_filter()
        pos, P = f.position(), np.array(f.errorCovariance())
        for bad in ([math.nan, 0, 0], [0, math.inf, 0], [0, 0, -math.inf]):
            self.assertFalse(f.update(gal.GnssMeasurement(np.array(bad),
                                                          np.eye(3))))
        self.assertEqual(f.acceptedUpdates(), 0)
        self.assertEqual(f.consecutiveRejections(), 0)
        self.assertEqual(f.lastNis(), 0.0)
        np.testing.assert_array_equal(f.position(), pos)
        np.testing.assert_array_equal(f.errorCovariance(), P)

    def test_ignores_nonfinite_imu(self):
        """Review fix: NaN/inf dt or IMU samples change nothing."""
        f = exercised_filter()
        pos, P = f.position(), np.array(f.errorCovariance())
        size, span = f.buffer().size(), f.buffer().span()
        good = gal.IMUInput(np.array([0.1, 0, 0]), AT_REST)
        for dt in (math.nan, math.inf, -math.inf, 0.0, -0.01):
            f.predict(good, dt)
        f.predict(gal.IMUInput(np.array([math.nan, 0, 0]), AT_REST), 0.005)
        f.predict(gal.IMUInput(np.zeros(3), np.array([0, math.inf, 9.81])),
                  0.005)
        np.testing.assert_array_equal(f.position(), pos)
        np.testing.assert_array_equal(f.errorCovariance(), P)
        self.assertEqual(f.buffer().size(), size)
        self.assertEqual(f.buffer().span(), span)
        f.predict(good, 0.005)  # a good sample still propagates
        self.assertTrue(np.all(np.isfinite(f.position())))
        self.assertGreater(f.buffer().span(), span - 1e-12)

    def test_outlier_gate(self):
        p = gal.GalileanFilterParams()
        p.gnssOutlierThreshold = 16.27
        p.gnssGateWarmup = 0
        f = gal.GalileanFilter(p, gtsam.Gal3(), 0.0, np.zeros(10),
                               np.eye(20) * 0.01)
        for _ in range(20):
            f.predict(gal.IMUInput(np.zeros(3), AT_REST), 0.005)
        pos = f.position()
        self.assertFalse(f.update(gal.GnssMeasurement(np.array([100, 0, 0.]),
                                                      np.eye(3) * 0.01)))
        self.assertGreater(f.lastNis(), 16.27)
        np.testing.assert_array_equal(f.position(), pos)
        self.assertTrue(f.update(gal.GnssMeasurement(np.array([0.05, 0, 0.]),
                                                     np.eye(3) * 0.01)))

    def test_measurement_matrix_shape(self):
        C = exercised_filter().measurementMatrixC()
        self.assertEqual(C.shape, (3, 20))
        np.testing.assert_array_equal(C[:, 10:], 0.0)  # biases do not enter

    def test_estimates_unknown_delay(self):
        """Closed loop: recovers a 120 ms delay from a zero initial guess."""
        f, T, _ = simulate(0.12, 20.0)
        self.assertAlmostEqual(f.delay(), 0.12, delta=0.005)
        self.assertLess(np.linalg.norm(f.position() - T.translation()), 0.05)
        self.assertLess(np.linalg.norm(f.velocity() - T.velocity()), 0.05)
        self.assertLess(3 * f.delaySigma(), 0.05)


if __name__ == "__main__":
    unittest.main()
