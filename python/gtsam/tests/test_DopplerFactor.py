"""
GTSAM Copyright 2010-2026, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved

See LICENSE for the license information

DopplerFactor / DopplerFactorArm python binding unit tests.
Author: inuex35
"""
import pickle
import unittest

import numpy as np

import gtsam
from gtsam.utils.test_case import GtsamTestCase

# Physical constants, matching gtsam::gnss::C_LIGHT / OMGE and the L1
# wavelength used by the C++ unit tests (gnssTestHelpers.h).
C_LIGHT = 299792458.0
OMGE = 7.2921151467e-5
LAMBDA_L1 = 0.190293672798365

# Sample ECEF geometry shared with the C++ tests.
SAT_POS = np.array([-5824269.46342, -22935011.26952, -12195522.22428])
RCV_POS = np.array([-3961908.12, 3348995.59, 3698211.13])


def line_of_sight(sat_pos, rcv_pos):
    """Unit line-of-sight vector, receiver -> satellite (matches gnss::geometricRange)."""
    dr = sat_pos - rcv_pos
    return dr / np.linalg.norm(dr)


def sagnac_rate(sat_pos, sat_vel, rcv_pos, rcv_vel):
    """Earth-rotation (Sagnac) range-rate term.

    The time derivative of the Sagnac term gnss::geometricRange adds to the range,
    k * (sat.x * rcv.y - sat.y * rcv.x).
    """
    k = OMGE / C_LIGHT
    return k * (sat_vel[0] * rcv_pos[1] + sat_pos[0] * rcv_vel[1] -
                sat_vel[1] * rcv_pos[0] - sat_pos[1] * rcv_vel[0])


def expected_error(sat_vel, rcv_vel, meas_doppler, dt, bias_prev, bias_curr,
                   sat_clk_drift):
    """Independent reference for the Doppler range-rate error at a given state."""
    e = line_of_sight(SAT_POS, RCV_POS)
    drift = (bias_curr - bias_prev) / dt
    range_rate = (e.dot(sat_vel - rcv_vel) +
                  C_LIGHT * (drift - sat_clk_drift) +
                  sagnac_rate(SAT_POS, sat_vel, RCV_POS, rcv_vel))
    meas_range_rate = -LAMBDA_L1 * meas_doppler
    return range_rate - meas_range_rate


class TestDopplerFactor(GtsamTestCase):
    def _make_obs(self, meas_doppler, sat_vel, sat_clk_drift=0.0,
                  sat_pos=SAT_POS, rcv_pos=RCV_POS, wavelength=LAMBDA_L1,
                  sigma=1.0):
        return (
            gtsam.gnss.RangeRate(sat_pos, sat_vel, rcv_pos, sat_clk_drift),
            -wavelength * meas_doppler,
            sigma,
        )

    def test_model(self):
        """unwhitenedError must match an independent range-rate reference."""
        sat_vel = np.array([-1200.0, 2400.0, 800.0])
        rcv_vel = np.array([0.3, -0.1, 0.05])
        meas_doppler = -1500.0
        sat_clk_drift = 1.2e-9
        rcv_clk_drift = 4.5e-9
        dt = 0.2
        bias_prev = 1.0e-6
        bias_curr = bias_prev + rcv_clk_drift * dt

        factor = gtsam.DopplerFactor(0, 1, 2, dt)
        factor.add(*self._make_obs(meas_doppler, sat_vel, sat_clk_drift))
        self.assertIsInstance(factor, gtsam.NoiseModelFactor)

        values = gtsam.Values()
        values.insert(0, rcv_vel)
        values.insert(1, bias_prev)
        values.insert(2, bias_curr)
        error = factor.unwhitenedError(values)
        expected = expected_error(sat_vel, rcv_vel, meas_doppler, dt, bias_prev,
                                  bias_curr, sat_clk_drift)
        self.assertAlmostEqual(error[0], expected, places=6)
        self.assertAlmostEqual(factor.dt(), dt, places=12)

    def test_common_bias_offset_invariance(self):
        """Doppler observes clock drift, not absolute bias: a common offset on
        both clock-bias states must leave the error unchanged."""
        sat_vel = np.array([-1200.0, 2400.0, 800.0])
        rcv_vel = np.array([0.3, -0.1, 0.05])
        dt = 1.0
        bias_prev = 1.0e-6
        bias_curr = 1.0045e-6

        factor = gtsam.DopplerFactor(0, 1, 2, dt)
        factor.add(*self._make_obs(-1500.0, sat_vel, 1.2e-9))
        values = gtsam.Values()
        values.insert(0, rcv_vel)
        values.insert(1, bias_prev)
        values.insert(2, bias_curr)
        e1 = factor.unwhitenedError(values)[0]
        offset = 3.7e-4
        values.update(1, bias_prev + offset)
        values.update(2, bias_curr + offset)
        e2 = factor.unwhitenedError(values)[0]
        self.assertAlmostEqual(e1, e2, places=6)

    def test_invalid_dt_throws(self):
        with self.assertRaises((ValueError, RuntimeError)):
            gtsam.DopplerFactor(0, 1, 2, 0.0)
        with self.assertRaises((ValueError, RuntimeError)):
            gtsam.DopplerFactor(0, 1, 2, -1.0)

    def test_equality(self):
        sat_vel = np.array([100.0, 200.0, 300.0])
        factor1 = gtsam.DopplerFactor(0, 1, 2, 1.0)
        factor1.add(*self._make_obs(10.0, sat_vel))
        factor2 = gtsam.DopplerFactor(0, 1, 2, 1.0)
        factor2.add(*self._make_obs(10.0, sat_vel))
        factor3 = gtsam.DopplerFactor(0, 1, 2, 1.0)
        factor3.add(*self._make_obs(99.0, sat_vel))
        factor4 = gtsam.DopplerFactor(0, 1, 2, 0.5)
        factor4.add(*self._make_obs(10.0, sat_vel))
        self.assertTrue(factor1.equals(factor2, 1e-9))
        self.assertFalse(factor1.equals(factor3, 1e-9))
        self.assertFalse(factor1.equals(factor4, 1e-9))  # differs only in dt
        factor1.print("doppler ")

    @unittest.skipUnless(hasattr(gtsam.DopplerFactor, "serialize"),
                         "Serialization not enabled")
    def test_serialization(self):
        sat_vel = np.array([100.0, 200.0, 300.0])
        factor = gtsam.DopplerFactor(0, 1, 2, 1.0)
        factor.add(*self._make_obs(10.0, sat_vel))
        factor.serialize()


class TestDopplerFactorArm(GtsamTestCase):
    def _make_obs(self, meas_doppler, sat_vel, sat_clk_drift=0.0,
                  sat_pos=SAT_POS, rcv_pos=RCV_POS, wavelength=LAMBDA_L1,
                  sigma=1.0):
        return (
            gtsam.gnss.RangeRate(sat_pos, sat_vel, rcv_pos, sat_clk_drift),
            -wavelength * meas_doppler,
            sigma,
        )

    def test_reduces_to_base_when_no_rotation_rate(self):
        """With omega = 0 the lever velocity vanishes, so the arm factor must
        match DopplerFactor at the same velocity, whatever the attitude is."""
        sat_vel = np.array([-1200.0, 2400.0, 800.0])
        rcv_vel = np.array([0.3, -0.1, 0.05])
        meas_doppler, sat_clk_drift = -1500.0, 1.2e-9
        dt, bias_prev = 0.2, 1.0e-6
        bias_curr = bias_prev + 4.5e-9 * dt
        lever = np.array([0.5, -0.3, 1.0])
        pose = gtsam.Pose3(gtsam.Rot3.RzRyRx(0.3, -0.2, 0.5), RCV_POS)

        obs = self._make_obs(meas_doppler, sat_vel, sat_clk_drift)
        arm = gtsam.DopplerFactorArm(0, 1, 2, 3, gtsam.gnss.LeverArm(lever), dt)
        arm.add(*obs)
        base = gtsam.DopplerFactor(1, 2, 3, dt)
        base.add(*obs)
        values = gtsam.Values()
        values.insert(0, pose)
        values.insert(1, rcv_vel)
        values.insert(2, bias_prev)
        values.insert(3, bias_curr)
        self.assertAlmostEqual(
            base.unwhitenedError(values)[0],
            arm.unwhitenedError(values)[0],
            places=9)

    def test_model(self):
        """Arm factor error must match a reference using the lever-arm antenna
        velocity v_ant = v + R * (omega x lever)."""
        sat_vel = np.array([-1200.0, 2400.0, 800.0])
        rcv_vel = np.array([0.3, -0.1, 0.05])
        meas_doppler, sat_clk_drift, rcv_clk_drift = -1500.0, 1.2e-9, 4.5e-9
        dt, bias_prev = 0.2, 1.0e-6
        bias_curr = bias_prev + rcv_clk_drift * dt
        lever = np.array([0.5, -0.3, 1.0])
        omega = np.array([0.02, -0.05, 0.1])
        pose = gtsam.Pose3(gtsam.Rot3.RzRyRx(0.3, -0.2, 0.5), RCV_POS)

        arm = gtsam.gnss.LeverArm(lever, omega)
        factor = gtsam.DopplerFactorArm(0, 1, 2, 3, arm, dt)
        factor.add(*self._make_obs(meas_doppler, sat_vel, sat_clk_drift))

        v_ant = rcv_vel + pose.rotation().rotate(np.cross(omega, lever))
        e = line_of_sight(SAT_POS, RCV_POS)
        range_rate = (e.dot(sat_vel - v_ant) +
                      C_LIGHT * (rcv_clk_drift - sat_clk_drift) +
                      sagnac_rate(SAT_POS, sat_vel, RCV_POS, v_ant))
        expected = range_rate - (-LAMBDA_L1 * meas_doppler)
        values = gtsam.Values()
        values.insert(0, pose)
        values.insert(1, rcv_vel)
        values.insert(2, bias_prev)
        values.insert(3, bias_curr)
        error = factor.unwhitenedError(values)
        self.assertAlmostEqual(error[0], expected, places=6)
        np.testing.assert_allclose(factor.arm().b, lever, atol=1e-12)
        self.assertIsNone(factor.arm().ecef_T_nav)
        np.testing.assert_allclose(factor.arm().leverVelocity, np.cross(omega, lever))

    def test_nav_frame_overload(self):
        """The ecef_T_nav overload takes a local nav-frame pose, and the
        velocity is then a nav-frame velocity rotated to ECEF by ecef_R_nav."""
        sat_vel = np.array([-1200.0, 2400.0, 800.0])
        nav_vel = np.array([0.3, -0.1, 0.05])  # receiver velocity in nav frame
        meas_doppler, sat_clk_drift, rcv_clk_drift = -1500.0, 1.2e-9, 4.5e-9
        dt, bias_prev = 0.2, 1.0e-6
        bias_curr = bias_prev + rcv_clk_drift * dt
        lever = np.array([0.5, -0.3, 1.0])
        omega = np.array([0.02, -0.05, 0.1])
        ecef_T_nav = gtsam.Pose3(gtsam.Rot3.RzRyRx(0.1, 0.4, -0.7), RCV_POS)
        nav_pose = gtsam.Pose3(gtsam.Rot3.RzRyRx(0.3, -0.2, 0.5), np.zeros(3))

        arm = gtsam.gnss.LeverArm(lever, omega, ecef_T_nav)
        factor = gtsam.DopplerFactorArm(0, 1, 2, 3, arm, dt)
        factor.add(*self._make_obs(meas_doppler, sat_vel, sat_clk_drift))

        self.assertTrue(factor.arm().ecef_T_nav.equals(ecef_T_nav, 1e-12))
        # Antenna velocity in the nav frame, rotated to ECEF by ecef_R_nav.
        v_ant_nav = nav_vel + nav_pose.rotation().rotate(np.cross(omega, lever))
        v_ant = ecef_T_nav.rotation().rotate(v_ant_nav)
        e = line_of_sight(SAT_POS, RCV_POS)
        range_rate = (e.dot(sat_vel - v_ant) +
                      C_LIGHT * (rcv_clk_drift - sat_clk_drift) +
                      sagnac_rate(SAT_POS, sat_vel, RCV_POS, v_ant))
        expected = range_rate - (-LAMBDA_L1 * meas_doppler)
        values = gtsam.Values()
        values.insert(0, nav_pose)
        values.insert(1, nav_vel)
        values.insert(2, bias_prev)
        values.insert(3, bias_curr)
        error = factor.unwhitenedError(values)
        self.assertAlmostEqual(error[0], expected, places=6)

    def test_invalid_dt_throws(self):
        lever = np.array([0.5, -0.3, 1.0])
        omega = np.array([0.02, 0.0, 0.1])
        arm = gtsam.gnss.LeverArm(lever, omega)
        with self.assertRaises((ValueError, RuntimeError)):
            gtsam.DopplerFactorArm(0, 1, 2, 3, arm, 0.0)

    def test_equality(self):
        sat_vel = np.array([100.0, 200.0, 300.0])
        lever = np.array([0.5, -0.3, 1.0])
        omega = np.array([0.02, 0.0, 0.1])
        arm = gtsam.gnss.LeverArm(lever, omega)
        obs = self._make_obs(10.0, sat_vel)
        factor1 = gtsam.DopplerFactorArm(0, 1, 2, 3, arm, 1.0)
        factor1.add(*obs)
        factor2 = gtsam.DopplerFactorArm(0, 1, 2, 3, arm, 1.0)
        factor2.add(*obs)
        other = gtsam.gnss.LeverArm(np.array([1.0, 0.0, 0.0]), omega)
        factor3 = gtsam.DopplerFactorArm(0, 1, 2, 3, other, 1.0)
        factor3.add(*obs)
        self.assertTrue(factor1.equals(factor2, 1e-9))
        self.assertFalse(factor1.equals(factor3, 1e-9))  # differs in lever arm
        factor1.print("dopplerArm ")

    @unittest.skipUnless(hasattr(gtsam.DopplerFactorArm, "serialize"),
                         "Serialization not enabled")
    def test_serialization(self):
        sat_vel = np.array([100.0, 200.0, 300.0])
        lever = np.array([0.5, -0.3, 1.0])
        omega = np.array([0.02, 0.0, 0.1])
        arm = gtsam.gnss.LeverArm(lever, omega)
        factor = gtsam.DopplerFactorArm(0, 1, 2, 3, arm, 1.0)
        factor.add(*self._make_obs(10.0, sat_vel))
        factor.serialize()

    def test_batched_matches_multiple_single_factors_with_huber(self):
        dt = 0.5
        sats = [
            (-1500.0, SAT_POS, np.array([-1200.0, 2400.0, 800.0]), 1.2e-9, 0.05),
            (850.0, np.array([-2.1e7, 1.1e7, 1.4e7]),
             np.array([1800.0, -900.0, 1500.0]), -0.8e-9, 0.08),
            (-420.0, np.array([-1.5e7, 2.1e7, 0.8e7]),
             np.array([-600.0, -2100.0, 1200.0]), 2.1e-9, 0.04),
        ]
        huber = gtsam.noiseModel.mEstimator.Huber.Create(1.345)
        batched = gtsam.DopplerFactor(0, 1, 2, dt, huber)
        indiv_graph = gtsam.NonlinearFactorGraph()
        for doppler, sat_pos, sat_vel, sat_drift, sigma in sats:
            model = gtsam.gnss.RangeRate(sat_pos, sat_vel, RCV_POS, sat_drift)
            measured = -LAMBDA_L1 * doppler
            batched.add(model, measured, sigma)
            single = gtsam.DopplerFactor(0, 1, 2, dt, huber)
            single.add(model, measured, sigma)
            indiv_graph.add(single)

        self.assertEqual(batched.size(), 3)
        self.assertEqual(batched.dim(), len(sats))

        values = gtsam.Values()
        values.insert(0, np.array([2.5, -1.2, 0.4]))
        values.insert(1, 1.0e-6)
        values.insert(2, 1.0e-6 + 4.5e-9 * dt)
        np.testing.assert_allclose(
            batched.error(values), indiv_graph.error(values),
            rtol=1e-13, atol=1e-9, equal_nan=False)

    def test_arm_batched_matches_multiple_single_factors(self):
        dt = 0.25
        lever = np.array([0.5, -0.3, 1.0])
        omega = np.array([0.02, -0.05, 0.1])
        ecef_T_nav = gtsam.Pose3(gtsam.Rot3.RzRyRx(0.1, 0.4, -0.7), RCV_POS)
        nav_pose = gtsam.Pose3(gtsam.Rot3.RzRyRx(0.3, -0.2, 0.5), np.zeros(3))
        sats = [
            (-1500.0, SAT_POS, np.array([-1200.0, 2400.0, 800.0]), 1.2e-9, 0.06),
            (850.0, np.array([-2.1e7, 1.1e7, 1.4e7]),
             np.array([1800.0, -900.0, 1500.0]), -0.8e-9, 0.09),
        ]
        arm = gtsam.gnss.LeverArm(lever, omega, ecef_T_nav)
        batched = gtsam.DopplerFactorArm(0, 1, 2, 3, arm, dt)
        indiv_graph = gtsam.NonlinearFactorGraph()
        for doppler, sat_pos, sat_vel, sat_drift, sigma in sats:
            model = gtsam.gnss.RangeRate(sat_pos, sat_vel, RCV_POS, sat_drift)
            measured = -LAMBDA_L1 * doppler
            batched.add(model, measured, sigma)
            single = gtsam.DopplerFactorArm(0, 1, 2, 3, arm, dt)
            single.add(model, measured, sigma)
            indiv_graph.add(single)

        values = gtsam.Values()
        values.insert(0, nav_pose)
        values.insert(1, np.array([5.0, -2.0, 0.3]))
        values.insert(2, 1.0e-6)
        values.insert(3, 1.0e-6 + 3.0e-9 * dt)
        self.assertEqual(batched.size(), 4)
        self.assertEqual(batched.dim(), len(sats))
        np.testing.assert_allclose(
            batched.error(values), indiv_graph.error(values),
            rtol=1e-13, atol=1e-9, equal_nan=False)
        np.testing.assert_allclose(batched.arm().b, lever, atol=1e-12)


SAT_POS_TARGET = np.array([15524471.18, -6304441.44, 20851474.88])
SAT_POS_REF = np.array([-5824269.46, -22935011.27, -12195522.22])
SAT_VEL_TARGET = np.array([-1200.0, 2400.0, 800.0])
SAT_VEL_REF = np.array([-1300.0, 2500.0, 900.0])
RECEIVER_POS = np.array([-3961900.0, 3349000.0, 3698215.0])
LAMBDA = 0.190293672798365
SIGMA = 0.05


class TestSingleDifferenceDopplerFactor(GtsamTestCase):
    """Calls the wrapped single-difference Doppler factors through Python."""

    def test_projected_common_drift(self):
        arm = gtsam.gnss.LeverArm(np.zeros(3), np.zeros(3))
        mode = gtsam.ClockElimination.Projection
        plain = gtsam.SingleDifferenceDopplerFactor(1, mode)
        mounted = gtsam.SingleDifferenceDopplerFactorArm(0, 1, arm, mode)
        values = gtsam.Values()
        values.insert(0, gtsam.Pose3())
        values.insert(1, np.array([1., 2., 3.]))
        for sign in (-1, 1):
            model = gtsam.gnss.RangeRate(
                sign * SAT_POS, np.zeros(3), RCV_POS, sign * 1e-9)
            plain.add(model, sign * 2., 0.1)
            mounted.add(model, sign * 2. + 7., 0.1)
        with self.assertRaises(ValueError):
            gtsam.SingleDifferenceDopplerFactor(1).add(model, 1.)
        self.assertAlmostEqual(plain.error(values), mounted.error(values))
        if hasattr(plain, "serialize"):
            for factor in (plain, mounted):
                self.assertTrue(factor.equals(pickle.loads(pickle.dumps(factor)), 1e-9))

    def _pair(self, sigma=SIGMA):
        ref = gtsam.gnss.RangeRate(SAT_POS_REF, SAT_VEL_REF, RECEIVER_POS, 0.8e-9)
        tgt = gtsam.gnss.RangeRate(
            SAT_POS_TARGET, SAT_VEL_TARGET, RECEIVER_POS, 1.2e-9)
        measured = -LAMBDA * -1400.0 - (-LAMBDA * -1500.0)
        return (gtsam.gnss.InterSatRangeRate(ref, tgt), measured, sigma)

    def _factor(self):
        factor = gtsam.SingleDifferenceDopplerFactor(0)
        factor.add(*self._pair())
        return factor

    def test_error_at_rest(self):
        """With zero velocity the error is the residual divided by sigma."""
        factor = self._factor()
        values = gtsam.Values()
        values.insert(0, np.zeros(3))
        expected = 0.5 * (factor.unwhitenedError(values)[0] / SIGMA) ** 2
        np.testing.assert_allclose(factor.error(values), expected,
                                   rtol=1e-13, atol=1e-9, equal_nan=False)

    def test_arm_reduces_without_rotation(self):
        """An identity pose and zero angular rate match the plain factor."""
        plain = self._factor()
        arm = gtsam.SingleDifferenceDopplerFactorArm(
            1, 0, gtsam.gnss.LeverArm(np.array([0.5, 0.1, -0.3])))
        arm.add(*self._pair())

        plain_values = gtsam.Values()
        plain_values.insert(0, np.zeros(3))
        arm_values = gtsam.Values()
        arm_values.insert(1, gtsam.Pose3())
        arm_values.insert(0, np.zeros(3))
        np.testing.assert_allclose(plain.error(plain_values), arm.error(arm_values),
                                   rtol=1e-13, atol=1e-9, equal_nan=False)

    def test_arm_nav_constructs(self):
        """The ecef_T_nav constructor and error are usable from Python."""
        ecef_t_nav = gtsam.Pose3(gtsam.Rot3.Ypr(0.3, -0.2, 0.5),
                                 gtsam.Point3(1, 2, 3))
        factor = gtsam.SingleDifferenceDopplerFactorArm(
            1, 0,
            gtsam.gnss.LeverArm(np.array([0.5, 0.1, -0.3]),
                                np.array([0.01, -0.02, 0.05]), ecef_t_nav))
        factor.add(*self._pair())
        values = gtsam.Values()
        values.insert(1, gtsam.Pose3(gtsam.Rot3.Ypr(0.1, -0.2, 0.3),
                                     gtsam.Point3(1, 2, 3)))
        values.insert(0, np.array([0.3, -0.1, 0.05]))
        self.assertGreater(factor.error(values), 0.0)
        transform = factor.arm().ecef_T_nav
        del factor
        self.assertTrue(transform.equals(ecef_t_nav, 1e-12))

    def test_composed_pair(self):
        """The signed observation and propagated sigma construct cleanly."""
        reference = gtsam.gnss.RangeRate(
            SAT_POS_REF, SAT_VEL_REF, RECEIVER_POS, 0.8e-9)
        target_rate = gtsam.gnss.RangeRate(
            SAT_POS_TARGET, SAT_VEL_TARGET, RECEIVER_POS, 1.2e-9)
        measured = -LAMBDA * -1400.0 - (-LAMBDA * -1500.0)
        sigma = np.hypot(0.04, 0.03)
        model = gtsam.gnss.InterSatRangeRate(reference, target_rate)
        self.assertFalse(hasattr(gtsam.gnss, "ObservationInterSatRangeRate"))
        factor = gtsam.SingleDifferenceDopplerFactor(0)
        factor.add(model, measured, sigma)
        self.assertTrue(factor.equals(self._factor(), 1e-12))
        default_sigma = gtsam.SingleDifferenceDopplerFactor(0)
        default_sigma.add(model, measured)
        values = gtsam.Values()
        values.insert(0, np.zeros(3))
        self.assertAlmostEqual(
            default_sigma.whitenedError(values)[0],
            default_sigma.unwhitenedError(values)[0])
        with self.assertRaises(TypeError):
            gtsam.gnss.InterSatRangeRate(
                SAT_POS_REF, SAT_VEL_REF, RECEIVER_POS,
                SAT_POS_TARGET, SAT_VEL_TARGET, RECEIVER_POS)
        with self.assertRaises(TypeError):
            gtsam.gnss.InterSatRangeRate(
                reference, SAT_POS_TARGET, SAT_VEL_TARGET, RECEIVER_POS)

    def test_reference_minus_target(self):
        """Check the signed residual with unequal wavelengths."""
        origin = np.zeros(3)
        ref = np.array([0., 0., 10.])
        target = np.array([10., 0., 0.])
        velocity = np.array([1., 0., 3.])
        factor = gtsam.SingleDifferenceDopplerFactor(0)
        factor.add(
            gtsam.gnss.InterSatRangeRate(
                gtsam.gnss.RangeRate(ref, origin, origin, 0.),
                gtsam.gnss.RangeRate(target, origin, origin, 0.)),
            -0.5 * 2. - (-0.25 * 3.), 1.0)
        # Reference prediction -3, target -1, measured difference -1 - (-0.75).
        values = gtsam.Values()
        values.insert(0, velocity)
        self.assertAlmostEqual(factor.unwhitenedError(values)[0], -1.75)

    def test_batched_matches_multiple_single_factors_with_huber(self):
        """Batched SingleDifferenceDopplerFactor matches single-pair factors."""
        pairs = [
            (-1400.0, -1500.0, LAMBDA, LAMBDA, SAT_POS_REF, SAT_VEL_REF,
             SAT_POS_TARGET, SAT_VEL_TARGET, 0.8e-9, 1.2e-9, 0.05),
            (-1400.0, -900.0, LAMBDA, LAMBDA, SAT_POS_REF, SAT_VEL_REF,
             np.array([-1.5e7, 2.1e7, 0.8e7]),
             np.array([-600.0, -2100.0, 1200.0]),
             0.8e-9, 2.1e-9, 0.08),
        ]
        huber = gtsam.noiseModel.mEstimator.Huber.Create(1.345)
        batched = gtsam.SingleDifferenceDopplerFactor(0, huber)
        indiv_graph = gtsam.NonlinearFactorGraph()
        for (d_r, d_t, l_r, l_t, p_r, v_r, p_t, v_t, c_r, c_t, sigma) in pairs:
            model = gtsam.gnss.InterSatRangeRate(
                gtsam.gnss.RangeRate(p_r, v_r, RECEIVER_POS, c_r),
                gtsam.gnss.RangeRate(p_t, v_t, RECEIVER_POS, c_t))
            measured = -l_r * d_r - (-l_t * d_t)
            batched.add(model, measured, sigma)
            single = gtsam.SingleDifferenceDopplerFactor(0, huber)
            single.add(model, measured, sigma)
            indiv_graph.add(single)

        self.assertEqual(batched.size(), 1)
        self.assertEqual(batched.dim(), len(pairs))

        values = gtsam.Values()
        values.insert(0, np.array([2.5, -1.2, 0.4]))
        np.testing.assert_allclose(
            batched.error(values), indiv_graph.error(values),
            rtol=1e-13, atol=1e-9, equal_nan=False)

    def test_arm_batched_matches_multiple_single_factors(self):
        """Batched SingleDifferenceDopplerFactorArm matches single-pair factors."""
        lever = np.array([0.5, 0.1, -0.3])
        omega = np.array([0.01, -0.02, 0.05])
        ecef_t_nav = gtsam.Pose3(gtsam.Rot3.Ypr(0.3, -0.2, 0.5),
                                 gtsam.Point3(1, 2, 3))
        nav_pose = gtsam.Pose3(gtsam.Rot3.Ypr(0.1, -0.2, 0.3), np.zeros(3))
        pairs = [
            (-1400.0, -1500.0, LAMBDA, LAMBDA, SAT_POS_REF, SAT_VEL_REF,
             SAT_POS_TARGET, SAT_VEL_TARGET, 0.8e-9, 1.2e-9, 0.06),
            (-1400.0, -900.0, LAMBDA, LAMBDA, SAT_POS_REF, SAT_VEL_REF,
             np.array([-1.5e7, 2.1e7, 0.8e7]),
             np.array([-600.0, -2100.0, 1200.0]),
             0.8e-9, 2.1e-9, 0.09),
        ]
        arm = gtsam.gnss.LeverArm(lever, omega, ecef_t_nav)
        batched = gtsam.SingleDifferenceDopplerFactorArm(1, 0, arm)
        indiv_graph = gtsam.NonlinearFactorGraph()
        for (d_r, d_t, l_r, l_t, p_r, v_r, p_t, v_t, c_r, c_t, sigma) in pairs:
            model = gtsam.gnss.InterSatRangeRate(
                gtsam.gnss.RangeRate(p_r, v_r, RECEIVER_POS, c_r),
                gtsam.gnss.RangeRate(p_t, v_t, RECEIVER_POS, c_t))
            measured = -l_r * d_r - (-l_t * d_t)
            batched.add(model, measured, sigma)
            single = gtsam.SingleDifferenceDopplerFactorArm(1, 0, arm)
            single.add(model, measured, sigma)
            indiv_graph.add(single)

        values = gtsam.Values()
        values.insert(1, nav_pose)
        values.insert(0, np.array([5.0, -2.0, 0.3]))
        self.assertEqual(batched.size(), 2)
        self.assertEqual(batched.dim(), len(pairs))
        np.testing.assert_allclose(
            batched.error(values), indiv_graph.error(values),
            rtol=1e-13, atol=1e-9, equal_nan=False)
        np.testing.assert_allclose(batched.arm().b, lever, atol=1e-12)

    @unittest.skipUnless(hasattr(gtsam.SingleDifferenceDopplerFactor, 'serialize'),
                         'Serialization not enabled')
    def test_pickle(self):
        """Pickle round-trip preserves factor equality."""
        factor = self._factor()
        unpickled = pickle.loads(pickle.dumps(factor))
        self.assertTrue(factor.equals(unpickled, 1e-9))


if __name__ == "__main__":
    unittest.main()
