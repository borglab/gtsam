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
    def setUp(self):
        self.model = gtsam.noiseModel.Unit.Create(1)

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

        factor = gtsam.DopplerFactor(0, 1, 2, meas_doppler, LAMBDA_L1, SAT_POS,
                                     sat_vel, RCV_POS, dt, sat_clk_drift,
                                     self.model)
        self.assertIsInstance(factor, gtsam.NoiseModelFactor)

        values = gtsam.Values()
        values.insert(0, rcv_vel)
        values.insert(1, bias_prev)
        values.insert(2, bias_curr)
        error = factor.unwhitenedError(values)
        expected = expected_error(sat_vel, rcv_vel, meas_doppler, dt, bias_prev,
                                  bias_curr, sat_clk_drift)
        self.assertAlmostEqual(error[0], expected, places=6)

        # Accessors.
        self.assertAlmostEqual(factor.measuredRangeRate(),
                               -LAMBDA_L1 * meas_doppler, places=9)
        self.assertAlmostEqual(factor.dt(), dt, places=12)
        np.testing.assert_allclose(factor.lineOfSight(),
                                   line_of_sight(SAT_POS, RCV_POS), atol=1e-12)

    def test_common_bias_offset_invariance(self):
        """Doppler observes clock drift, not absolute bias: a common offset on
        both clock-bias states must leave the error unchanged."""
        sat_vel = np.array([-1200.0, 2400.0, 800.0])
        rcv_vel = np.array([0.3, -0.1, 0.05])
        dt = 1.0
        bias_prev = 1.0e-6
        bias_curr = 1.0045e-6

        factor = gtsam.DopplerFactor(0, 1, 2, -1500.0, LAMBDA_L1, SAT_POS,
                                     sat_vel, RCV_POS, dt, 1.2e-9, self.model)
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
        sat_vel = np.array([100.0, 200.0, 300.0])
        with self.assertRaises((ValueError, RuntimeError)):
            gtsam.DopplerFactor(0, 1, 2, 10.0, LAMBDA_L1, SAT_POS, sat_vel,
                                RCV_POS, 0.0, 0.0, self.model)
        with self.assertRaises((ValueError, RuntimeError)):
            gtsam.DopplerFactor(0, 1, 2, 10.0, LAMBDA_L1, SAT_POS, sat_vel,
                                RCV_POS, -1.0, 0.0, self.model)

    def test_equality(self):
        sat_vel = np.array([100.0, 200.0, 300.0])
        factor1 = gtsam.DopplerFactor(0, 1, 2, 10.0, LAMBDA_L1, SAT_POS,
                                      sat_vel, RCV_POS, 1.0, 0.0, self.model)
        factor2 = gtsam.DopplerFactor(0, 1, 2, 10.0, LAMBDA_L1, SAT_POS,
                                      sat_vel, RCV_POS, 1.0, 0.0, self.model)
        factor3 = gtsam.DopplerFactor(0, 1, 2, 99.0, LAMBDA_L1, SAT_POS,
                                      sat_vel, RCV_POS, 1.0, 0.0, self.model)
        factor4 = gtsam.DopplerFactor(0, 1, 2, 10.0, LAMBDA_L1, SAT_POS,
                                      sat_vel, RCV_POS, 0.5, 0.0, self.model)
        self.assertTrue(factor1.equals(factor2, 1e-9))
        self.assertFalse(factor1.equals(factor3, 1e-9))
        self.assertFalse(factor1.equals(factor4, 1e-9))  # differs only in dt
        factor1.print("doppler ")

    @unittest.skipUnless(hasattr(gtsam.DopplerFactor, "serialize"),
                         "Serialization not enabled")
    def test_serialization(self):
        sat_vel = np.array([100.0, 200.0, 300.0])
        factor = gtsam.DopplerFactor(0, 1, 2, 10.0, LAMBDA_L1, SAT_POS, sat_vel,
                                     RCV_POS, 1.0, 0.0, self.model)
        factor.serialize()


class TestDopplerFactorArm(GtsamTestCase):
    def setUp(self):
        self.model = gtsam.noiseModel.Unit.Create(1)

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

        arm = gtsam.DopplerFactorArm(0, 1, 2, 3, meas_doppler, LAMBDA_L1,
                                     SAT_POS, sat_vel, RCV_POS,
                                     gtsam.gnss.LeverArm(lever), dt,
                                     sat_clk_drift, self.model)
        base = gtsam.DopplerFactor(1, 2, 3, meas_doppler, LAMBDA_L1, SAT_POS,
                                   sat_vel, RCV_POS, dt, sat_clk_drift,
                                   self.model)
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
        factor = gtsam.DopplerFactorArm(0, 1, 2, 3, meas_doppler, LAMBDA_L1,
                                        SAT_POS, sat_vel, RCV_POS, arm,
                                        dt, sat_clk_drift, self.model)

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
        factor = gtsam.DopplerFactorArm(0, 1, 2, 3, meas_doppler, LAMBDA_L1,
                                        SAT_POS, sat_vel, RCV_POS, arm,
                                        dt, sat_clk_drift, self.model)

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
        sat_vel = np.array([100.0, 200.0, 300.0])
        lever = np.array([0.5, -0.3, 1.0])
        omega = np.array([0.02, 0.0, 0.1])
        arm = gtsam.gnss.LeverArm(lever, omega)
        with self.assertRaises((ValueError, RuntimeError)):
            gtsam.DopplerFactorArm(0, 1, 2, 3, 10.0, LAMBDA_L1, SAT_POS,
                                   sat_vel, RCV_POS, arm, 0.0, 0.0,
                                   self.model)

    def test_equality(self):
        sat_vel = np.array([100.0, 200.0, 300.0])
        lever = np.array([0.5, -0.3, 1.0])
        omega = np.array([0.02, 0.0, 0.1])
        arm = gtsam.gnss.LeverArm(lever, omega)
        factor1 = gtsam.DopplerFactorArm(0, 1, 2, 3, 10.0, LAMBDA_L1, SAT_POS,
                                         sat_vel, RCV_POS, arm, 1.0,
                                         0.0, self.model)
        factor2 = gtsam.DopplerFactorArm(0, 1, 2, 3, 10.0, LAMBDA_L1, SAT_POS,
                                         sat_vel, RCV_POS, arm, 1.0,
                                         0.0, self.model)
        other = gtsam.gnss.LeverArm(np.array([1.0, 0.0, 0.0]), omega)
        factor3 = gtsam.DopplerFactorArm(0, 1, 2, 3, 10.0, LAMBDA_L1, SAT_POS,
                                         sat_vel, RCV_POS, other, 1.0,
                                         0.0, self.model)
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
        factor = gtsam.DopplerFactorArm(0, 1, 2, 3, 10.0, LAMBDA_L1, SAT_POS,
                                        sat_vel, RCV_POS, arm, 1.0, 0.0,
                                        self.model)
        factor.serialize()

    def test_batched_matches_multiple_scalar_factors_with_huber(self):
        dt = 0.5
        sats = [
            (-1500.0, SAT_POS, np.array([-1200.0, 2400.0, 800.0]), 1.2e-9, 0.05),
            (850.0, np.array([-2.1e7, 1.1e7, 1.4e7]),
             np.array([1800.0, -900.0, 1500.0]), -0.8e-9, 0.08),
            (-420.0, np.array([-1.5e7, 2.1e7, 0.8e7]),
             np.array([-600.0, -2100.0, 1200.0]), 2.1e-9, 0.04),
        ]
        huber = gtsam.noiseModel.mEstimator.Huber.Create(1.345)
        batched_add = gtsam.DopplerFactor(0, 1, 2, dt, robust=huber)
        meas_list = []
        indiv_graph = gtsam.NonlinearFactorGraph()
        for doppler, sat_pos, sat_vel, sat_drift, sigma in sats:
            meas = gtsam.gnss.ObservationRangeRate(
                gtsam.gnss.RangeRate(sat_pos, sat_vel, sat_drift, RCV_POS), -LAMBDA_L1 * doppler, sigma)
            batched_add.add(meas)
            meas_list.append(meas)
            model = gtsam.noiseModel.Robust.Create(
                huber, gtsam.noiseModel.Diagonal.Sigmas(np.array([sigma])))
            indiv_graph.add(
                gtsam.DopplerFactor(0, 1, 2, doppler, LAMBDA_L1, sat_pos,
                                    sat_vel, RCV_POS, dt, sat_drift, model))

        batched_vec = gtsam.DopplerFactor(0, 1, 2, dt, meas_list, huber)
        self.assertEqual(batched_add.size(), 3)
        self.assertEqual(batched_add.dim(), len(sats))
        self.assertTrue(batched_add.equals(batched_vec, 1e-12))

        values = gtsam.Values()
        values.insert(0, np.array([2.5, -1.2, 0.4]))
        values.insert(1, 1.0e-6)
        values.insert(2, 1.0e-6 + 4.5e-9 * dt)
        self.assertAlmostEqual(
            batched_vec.error(values), indiv_graph.error(values), places=9)

    def test_arm_batched_matches_multiple_scalar_factors(self):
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
        meas_list = [
            gtsam.gnss.ObservationRangeRate(
                gtsam.gnss.RangeRate(sat_pos, sat_vel, sat_drift, RCV_POS), -LAMBDA_L1 * doppler, sigma)
            for doppler, sat_pos, sat_vel, sat_drift, sigma in sats
        ]
        arm = gtsam.gnss.LeverArm(lever, omega, ecef_T_nav)
        batched = gtsam.DopplerFactorArm(0, 1, 2, 3, arm, dt, meas_list)
        indiv_graph = gtsam.NonlinearFactorGraph()
        for doppler, sat_pos, sat_vel, sat_drift, sigma in sats:
            model = gtsam.noiseModel.Diagonal.Sigmas(np.array([sigma]))
            indiv_graph.add(
                gtsam.DopplerFactorArm(0, 1, 2, 3, doppler, LAMBDA_L1, sat_pos,
                                       sat_vel, RCV_POS, arm, dt, sat_drift, model))

        values = gtsam.Values()
        values.insert(0, nav_pose)
        values.insert(1, np.array([5.0, -2.0, 0.3]))
        values.insert(2, 1.0e-6)
        values.insert(3, 1.0e-6 + 3.0e-9 * dt)
        self.assertEqual(batched.size(), 4)
        self.assertEqual(batched.dim(), len(sats))
        self.assertAlmostEqual(
            batched.error(values), indiv_graph.error(values), places=9)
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

    def _factor(self):
        return gtsam.SingleDifferenceDopplerFactor(
            0, -1400.0, -1500.0, LAMBDA, LAMBDA, SAT_POS_REF,
            SAT_VEL_REF, SAT_POS_TARGET, SAT_VEL_TARGET, RECEIVER_POS, 0.8e-9,
            1.2e-9, gtsam.noiseModel.Isotropic.Sigma(1, SIGMA))

    def test_error_at_rest(self):
        """With zero velocity the error is the offset alone."""
        factor = self._factor()
        values = gtsam.Values()
        values.insert(0, np.zeros(3))
        expected = 0.5 * (factor.offset() / SIGMA) ** 2
        self.assertAlmostEqual(factor.error(values), expected, places=6)

    def test_arm_reduces_without_rotation(self):
        """An identity pose and zero angular rate match the plain factor."""
        plain = self._factor()
        arm = gtsam.SingleDifferenceDopplerFactorArm(
            1, 0, -1400.0, -1500.0, LAMBDA, LAMBDA, SAT_POS_REF,
            SAT_VEL_REF, SAT_POS_TARGET, SAT_VEL_TARGET, RECEIVER_POS,
            gtsam.gnss.LeverArm(np.array([0.5, 0.1, -0.3])), 0.8e-9, 1.2e-9,
            gtsam.noiseModel.Isotropic.Sigma(1, SIGMA))

        plain_values = gtsam.Values()
        plain_values.insert(0, np.zeros(3))
        arm_values = gtsam.Values()
        arm_values.insert(1, gtsam.Pose3())
        arm_values.insert(0, np.zeros(3))
        self.assertAlmostEqual(plain.error(plain_values), arm.error(arm_values),
                               places=9)

    def test_arm_nav_constructs(self):
        """The ecef_T_nav constructor and error are usable from Python."""
        ecef_t_nav = gtsam.Pose3(gtsam.Rot3.Ypr(0.3, -0.2, 0.5),
                                 gtsam.Point3(1, 2, 3))
        factor = gtsam.SingleDifferenceDopplerFactorArm(
            1, 0, -1400.0, -1500.0, LAMBDA, LAMBDA, SAT_POS_REF,
            SAT_VEL_REF, SAT_POS_TARGET, SAT_VEL_TARGET, RECEIVER_POS,
            gtsam.gnss.LeverArm(np.array([0.5, 0.1, -0.3]),
                                np.array([0.01, -0.02, 0.05]), ecef_t_nav),
            0.8e-9, 1.2e-9,
            gtsam.noiseModel.Isotropic.Sigma(1, SIGMA))
        values = gtsam.Values()
        values.insert(1, gtsam.Pose3(gtsam.Rot3.Ypr(0.1, -0.2, 0.3),
                                     gtsam.Point3(1, 2, 3)))
        values.insert(0, np.array([0.3, -0.1, 0.05]))
        self.assertGreater(factor.error(values), 0.0)
        transform = factor.arm().ecef_T_nav
        del factor
        self.assertTrue(transform.equals(ecef_t_nav, 1e-12))

    def test_composed_pair(self):
        """The signed observation and propagated sigma match the scalar factor."""
        ref = (SAT_POS_REF, SAT_VEL_REF, 0.8e-9)
        target = (SAT_POS_TARGET, SAT_VEL_TARGET, 1.2e-9)
        reference = gtsam.gnss.RangeRate(*ref, RECEIVER_POS)
        target_rate = gtsam.gnss.RangeRate(*target, RECEIVER_POS)
        measured = -LAMBDA * -1400.0 - (-LAMBDA * -1500.0)
        sigma = np.hypot(0.04, 0.03)
        model = gtsam.gnss.InterSatRangeRate(reference, target_rate)
        pair = gtsam.gnss.ObservationInterSatRangeRate(model, measured, sigma)
        self.assertIsInstance(pair.model, type(model))
        self.assertEqual(gtsam.gnss.ObservationInterSatRangeRate(model, measured).sigma, 1.0)
        self.assertTrue(gtsam.SingleDifferenceDopplerFactor(0, [pair]).equals(
            self._factor(), 1e-12))
        with self.assertRaises(TypeError):
            gtsam.gnss.InterSatRangeRate(*ref, *target, RECEIVER_POS)
        with self.assertRaises(TypeError):
            gtsam.gnss.InterSatRangeRate(reference, *target, RECEIVER_POS)

    def test_reference_minus_target(self):
        """Check the signed residual with unequal wavelengths."""
        origin = np.zeros(3)
        ref = np.array([0., 0., 10.])
        target = np.array([10., 0., 0.])
        velocity = np.array([1., 0., 3.])
        noise = gtsam.noiseModel.Isotropic.Sigma(1, 1.0)
        factor = gtsam.SingleDifferenceDopplerFactor(
            0, 2., 3., 0.5, 0.25, ref, origin, target, origin, origin, 0., 0., noise)
        # Reference prediction -3, target -1, measured difference -1 - (-0.75).
        values = gtsam.Values()
        values.insert(0, velocity)
        self.assertAlmostEqual(factor.unwhitenedError(values)[0], -1.75)

    def test_batched_matches_multiple_scalar_factors_with_huber(self):
        """Batched SingleDifferenceDopplerFactor matches scalar factors."""
        pairs = [
            (-1400.0, -1500.0, LAMBDA, LAMBDA, SAT_POS_REF, SAT_VEL_REF,
             SAT_POS_TARGET, SAT_VEL_TARGET, 0.8e-9, 1.2e-9, 0.05),
            (-1400.0, -900.0, LAMBDA, LAMBDA, SAT_POS_REF, SAT_VEL_REF,
             np.array([-1.5e7, 2.1e7, 0.8e7]),
             np.array([-600.0, -2100.0, 1200.0]),
             0.8e-9, 2.1e-9, 0.08),
        ]
        huber = gtsam.noiseModel.mEstimator.Huber.Create(1.345)
        batched_add = gtsam.SingleDifferenceDopplerFactor(0, robust=huber)
        meas_list = []
        indiv_graph = gtsam.NonlinearFactorGraph()
        for (d_r, d_t, l_r, l_t, p_r, v_r, p_t, v_t, c_r, c_t, sigma) in pairs:
            meas = gtsam.gnss.ObservationInterSatRangeRate(
                gtsam.gnss.InterSatRangeRate(gtsam.gnss.RangeRate(p_r, v_r, c_r, RECEIVER_POS), gtsam.gnss.RangeRate(p_t, v_t, c_t, RECEIVER_POS)),
                -l_r * d_r - (-l_t * d_t), sigma)
            batched_add.add(meas)
            meas_list.append(meas)
            model = gtsam.noiseModel.Robust.Create(
                huber, gtsam.noiseModel.Diagonal.Sigmas(np.array([sigma])))
            indiv_graph.add(
                gtsam.SingleDifferenceDopplerFactor(
                    0, d_r, d_t, l_r, l_t, p_r, v_r, p_t, v_t, RECEIVER_POS,
                    c_r, c_t, model))

        batched_vec = gtsam.SingleDifferenceDopplerFactor(0, meas_list, huber)
        self.assertEqual(batched_add.size(), 1)
        self.assertEqual(batched_add.dim(), len(pairs))
        self.assertTrue(batched_add.equals(batched_vec, 1e-12))

        values = gtsam.Values()
        values.insert(0, np.array([2.5, -1.2, 0.4]))
        self.assertAlmostEqual(
            batched_vec.error(values), indiv_graph.error(values), places=9)

    def test_arm_batched_matches_multiple_scalar_factors(self):
        """Batched SingleDifferenceDopplerFactorArm matches scalar factors."""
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
        meas_list = [
            gtsam.gnss.ObservationInterSatRangeRate(
                gtsam.gnss.InterSatRangeRate(gtsam.gnss.RangeRate(p_r, v_r, c_r, RECEIVER_POS), gtsam.gnss.RangeRate(p_t, v_t, c_t, RECEIVER_POS)),
                -l_r * d_r - (-l_t * d_t), sigma)
            for (d_r, d_t, l_r, l_t, p_r, v_r, p_t, v_t, c_r, c_t, sigma) in
            pairs
        ]
        arm = gtsam.gnss.LeverArm(lever, omega, ecef_t_nav)
        batched = gtsam.SingleDifferenceDopplerFactorArm(1, 0, arm, meas_list)
        indiv_graph = gtsam.NonlinearFactorGraph()
        for (d_r, d_t, l_r, l_t, p_r, v_r, p_t, v_t, c_r, c_t, sigma) in pairs:
            model = gtsam.noiseModel.Diagonal.Sigmas(np.array([sigma]))
            indiv_graph.add(
                gtsam.SingleDifferenceDopplerFactorArm(
                    1, 0, d_r, d_t, l_r, l_t, p_r, v_r, p_t, v_t, RECEIVER_POS,
                    arm, c_r, c_t, model))

        values = gtsam.Values()
        values.insert(1, nav_pose)
        values.insert(0, np.array([5.0, -2.0, 0.3]))
        self.assertEqual(batched.size(), 2)
        self.assertEqual(batched.dim(), len(pairs))
        self.assertAlmostEqual(
            batched.error(values), indiv_graph.error(values), places=9)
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
