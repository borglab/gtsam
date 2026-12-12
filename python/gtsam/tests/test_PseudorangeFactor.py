"""
GTSAM Copyright 2010-2026, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved

See LICENSE for the license information

PseudorangeFactor python binding unit tests.
Author: Sammy Guo
"""
import unittest

import numpy as np

import gtsam
from gtsam.utils.test_case import GtsamTestCase


class TestPseudorangeFactor(GtsamTestCase):
    def test_singularity(self):
        pos = np.zeros(3)
        values = gtsam.Values()
        values.insert(0, pos)
        values.insert(1, 0.0)

        model = gtsam.noiseModel.Unit.Create(1)
        factor = gtsam.PseudorangeFactor(0, 1, 0.0, pos, 0.0, model)
        self.assertEqual(factor.error(values), 0)
        # test print:
        factor.print("factor")

    def test_errors(self):
        sat_pos = np.array([0.0, 0.0, 3.0])
        model = gtsam.noiseModel.Unit.Create(1)
        factor = gtsam.PseudorangeFactor(0, 1, 4.0, sat_pos, 0.0, model)
        error = factor.evaluateError(np.zeros(3), 0.0)
        self.assertEqual(error[0], -1.0)

    def test_equality(self):
        sat_pos = np.array([0.0, 0.0, 3.0])
        model = gtsam.noiseModel.Unit.Create(1)
        factor1 = gtsam.PseudorangeFactor(0, 1, 4.0, sat_pos, 0.0, model)
        factor2 = gtsam.PseudorangeFactor(2, 1, 4.0, sat_pos, 0.0, model)
        factor3 = gtsam.PseudorangeFactor(0, 1, 40.0, sat_pos, 10.0, model)
        self.assertTrue(factor1.equals(factor1, 1e-6))
        self.assertFalse(factor1.equals(factor2, 1e-6))
        self.assertTrue(factor1.equals(factor3, 1e99))

    @unittest.skipUnless(hasattr(gtsam.PseudorangeFactor, "serialize"), "Serialization not enabled")
    def test_serialization(self):
        sat_pos = np.array([0.0, 0.0, 3.0])
        model = gtsam.noiseModel.Unit.Create(1)
        factor = gtsam.PseudorangeFactor(0, 1, 4.0, sat_pos, 0.0, model)
        factor.serialize()

    def test_batched_matches_multiple_scalar_factors_with_huber(self):
        rcv_pos = np.array([-3961908.12, 3348995.59, 3698211.13])
        clk = 1.2e-5
        sats = [
            (2.15e7, np.array([-2.2e7, 1.2e7, 1.1e7]), 1.1e-4, 1.2),
            (2.21e7, np.array([-1.5e7, 2.1e7, 0.8e7]), -2.3e-4, 1.8),
            (2.43e7, np.array([-2.5e7, -0.6e7, 1.0e7]), 0.5e-4, 0.9),
            (2.19e7, np.array([-1.1e7, 1.4e7, 2.0e7]), -1.7e-4, 2.4),
        ]
        huber = gtsam.noiseModel.mEstimator.Huber.Create(1.345)

        batched_add = gtsam.PseudorangeFactor(0, 1, robust=huber)
        meas_list = []
        indiv_graph = gtsam.NonlinearFactorGraph()
        for pr, sat_pos, sat_clk, sigma in sats:
            meas = gtsam.PseudorangeMeasurement(pr, sat_pos, sat_clk, sigma)
            batched_add.add(meas)
            meas_list.append(meas)
            model = gtsam.noiseModel.Robust.Create(
                huber, gtsam.noiseModel.Diagonal.Sigmas(np.array([sigma])))
            indiv_graph.add(
                gtsam.PseudorangeFactor(0, 1, pr, sat_pos, sat_clk, model))

        batched_vec = gtsam.PseudorangeFactor(0, 1, meas_list, huber)
        self.assertEqual(batched_add.size(), 2)
        self.assertEqual(batched_add.dim(), len(sats))
        self.assertTrue(batched_add.equals(batched_vec, 1e-12))

        values = gtsam.Values()
        values.insert(0, rcv_pos)
        values.insert(1, clk)
        self.assertAlmostEqual(
            batched_vec.error(values), indiv_graph.error(values), places=9)

    def test_arm_batched_matches_multiple_scalar_factors(self):
        lever = np.array([0.25, -0.15, 0.85])
        ecef_T_nav = gtsam.Pose3(
            gtsam.Rot3.RzRyRx(0.1, 0.4, -0.7),
            np.array([-3961908.12, 3348995.59, 3698211.13]))
        nav_pose = gtsam.Pose3(
            gtsam.Rot3.RzRyRx(0.05, -0.02, 0.3), np.array([4.0, -3.0, 1.0]))
        clk = -2.0e-6
        sats = [
            (2.15e7, np.array([-2.2e7, 1.2e7, 1.1e7]), 1.1e-4, 1.5),
            (2.21e7, np.array([-1.5e7, 2.1e7, 0.8e7]), -2.3e-4, 2.0),
        ]
        meas_list = [
            gtsam.PseudorangeMeasurement(pr, sat_pos, sat_clk, sigma)
            for pr, sat_pos, sat_clk, sigma in sats
        ]
        batched = gtsam.PseudorangeFactorArm(0, 1, lever, ecef_T_nav, meas_list)
        indiv_graph = gtsam.NonlinearFactorGraph()
        for pr, sat_pos, sat_clk, sigma in sats:
            model = gtsam.noiseModel.Diagonal.Sigmas(np.array([sigma]))
            indiv_graph.add(
                gtsam.PseudorangeFactorArm(
                    0, 1, pr, sat_pos, lever, ecef_T_nav, sat_clk, model))

        values = gtsam.Values()
        values.insert(0, nav_pose)
        values.insert(1, clk)
        self.assertEqual(batched.size(), 2)
        self.assertEqual(batched.dim(), len(sats))
        self.assertAlmostEqual(
            batched.error(values), indiv_graph.error(values), places=9)
        np.testing.assert_allclose(batched.leverArm(), lever, atol=1e-12)


if __name__ == "__main__":
    unittest.main()
