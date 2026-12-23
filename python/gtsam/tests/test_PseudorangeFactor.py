"""
GTSAM Copyright 2010-2026, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved

See LICENSE for the license information

PseudorangeFactor python binding unit tests.
Author: Sammy Guo
"""
import pickle
import unittest

import numpy as np

import gtsam
from gtsam.utils.test_case import GtsamTestCase


class TestPseudorangeFactor(GtsamTestCase):
    def test_prediction_models(self):
        """Each prediction model constructs directly and Observation* types are removed."""
        gnss = gtsam.gnss
        origin, sat = np.zeros(3), np.array([0., 0., 10.])
        code = gnss.Pseudorange(sat, 0.)
        phase = gnss.CarrierPhase(0.25, sat, 0.)
        rate = gnss.RangeRate(sat, origin, origin, 0.)
        cases = {
            "Pseudorange": (sat, 0.),
            "CarrierPhase": (0.25, sat, 0.),
            "RangeRate": (sat, origin, origin, 0.),
            "DifferencedPseudorange": (origin, sat, sat),
            "AtmosphericPseudorange": (code, 2., 1.),
            "AtmosphericCarrierPhase": (phase, 2., 1.),
            "InterSatRangeRate": (rate, rate),
            "DifferencedCarrierPhase": (0.25, origin, sat, sat),
        }
        self.assertIsInstance(gnss.AtmosphericPseudorange(code),
                              gnss.AtmosphericPseudorange)
        self.assertIsInstance(gnss.AtmosphericCarrierPhase(phase),
                              gnss.AtmosphericCarrierPhase)
        with self.assertRaises(TypeError):
            gnss.AtmosphericPseudorange(sat, 0., 2., 1.)
        with self.assertRaises(TypeError):
            gnss.AtmosphericCarrierPhase(sat, 0., 0.25, 2., 1.)
        for name, inputs in cases.items():
            with self.subTest(model=name):
                model = getattr(gnss, name)(*inputs)
                self.assertIsInstance(model, getattr(gnss, name))
                self.assertFalse(hasattr(gnss, "Observation" + name))

    def test_epoch_accessors(self):
        """An epoch retains its factor and a retrieved model survives batch growth."""
        factor = gtsam.PseudorangeFactor(0, 1)
        self.assertTrue(factor.epoch().empty())
        self.assertIsNone(factor.robust())
        self.assertIsNone(factor.epoch().robust())
        factor.add(gtsam.gnss.Pseudorange(np.array([0., 0., 10.])), 9., 0.5)
        model = factor.epoch().model(0)
        factor.add(gtsam.gnss.Pseudorange(np.array([0., 0., 20.])), 18.)
        factor.add(model, 7.)
        values = gtsam.Values()
        values.insertPoint3(0, np.zeros(3))
        values.insertDouble(1, 0.)
        np.testing.assert_allclose(factor.unwhitenedError(values), [1., 2., 3.])
        epoch = factor.epoch()
        del factor
        self.assertEqual(epoch.size(), 3)
        self.assertEqual(epoch.measured(1), 18.)
        self.assertEqual(epoch.sigma(0), 0.5)
        for getter in (epoch.model, epoch.measured, epoch.sigma):
            with self.assertRaises(IndexError):
                getter(3)

    def test_differential_single_observation(self):
        """A single-observation DifferentialPseudorangeFactor computes the expected error."""
        origin = np.zeros(3)
        satellite = np.array([0., 0., 10.])
        obs = (gtsam.gnss.Pseudorange(satellite, 0.), 6., 2.)
        factor = gtsam.DifferentialPseudorangeFactor(1, 2)
        factor.add(3, *obs)
        arm = gtsam.DifferentialPseudorangeFactorArm(
            4, 2, gtsam.gnss.LeverArm(origin, gtsam.Pose3()))
        arm.add(3, *obs)
        values = gtsam.Values()
        values.insertPoint3(1, origin)
        values.insertDouble(2, 0.)
        values.insertDouble(3, 2.)
        values.insert(4, gtsam.Pose3())
        for f in (factor, arm):
            self.assertIsInstance(f, gtsam.NoiseModelFactor)
            np.testing.assert_allclose(f.unwhitenedError(values), [2.])
            np.testing.assert_allclose(f.whitenedError(values), [1.])
            self.assertAlmostEqual(f.error(values), 0.5)

    def test_differential_clock_seconds(self):
        """A three-meter clock shift applies to code and phase before projection."""
        origin = np.zeros(3)
        sat = np.array([0., 0., 10.])
        key = gtsam.symbol("x", 2**40 + 1)
        values = gtsam.Values()
        values.insertPoint3(key, origin)
        values.insert(1, gtsam.Pose3())
        values.insertDouble(2, 3. / 299792458.)
        values.insertDouble(3, 2.)
        values.insertDouble(4, 0.)
        for family, args, expected in [
            ("Differential", [2], 8.),
            ("ReceiverDifference", [2], 8.),
            ("SatelliteDifference", [], 4.),
            ("DoubleDifference", [], 4.),
        ]:
            for kind in ("Pseudorange", "CarrierPhase"):
                name = family + kind + "Factor"
                mode = ([gtsam.ClockElimination.Projection]
                        if family in ("SatelliteDifference", "DoubleDifference")
                        else [])
                direct = getattr(gtsam, name)(key, *args, *mode)
                arm = getattr(gtsam, name + "Arm")
                ecef = gtsam.gnss.LeverArm(origin)
                local = gtsam.gnss.LeverArm(origin, gtsam.Pose3())
                for factor in (direct, arm(1, *args, ecef, *mode), arm(1, *args, local, *mode)):
                    for residual in (1., -3.):
                        if family in ("Differential", "SatelliteDifference"):
                            if kind == "Pseudorange":
                                factor.add(3, gtsam.gnss.Pseudorange(sat, 0.), 8. - residual)
                            else:
                                factor.add(3, 4, gtsam.gnss.CarrierPhase(0.2, sat, 0.), 8. - residual)
                        elif kind == "Pseudorange":
                            factor.add(gtsam.gnss.DifferencedPseudorange(origin, sat, sat), -residual)
                        else:
                            factor.add(4, gtsam.gnss.DifferencedCarrierPhase(0.2, origin, sat, sat), -residual)
                    self.assertEqual(factor.dim(), 2)
                    self.assertEqual(factor.epoch().size(), 2)
                    self.assertIsNone(factor.robust())
                    self.assertAlmostEqual(factor.error(values), expected)
                    self.assertIsNotNone(factor.linearize(values))

    def test_clock_elimination_modes(self):
        origin = np.zeros(3)
        sat = np.array([0., 0., 10.])
        arm = gtsam.gnss.LeverArm(origin)
        values = gtsam.Values()
        values.insertPoint3(0, origin)
        values.insert(1, gtsam.Pose3())
        values.insertDouble(2, 0.)
        values.insertDouble(3, 0.)
        values.insertDouble(4, 1.5)
        values.insertDouble(5, -0.5)
        mode = gtsam.ClockElimination
        for kind in ("Pseudorange", "CarrierPhase"):
            for suffix, args in (("", (0,)), ("Arm", (1, arm))):
                cls = getattr(gtsam, "DoubleDifference" + kind + "Factor" + suffix)
                dd = cls(*args)
                projected = cls(*args, mode.Projection)
                sat_cls = getattr(gtsam, "SatelliteDifference" + kind + "Factor" + suffix)
                sat_dd = sat_cls(*args)
                sat_proj = sat_cls(*args, mode.Projection)
                for i in range(2):
                    if kind == "Pseudorange":
                        obs = (gtsam.gnss.DifferencedPseudorange(origin, sat, sat), i + 1., i + 1.)
                        dd.add(*obs)
                        projected.add(*obs)
                        raw = (gtsam.gnss.Pseudorange(sat, 0.), 10. + i + 1., i + 1.)
                        sat_proj.add(4 + i, *raw)
                        sat_dd.add(4 + i, *raw)
                    else:
                        obs = (gtsam.gnss.DifferencedCarrierPhase(0.2, origin, sat, sat), i + 1., i + 1.)
                        dd.add(i + 2, *obs)
                        projected.add(i + 2, *obs)
                        raw = (gtsam.gnss.CarrierPhase(0.2, sat, 0.), 10. + i + 1., i + 1.)
                        sat_proj.add(4 + i, i + 2, *raw)
                        sat_dd.add(4 + i, i + 2, *raw)
                self.assertEqual(dd.clockElimination(), mode.DoubleDifference)
                self.assertEqual(projected.clockElimination(), mode.Projection)
                self.assertAlmostEqual(dd.error(values), projected.error(values))
                self.assertIsNotNone(dd.linearize(values))
                self.assertIsNotNone(projected.linearize(values))
                self.assertEqual(sat_proj.clockElimination(), mode.Projection)
                self.assertEqual(sat_dd.clockElimination(), mode.DoubleDifference)
                self.assertEqual((sat_proj.dim(), sat_dd.dim()), (2, 1))
                self.assertAlmostEqual(sat_proj.error(values), sat_dd.error(values))
                self.assertIsNotNone(sat_proj.linearize(values))
                self.assertIsNotNone(sat_dd.linearize(values))

    def test_double_difference_phase(self):
        origin = np.zeros(3)
        reference = np.array([0., 0., 10.])
        target = np.array([10., 0., 0.])
        pose = gtsam.Pose3()
        values = gtsam.Values()
        values.insertPoint3(0, origin)
        values.insert(3, pose)
        values.insertDouble(1, 4.)
        values.insertDouble(2, 1.)
        ref_obs = (gtsam.gnss.DifferencedCarrierPhase(0.25, origin, reference, reference), 0., 0.)
        tgt_obs = (gtsam.gnss.DifferencedCarrierPhase(0.25, origin, target, target), 0., 0.5)
        point = gtsam.DoubleDifferenceCarrierPhaseFactor(0)
        point.add(1, *ref_obs)
        point.add(2, *tgt_obs)
        arm = gtsam.DoubleDifferenceCarrierPhaseFactorArm(
            3, gtsam.gnss.LeverArm(origin, pose))
        arm.add(1, *ref_obs)
        arm.add(2, *tgt_obs)
        for factor in (point, arm):
            np.testing.assert_allclose(factor.unwhitenedError(values), [0.75])
            jacobian = factor.linearize(values).augmentedJacobian()
            np.testing.assert_allclose(jacobian[0, -3:], [0.5, -0.5, -1.5])

    def test_carrier_phase_and_ppp_batches(self):
        origin = np.zeros(3)
        pose = gtsam.Pose3(gtsam.Rot3.Rz(0.2), np.array([0.3, 0.4, 0.1]))
        arm = gtsam.gnss.LeverArm(np.array([0.1, 0.2, 0.3]), gtsam.Pose3())
        values = gtsam.Values()
        values.insertPoint3(0, origin)
        values.insert(1, pose)
        for key, value in {2: 3e-8, 3: 0.5, 4: 1.5, 5: 7., 6: -8.}.items():
            values.insertDouble(key, value)
        for kind, shared in (
            ("CarrierPhase", (2,)),
            ("UndifferencedPseudorange", (2, 3)),
            ("UndifferencedCarrierPhase", (2, 3)),
        ):
            for is_arm in (False, True):
                name = kind + "Factor" + ("Arm" if is_arm else "")
                with self.subTest(factor=name):
                    factory = getattr(gtsam, name)
                    model = kind.replace("Undifferenced", "Atmospheric")
                    model_factory = getattr(gtsam.gnss, model)
                    arm_args = (arm,) if is_arm else ()
                    batch = factory(int(is_arm), *shared, *arm_args)
                    graph = gtsam.NonlinearFactorGraph()
                    self.assertEqual(batch.error(values), 0.)
                    for i, sat in enumerate((np.array([0., 0., 10.]),
                                             np.array([10., 0., 0.]))):
                        sigma, measured = 0.5 + i, 20. + i
                        lam, wet, iono = 0.25 + 0.02 * i, 2. + i, 1. - 0.2 * i
                        if kind == "CarrierPhase":
                            keys = (5 + i,)
                            params = (lam, sat, 0.)
                        elif kind == "UndifferencedPseudorange":
                            keys = (4,)
                            params = (gtsam.gnss.Pseudorange(sat, 0.), wet, iono)
                        else:
                            keys = (4, 5 + i)
                            params = (gtsam.gnss.CarrierPhase(lam, sat, 0.), wet, iono)
                        obs = (model_factory(*params), measured, sigma)
                        batch.add(*keys, *obs)
                        single = factory(int(is_arm), *shared, *arm_args)
                        single.add(*keys, *obs)
                        graph.add(single)
                    self.assertEqual(batch.dim(), 2)
                    self.assertAlmostEqual(batch.error(values), graph.error(values))
                    linear = batch.linearize(values)
                    expected = graph.linearize(values)
                    ordering = gtsam.Ordering()
                    for key in batch.keys():
                        ordering.push_back(key)
                    actual = gtsam.GaussianFactorGraph()
                    actual.push_back(linear)
                    np.testing.assert_allclose(actual.augmentedJacobian(ordering),
                                               expected.augmentedJacobian(ordering))

    def test_keyed_batch_robust_noise_introspection(self):
        """A robust keyed batch exposes the same weighting used by its linearization."""
        gnss = gtsam.gnss
        origin = np.zeros(3)
        huber = gtsam.noiseModel.mEstimator.Huber.Create(1.)
        batch = gtsam.CarrierPhaseFactor(0, 1, huber)
        values = gtsam.Values()
        values.insertPoint3(0, origin)
        values.insertDouble(1, 0.)
        for key, measurement in ((2, 8.), (3, 2.)):
            values.insertDouble(key, 0.)
            model = gnss.CarrierPhase(0.25, np.array([0., 0., 10.]), 0.)
            batch.add(key, model, measurement, 1.)
        self.assertIs(batch.robust(), huber)
        self.assertIs(batch.epoch().robust(), huber)
        noise = batch.noiseModel()
        self.assertIsInstance(noise, gtsam.noiseModel.Robust)
        self.assertAlmostEqual(noise.loss(batch.unwhitenedError(values)), 9.)
        np.testing.assert_allclose(batch.whitenedError(values), np.sqrt([2., 8.]))
        np.testing.assert_allclose(noise.noise().sigmas(), [1., 1.])
        if hasattr(batch, "serialize"):
            restored = pickle.loads(pickle.dumps(batch))
            self.assertTrue(restored.equals(batch, 1e-12))

    def test_shared_reference_carrier_phase_batch(self):
        origin = np.zeros(3)
        satellite = np.array([0., 0., 10.])
        pose = gtsam.Pose3()
        phase_model = gtsam.gnss.DifferencedCarrierPhase(0.25, origin, satellite, satellite)
        ref = (phase_model, 0., 0.5)
        fixed = (phase_model, 0., 0.)
        values = gtsam.Values()
        values.insertPoint3(0, origin)
        values.insert(1, pose)
        for key, value in ((2, 4.), (3, 1.), (4, 9.)):
            values.insertDouble(key, value)
        huber = gtsam.noiseModel.mEstimator.Huber.Create(1.345)
        independent = gtsam.DoubleDifferenceCarrierPhaseFactor(0)
        independent.add(2, *fixed)
        independent.add(3, phase_model, 1., 1.)
        self.assertAlmostEqual(independent.error(values), 0.5 * 1.75**2)
        for batch, robust in (
            (gtsam.DoubleDifferenceCarrierPhaseFactor(0), None),
            (gtsam.DoubleDifferenceCarrierPhaseFactorArm(
                1, gtsam.gnss.LeverArm(origin, pose)), None),
            (gtsam.DoubleDifferenceCarrierPhaseFactor(
                0, gtsam.ClockElimination.DoubleDifference, huber), huber),
        ):
            batch.add(2, *ref)
            for key, measurement, sigma in ((3, 1., 1.), (4, -2., 2.)):
                batch.add(key, phase_model, measurement, sigma)
            self.assertEqual(batch.dim(), 2)
            residual = np.array([1.75, -3.25])
            covariance = np.diag([1., 4.]) + 0.25
            info = np.linalg.inv(covariance)
            noise = batch.noiseModel()
            gaussian = noise if robust is None else noise.noise()
            self.assertIsInstance(gaussian, gtsam.gnss.SharedReferenceGaussian)
            np.testing.assert_allclose(gaussian.R().T @ gaussian.R(), info)
            if hasattr(batch, "serialize"):
                self.assertTrue(
                    pickle.loads(pickle.dumps(gaussian)).equals(gaussian, 1e-12))
                restored = pickle.loads(pickle.dumps(batch))
                self.assertTrue(restored.equals(batch, 1e-12))
            norm = np.sqrt(residual @ info @ residual)
            weight = 1. if robust is None else 1.345 / norm
            loss = 0.5 * norm**2 if robust is None else 1.345 * (norm - 0.5 * 1.345)
            self.assertAlmostEqual(batch.error(values), loss)
            system = batch.linearize(values).augmentedJacobian()[:, -4:]
            expected = np.array([[0.25, -0.25, 0., -1.75],
                                 [0.25, 0., -0.25, 3.25]])
            np.testing.assert_allclose(system.T @ system,
                                       weight * expected.T @ info @ expected)
            with self.assertRaises(ValueError):
                batch.add(2, phase_model, 0., 1.)
            self.assertEqual(batch.dim(), 2)

    def test_batched_double_difference(self):
        origin = np.zeros(3)
        sat = np.array([0., 0., 10.])
        key = gtsam.symbol("x", 2**40 + 1)
        ref = (gtsam.gnss.DifferencedPseudorange(origin, sat, sat), 0, 0.5)
        targets = [
            (gtsam.gnss.DifferencedPseudorange(origin, sat, sat), 1),
            (gtsam.gnss.DifferencedPseudorange(origin, sat, sat), -2, 2),
        ]
        batch = gtsam.DoubleDifferencePseudorangeFactor(key)
        arm = gtsam.DoubleDifferencePseudorangeFactorArm(
            key, gtsam.gnss.LeverArm(origin))
        local = gtsam.DoubleDifferencePseudorangeFactorArm(
            key, gtsam.gnss.LeverArm(origin, gtsam.Pose3()))
        for factor in (batch, arm, local):
            factor.add(*ref)
            for target in targets:
                factor.add(*target)
        del targets, ref
        self.assertIsNone(arm.arm().ecef_T_nav)
        self.assertTrue(local.arm().ecef_T_nav.equals(gtsam.Pose3(), 1e-12))
        self.assertEqual(batch.keys()[0], key)
        self.assertEqual((batch.size(), batch.dim()), (1, 2))
        residual = np.array([1., -2.])
        values = gtsam.Values()
        values.insert(key, origin)
        pose_values = gtsam.Values()
        pose_values.insert(key, gtsam.Pose3())
        np.testing.assert_allclose(batch.unwhitenedError(values), residual)
        np.testing.assert_allclose(arm.unwhitenedError(pose_values), residual)
        np.testing.assert_allclose(local.unwhitenedError(pose_values), residual)
        covariance = np.diag([1., 4.]) + 0.25
        expected = 0.5 * residual @ np.linalg.solve(covariance, residual)
        self.assertAlmostEqual(batch.error(values), expected)
        with self.assertRaises(ValueError):
            batch.add(gtsam.gnss.DifferencedPseudorange(origin, sat, sat), -2, 0)
        self.assertEqual(batch.dim(), 2)

    def test_independent_double_difference(self):
        origin = np.zeros(3)
        sat = np.array([0., 0., 10.])
        ref = (gtsam.gnss.DifferencedPseudorange(origin, sat, sat), 0, 0)
        estimator = gtsam.noiseModel.mEstimator
        huber = estimator.Huber.Create(1.345, estimator.Base.ReweightScheme.Scalar)
        factor = gtsam.DoubleDifferencePseudorangeFactor(
            0, gtsam.ClockElimination.DoubleDifference, huber)
        factor.add(*ref)
        values = gtsam.Values()
        values.insert(0, origin)
        cost = 0.0
        for value, sigma in [(11, 2), (40, 1)]:
            obs = (gtsam.gnss.DifferencedPseudorange(origin, sat, sat), value - 10, sigma)
            factor.add(*obs)
            single = gtsam.DoubleDifferencePseudorangeFactor(
                0, gtsam.ClockElimination.DoubleDifference, huber)
            single.add(*ref)
            single.add(*obs)
            cost += single.error(values)
        self.assertAlmostEqual(factor.error(values), cost)

    def test_singularity(self):
        pos = np.zeros(3)
        values = gtsam.Values()
        values.insert(0, pos)
        values.insert(1, 0.0)

        factor = gtsam.PseudorangeFactor(0, 1)
        factor.add(gtsam.gnss.Pseudorange(pos, 0.0), 0.0)
        self.assertEqual(factor.error(values), 0)
        # test print:
        factor.print("factor")

    def test_errors(self):
        sat_pos = np.array([0.0, 0.0, 3.0])
        factor = gtsam.PseudorangeFactor(0, 1)
        factor.add(gtsam.gnss.Pseudorange(sat_pos, 0.0), 4.0)
        self.assertIsInstance(factor, gtsam.NoiseModelFactor)
        values = gtsam.Values()
        values.insert(0, np.zeros(3))
        values.insert(1, 0.0)
        error = factor.unwhitenedError(values)
        self.assertEqual(error[0], -1.0)

    def test_equality(self):
        sat_pos = np.array([0.0, 0.0, 3.0])
        factor1 = gtsam.PseudorangeFactor(0, 1)
        factor1.add(gtsam.gnss.Pseudorange(sat_pos, 0.0), 4.0)
        factor2 = gtsam.PseudorangeFactor(2, 1)
        factor2.add(gtsam.gnss.Pseudorange(sat_pos, 0.0), 4.0)
        factor3 = gtsam.PseudorangeFactor(0, 1)
        factor3.add(gtsam.gnss.Pseudorange(sat_pos, 10.0), 40.0)
        self.assertTrue(factor1.equals(factor1, 1e-6))
        self.assertFalse(factor1.equals(factor2, 1e-6))
        self.assertTrue(factor1.equals(factor3, 1e99))

    @unittest.skipUnless(hasattr(gtsam.PseudorangeFactor, "serialize"), "Serialization not enabled")
    def test_serialization(self):
        sat_pos = np.array([0.0, 0.0, 3.0])
        factor = gtsam.PseudorangeFactor(0, 1)
        factor.add(gtsam.gnss.Pseudorange(sat_pos, 0.0), 4.0)
        factor.serialize()

    def test_batched_matches_multiple_single_factors_with_huber(self):
        rcv_pos = np.array([-3961908.12, 3348995.59, 3698211.13])
        clk = 1.2e-5
        sats = [
            (2.15e7, np.array([-2.2e7, 1.2e7, 1.1e7]), 1.1e-4, 1.2),
            (2.21e7, np.array([-1.5e7, 2.1e7, 0.8e7]), -2.3e-4, 1.8),
            (2.43e7, np.array([-2.5e7, -0.6e7, 1.0e7]), 0.5e-4, 0.9),
            (2.19e7, np.array([-1.1e7, 1.4e7, 2.0e7]), -1.7e-4, 2.4),
        ]
        huber = gtsam.noiseModel.mEstimator.Huber.Create(1.345)

        batched = gtsam.PseudorangeFactor(0, 1, huber)
        indiv_graph = gtsam.NonlinearFactorGraph()
        for pr, sat_pos, sat_clk, sigma in sats:
            model = gtsam.gnss.Pseudorange(sat_pos, sat_clk)
            batched.add(model, pr, sigma)
            single = gtsam.PseudorangeFactor(0, 1, huber)
            single.add(model, pr, sigma)
            indiv_graph.add(single)

        self.assertEqual(batched.size(), 2)
        self.assertEqual(batched.dim(), len(sats))

        values = gtsam.Values()
        values.insert(0, rcv_pos)
        values.insert(1, clk)
        np.testing.assert_allclose(
            batched.error(values), indiv_graph.error(values),
            rtol=1e-13, atol=1e-9, equal_nan=False)

    def test_arm_batched_matches_multiple_single_factors(self):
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
        arm = gtsam.gnss.LeverArm(lever, ecef_T_nav)
        batched = gtsam.PseudorangeFactorArm(0, 1, arm)
        indiv_graph = gtsam.NonlinearFactorGraph()
        for pr, sat_pos, sat_clk, sigma in sats:
            model = gtsam.gnss.Pseudorange(sat_pos, sat_clk)
            batched.add(model, pr, sigma)
            single = gtsam.PseudorangeFactorArm(0, 1, arm)
            single.add(model, pr, sigma)
            indiv_graph.add(single)

        values = gtsam.Values()
        values.insert(0, nav_pose)
        values.insert(1, clk)
        self.assertEqual(batched.size(), 2)
        self.assertEqual(batched.dim(), len(sats))
        np.testing.assert_allclose(
            batched.error(values), indiv_graph.error(values),
            rtol=1e-13, atol=1e-9, equal_nan=False)
        np.testing.assert_allclose(batched.arm().b, lever, atol=1e-12)
        self.assertTrue(batched.arm().ecef_T_nav.equals(ecef_T_nav, 1e-12))

    def test_glonass_ifb_and_two_wavelength_ddcp(self):
        """Python bindings support linear bias (IFB/ISB) and 2-wavelength DDCP."""
        base = np.array([-3961908.12, 3348995.59, 3698211.13])
        rover = base + np.array([15.0, -8.0, 2.0])
        sat_ref = np.array([-2.2e7, 1.2e7, 1.1e7])
        sat_tgt = np.array([-1.5e7, 2.1e7, 0.8e7])

        # DDPR with GLONASS IFB slope
        ddpr = gtsam.DoubleDifferencePseudorangeFactor(0)
        m_ref = gtsam.gnss.DifferencedPseudorange(base, sat_ref, sat_ref)
        m_tgt = gtsam.gnss.DifferencedPseudorange(base, sat_tgt, sat_tgt)
        ddpr.add(m_ref, 0.0, 1.0, gtsam.gnss.LinearBias(10, 3.0))
        ddpr.add(m_tgt, 0.0, 1.0, gtsam.gnss.LinearBias(10, -4.0))

        # PseudorangeFactor with linear bias
        pr = gtsam.PseudorangeFactor(0, 1)
        pr.add(gtsam.gnss.Pseudorange(sat_ref, 0.0), 2.0e7, 1.0,
               gtsam.gnss.LinearBias(10, 3.0))
        pr.add(gtsam.gnss.Pseudorange(sat_tgt, 0.0), 2.2e7, 1.0)

        # Two-wavelength GLONASS DDCP + optional phase IFB
        lam_ref = 299792458.0 / (1602.0e6 + 3.0 * 0.5625e6)
        lam_tgt = 299792458.0 / (1602.0e6 - 4.0 * 0.5625e6)
        ddcp = gtsam.DoubleDifferenceCarrierPhaseFactor(0)
        ddcp.add(2, gtsam.gnss.DifferencedCarrierPhase(lam_ref, base, sat_ref, sat_ref),
                 0.0, 1.0, gtsam.gnss.LinearBias(11, 3.0))
        ddcp.add(3, gtsam.gnss.DifferencedCarrierPhase(lam_tgt, base, sat_tgt, sat_tgt),
                 0.0, 1.0, gtsam.gnss.LinearBias(11, -4.0))

        values = gtsam.Values()
        values.insertPoint3(0, rover)
        values.insertDouble(1, 1e-6)
        values.insertDouble(2, 50.0)
        values.insertDouble(3, -20.0)
        values.insertDouble(10, 0.4)
        values.insertDouble(11, 0.02)

        self.assertEqual(ddpr.dim(), 1)
        self.assertEqual(pr.dim(), 2)
        self.assertEqual(ddcp.dim(), 1)
        self.assertGreaterEqual(ddpr.error(values), 0.0)
        self.assertGreaterEqual(pr.error(values), 0.0)
        self.assertGreaterEqual(ddcp.error(values), 0.0)

        # Verify changing IFB shifts DDPR residual by (ch_ref - ch_tgt) * delta_ifb
        e0 = ddpr.unwhitenedError(values)[0]
        values.update(10, 0.4 + 0.5)
        e1 = ddpr.unwhitenedError(values)[0]
        self.assertAlmostEqual(e1 - e0, (3.0 - (-4.0)) * 0.5, places=9)

        # Smoke-check remaining factor families with linear bias
        rdpr = gtsam.ReceiverDifferencePseudorangeFactor(0, 1)
        rdpr.add(m_ref, 0.0, 1.0, gtsam.gnss.LinearBias(10, 3.0))
        sdpr = gtsam.SatelliteDifferencePseudorangeFactor(0)
        sdpr.add(2, gtsam.gnss.Pseudorange(sat_ref, 0.0), 2.0e7, 1.0,
                 gtsam.gnss.LinearBias(10, 3.0))
        dpr = gtsam.DifferentialPseudorangeFactor(0, 1)
        dpr.add(2, gtsam.gnss.Pseudorange(sat_ref, 0.0), 2.0e7, 1.0,
                gtsam.gnss.LinearBias(10, 3.0))
        self.assertEqual(rdpr.dim(), 1)
        self.assertEqual(sdpr.dim(), 0)
        self.assertEqual(dpr.dim(), 1)


if __name__ == "__main__":
    unittest.main()
