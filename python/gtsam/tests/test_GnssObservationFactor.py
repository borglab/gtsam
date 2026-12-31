"""Joint GPS observations with partial bands and shared receiver biases."""

import pickle
import unittest

import numpy as np

import gtsam
from gtsam import gnss
from gtsam.symbol_shorthand import B, C, I, N, X

L1 = 1575.42e6
L2 = 1227.60e6


class TestGnssObservationFactor(unittest.TestCase):
    def test_dual_frequency_position_and_bias(self):
        """Estimate an L2 offset shared by all satellites without a bias prior."""
        truth = np.array([6378137., 0., 0.])
        graph = gtsam.NonlinearFactorGraph()
        initial = gtsam.Values()
        initial.insert(X(0), truth + [25., -15., 6.])
        initial.insert(C(0), 0.)
        initial.insert(B(0), 0.)
        # L1 provides the receiver clock datum. With no ionosphere, the two
        # bands share the geometric range and differ by the L2 offset alone.
        for direction in ([1, 0, 0], [1, 2, 0], [1, -2, 0], [1, 0, 2],
                          [1, 0, -2], [1, 1, 1]):
            sat = truth + 1.e7 * np.array(direction)
            model = gtsam.GnssObservationFactor(X(0), C(0), sat)
            # Range includes the first-order correction for Earth rotation.
            measured = (np.linalg.norm(sat - truth) + 30.
                        - 7.2921151467e-5 * sat[1] * truth[0] / gnss.C_LIGHT)
            model.addPseudorange(L1, measured, 1.)
            model.addPseudorange(L2, measured - 6.5, 1., B(0))
            graph.add(model)
        result = gtsam.LevenbergMarquardtOptimizer(graph, initial).optimize()
        np.testing.assert_allclose(result.atPoint3(X(0)), truth, atol=1e-4, rtol=0)
        self.assertAlmostEqual(result.atDouble(C(0)) * gnss.C_LIGHT, 30., places=4)
        self.assertAlmostEqual(result.atDouble(B(0)), -6.5, places=4)

    def test_partial_bands_and_covariance(self):
        """Keep L2 carrier after losing L2 code and restart only its ambiguity."""
        origin = np.zeros(3)
        sat = np.array([0., 0., 2.e7])
        arm = gnss.LeverArm(np.array([0., 0., 1.]))
        values = gtsam.Values()
        values.insert(X(0), gtsam.Pose3())
        values.insert(C(0), 0.)
        values.insert(I(0), 4.)
        values.insert(N(0), 10.)
        values.insert(N(1), 12.)
        values.insert(N(2), 13.)
        graph = gtsam.NonlinearFactorGraph()
        for k in (1, 2):
            factor = gtsam.GnssObservationFactorArm(
                X(0), C(0), sat, 0., arm, gtsam.Pose3())
            factor.setIonosphere(I(0))
            factor.addPseudorange(L1, sat[2] - 1 + 4.)
            for freq, key in ((L1, N(0)), (L2, N(k))):
                carrier = (sat[2] - 1 - 4. * (L1 / freq)**2
                           + values.atDouble(key) * gnss.C_LIGHT / freq)
                factor.addCarrierPhase(freq, key, carrier, .02)
            covariance = np.diag([1., .0004, .0004]) + .0001
            graph.add(factor.cloneWithNewNoiseModel(
                gtsam.noiseModel.Gaussian.Covariance(covariance)))
        del factor
        for i in (0, 1):
            batch = graph.at(i)
            self.assertIsInstance(batch, gtsam.GnssObservationFactorArm)
            self.assertEqual(list(batch.observationKeys(1)), [N(0)])
            self.assertEqual(list(batch.observationKeys(2)), [N(i + 1)])
            self.assertTrue(batch.epoch().model(2).phase)
            self.assertEqual(batch.epoch().model(2).frequency, L2)
            np.testing.assert_allclose(batch.unwhitenedError(values), origin, atol=1e-8)
            self.assertEqual(batch.linearize(values).rows(), 3)
            with self.assertRaises(RuntimeError):
                batch.addBias(0, B(0))

    @unittest.skipUnless(hasattr(gtsam.GnssObservationFactor, 'serialize'),
                         'Serialization disabled')
    def test_pickle(self):
        """Preserve shared coefficients and additional row biases."""
        satellite = np.array([2.e7, 1.e7, 1.e7])
        huber = gtsam.noiseModel.mEstimator.Huber.Create(1.5)
        for factor in (gtsam.GnssObservationFactor(0, 1, satellite, 0., huber),
                       gtsam.GnssObservationFactorArm(
                           0, 1, satellite, 0., gnss.LeverArm(np.ones(3)), huber)):
            factor.setIonosphere(2)
            factor.setInterSystemBias(3)
            factor.setSatelliteCorrection(4)
            factor.setTroposphere(5, 1.5)
            factor.addPseudorange(L2, 2.4e7, 2., 6)
            factor.addBias(0, B(0), -2.)
            factor.addCarrierPhase(L1, 7, 2.4e7, .02)
            self.assertIs(factor.robust(), huber)
            unit = factor.cloneWithNewNoiseModel(gtsam.noiseModel.Unit.Create(2))
            self.assertIsNone(unit.robust())
            self.assertIs(unit.epoch().robust(), huber)
            copy = pickle.loads(pickle.dumps(factor))
            self.assertTrue(factor.equals(copy, 1e-9))
            self.assertEqual(list(copy.observationKeys(0)), [6, B(0)])


if __name__ == '__main__':
    unittest.main()
