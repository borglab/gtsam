"""
GTSAM Copyright 2010-2019, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved

See LICENSE for the license information

JacobianFactor unit tests.
Author: Frank Dellaert & Duy Nguyen Ta (Python)
"""
import unittest

import numpy as np

import gtsam
from gtsam.utils.test_case import GtsamTestCase


class TestJacobianFactor(GtsamTestCase):

    def test_dense_accessors(self):
        """getA and getb remain dense arrays at the Python boundary."""
        A = np.array([[1.0, 2.0], [3.0, 4.0]], order="F")
        b = np.array([5.0, 6.0])
        model = gtsam.noiseModel.Diagonal.Sigmas(np.ones(2))
        factor = gtsam.JacobianFactor(0, A, b, model)

        actual_A = factor.getA()
        actual_b = factor.getb()
        self.assertIsInstance(actual_A, np.ndarray)
        self.assertIsInstance(actual_b, np.ndarray)
        self.assertEqual(actual_A.shape, (2, 2))
        self.assertEqual(actual_b.shape, (2,))
        np.testing.assert_allclose(actual_A, A)
        np.testing.assert_allclose(actual_b, b)

    def test_accessors_outlive_temporaries(self):
        """Arrays stay valid after the factor that returned them is freed."""
        A = np.array([[2.0, 1.0], [0.0, 3.0]])
        S = np.array([[4.0, 5.0], [6.0, 7.0]])
        b = np.array([1.0, 2.0])
        model = gtsam.noiseModel.Unit.Create(2)

        def jacobian():
            return gtsam.JacobianFactor(0, A, b, model)

        def conditional():
            return gtsam.GaussianConditional(0, b, A, 1, S, model)

        accessors = {
            "JacobianFactor.getA": (lambda: jacobian().getA(), A),
            "JacobianFactor.getb": (lambda: jacobian().getb(), b),
            "HessianFactor.linearTerm":
            (lambda: gtsam.HessianFactor(0, A, b, 0.0).linearTerm(), b),
            "GaussianConditional.R": (lambda: conditional().R(), A),
            "GaussianConditional.S": (lambda: conditional().S(), S),
            "GaussianConditional.d": (lambda: conditional().d(), b),
        }
        for name, (accessor, expected) in accessors.items():
            with self.subTest(name):
                actual = accessor()  # frees the factor
                # A view without a base would point into the freed factor.
                self.assertTrue(actual.flags.owndata or actual.base is not None)
                np.testing.assert_allclose(actual, expected)

    def test_hessian_linear_term_shape(self):
        """HessianFactor.linearTerm returns a vector, not a column matrix."""
        g = np.array([1.0, 2.0])
        factor = gtsam.HessianFactor(0, np.eye(2), g, 0.0)
        self.assertEqual(factor.linearTerm().shape, (2,))
        np.testing.assert_allclose(factor.linearTerm(), g)

    def test_eliminate(self):
        # Recommended way to specify a matrix (see python/README)
        Ax2 = np.array(
           [[-5., 0.],
            [+0., -5.],
            [10., 0.],
            [+0., 10.]], order='F')

        # This is good too
        Al1 = np.array(
           [[5, 0],
            [0, 5],
            [0, 0],
            [0, 0]], dtype=float, order = 'F')

        # Not recommended for performance reasons, but should still work
        # as the wrapper should convert it to the correct type and storage order
        Ax1 = np.array(
           [[0,  0],  # f4
            [0,  0],  # f4
            [-10,  0],  # f2
            [0, -10]])  # f2

        x2 = 1
        l1 = 2
        x1 = 3

        # the RHS
        b2 = np.array([-1., 1.5, 2., -1.])
        sigmas = np.array([1., 1., 1., 1.])
        model4 = gtsam.noiseModel.Diagonal.Sigmas(sigmas)
        combined = gtsam.JacobianFactor(x2, Ax2, l1, Al1, x1, Ax1, b2, model4)

        # eliminate the first variable (x2) in the combined factor, destructive
        # !
        ord = gtsam.Ordering()
        ord.push_back(x2)
        actualCG, lf = combined.eliminate(ord)

        # create expected Conditional Gaussian
        R11 = np.array([[11.1803,  0.00],
                        [0.00, 11.1803]])
        S12 = np.array([[-2.23607, 0.00],
                        [+0.00, -2.23607]])
        S13 = np.array([[-8.94427, 0.00],
                        [+0.00, -8.94427]])
        d = np.array([2.23607, -1.56525])
        expectedCG = gtsam.GaussianConditional(
            x2, d, R11, l1, S12, x1, S13, gtsam.noiseModel.Unit.Create(2))
        # check if the result matches
        self.gtsamAssertEquals(actualCG, expectedCG, 1e-4)

        # the expected linear factor
        Bl1 = np.array([[4.47214, 0.00],
                        [0.00, 4.47214]])

        Bx1 = np.array(
            # x1
            [[-4.47214,  0.00],
             [+0.00, -4.47214]])

        # the RHS
        b1 = np.array([0.0, 0.894427])

        model2 = gtsam.noiseModel.Diagonal.Sigmas(np.array([1., 1.]))
        expectedLF = gtsam.JacobianFactor(l1, Bl1, x1, Bx1, b1, model2)

        # check if the result matches the combined (reduced) factor
        self.gtsamAssertEquals(lf, expectedLF, 1e-4)

if __name__ == "__main__":
    unittest.main()
