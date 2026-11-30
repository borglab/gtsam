"""
GTSAM Copyright 2010-2026, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved

See LICENSE for the license information.

Unit tests for BetweenFactorUnit3.
"""

# pylint: disable=invalid-name, no-name-in-module, no-member

import unittest

import numpy as np

import gtsam
from gtsam.symbol_shorthand import M
from gtsam.utils.test_case import GtsamTestCase


class TestBetweenFactorUnit3(GtsamTestCase):
    """Calls the wrapped BetweenFactorUnit3 through Python."""

    def test_measured_accessor(self):
        """The measured direction round-trips."""
        measured = gtsam.Unit3(np.array([0.0, 1.0, 0.0]))
        factor = gtsam.BetweenFactorUnit3(
            M(0), M(1), measured, gtsam.noiseModel.Isotropic.Sigma(2, 0.1))
        np.testing.assert_allclose(factor.measured().unitVector(),
                                   measured.unitVector(), atol=1e-12)

    def test_optimizer_pulls_toward_identity(self):
        """With an identity measurement the factor enforces no change."""
        graph = gtsam.NonlinearFactorGraph()
        graph.add(
            gtsam.PriorFactorUnit3(
                M(0), gtsam.Unit3(np.array([1.0, 0.0, 0.0])),
                gtsam.noiseModel.Isotropic.Sigma(2, 0.01)))
        graph.add(
            gtsam.BetweenFactorUnit3(
                M(0), M(1), gtsam.Unit3(np.array([1.0, 0.0, 0.0])),
                gtsam.noiseModel.Isotropic.Sigma(2, 0.1)))

        values = gtsam.Values()
        values.insert(M(0), gtsam.Unit3(np.array([1.0, 0.0, 0.0])))
        values.insert(M(1), gtsam.Unit3(np.array([0.95, 0.2, 0.0])))

        result = gtsam.LevenbergMarquardtOptimizer(
            graph, values, gtsam.LevenbergMarquardtParams()).optimize()
        np.testing.assert_allclose(result.atUnit3(M(1)).unitVector(),
                                   [1.0, 0.0, 0.0], atol=1e-6)


if __name__ == "__main__":
    unittest.main()
