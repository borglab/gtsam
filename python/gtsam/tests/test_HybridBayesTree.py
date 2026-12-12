"""
GTSAM Copyright 2010-2019, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415
All Rights Reserved

See LICENSE for the license information

Unit tests for the HybridBayesTree wrapper: mpe() and prune().
Author: Varun Agrawal
"""
# pylint: disable=invalid-name, no-name-in-module, no-member

import unittest

import numpy as np

from gtsam import (DecisionTreeFactor, DiscreteValues, HybridBayesTree,
                   HybridGaussianFactor, HybridGaussianFactorGraph,
                   JacobianFactor, PruneTiePolicy, noiseModel)
from gtsam.symbol_shorthand import M, X
from gtsam.utils.test_case import GtsamTestCase


class TestHybridBayesTree(GtsamTestCase):
    """Unit tests for HybridBayesTree.mpe and HybridBayesTree.prune."""

    @staticmethod
    def bayes_tree(table: str) -> HybridBayesTree:
        """
        Eliminate a hybrid graph on x0 and binary modes m0, m1: a unit prior on
        x0, a unit measurement of x0 whose mean is 2 when m0 = 0 and 0 when
        m0 = 1, and a joint discrete factor on (m0, m1) given by `table`. The
        tree has a discrete root clique on (m0, m1) and a hybrid clique x0 | m0.

        Eliminating x0 weights each mode by exp(-mean**2 / 4), the minimum over
        x0 of x0**2 / 2 + (x0 - mean)**2 / 2, since both modes share one noise
        model. So P(m0, m1) is proportional to table(m0, m1) * weight(m0), with
        weights exp(-1) for m0 = 0 and 1 for m0 = 1.
        """
        model = noiseModel.Isotropic.Sigma(1, 1.0)
        prior = JacobianFactor(X(0), np.eye(1), np.zeros(1), model)
        components = [
            (JacobianFactor(X(0), np.eye(1), np.array([mean]), model), 0.0)
            for mean in (2.0, 0.0)
        ]

        graph = HybridGaussianFactorGraph()
        graph.push_back(prior)
        graph.push_back(HybridGaussianFactor((M(0), 2), components))
        graph.push_back(DecisionTreeFactor([(M(0), 2), (M(1), 2)], table))
        return graph.eliminateMultifrontal()

    @staticmethod
    def root_probability(bayes_tree: HybridBayesTree, mode0: int,
                         mode1: int) -> float:
        """Probability the root clique assigns to (m0, m1) = (mode0, mode1)."""
        assignment = DiscreteValues()
        assignment[M(0)] = mode0
        assignment[M(1)] = mode1
        return bayes_tree[M(0)].conditional().asDiscrete().evaluate(assignment)

    def test_mpe(self):
        """
        With table [1 2 3 4], P(m0, m1) is proportional to
        [e^-1, 2e^-1, 3, 4], so mpe() returns (m0, m1) = (1, 1).
        """
        bayes_tree = self.bayes_tree("1 2 3 4")
        mpe = bayes_tree.mpe()
        self.assertIsInstance(mpe, DiscreteValues)
        self.assertEqual(mpe[M(0)], 1)
        self.assertEqual(mpe[M(1)], 1)

    def test_prune(self):
        """
        Pruning [e^-1, 2e^-1, 3, 4] to 2 assignments with the default tie
        policy keeps (1, 0) and (1, 1), renormalizes them to 3/7 and 4/7,
        removes the m0 = 0 component of x0 | m0, and leaves the MPE unchanged.
        """
        bayes_tree = self.bayes_tree("1 2 3 4")
        self.assertEqual(bayes_tree.size(), 2)
        hybrid = bayes_tree[X(0)].conditional().asHybrid()
        self.assertEqual(hybrid.nrComponents(), 2)
        weight0 = np.exp(-1.0)
        normalizer = 3.0 * weight0 + 7.0
        self.assertAlmostEqual(self.root_probability(bayes_tree, 0, 0),
                               weight0 / normalizer)
        self.assertAlmostEqual(self.root_probability(bayes_tree, 1, 1),
                               4.0 / normalizer)

        bayes_tree.prune(2)

        self.assertAlmostEqual(self.root_probability(bayes_tree, 0, 0), 0.0)
        self.assertAlmostEqual(self.root_probability(bayes_tree, 0, 1), 0.0)
        self.assertAlmostEqual(self.root_probability(bayes_tree, 1, 0),
                               3.0 / 7.0)
        self.assertAlmostEqual(self.root_probability(bayes_tree, 1, 1),
                               4.0 / 7.0)
        hybrid = bayes_tree[X(0)].conditional().asHybrid()
        self.assertTrue(hybrid.pruned())
        self.assertEqual(hybrid.nrComponents(), 1)

        mpe = bayes_tree.mpe()
        self.assertEqual(mpe[M(0)], 1)
        self.assertEqual(mpe[M(1)], 1)

    def test_prune_by_keyword(self):
        """The wrapped parameter names maxNumberLeaves and tiePolicy work."""
        bayes_tree = self.bayes_tree("1 2 3 4")
        bayes_tree.prune(maxNumberLeaves=1, tiePolicy=PruneTiePolicy.Throw)
        self.assertAlmostEqual(self.root_probability(bayes_tree, 1, 1), 1.0)

    def test_prune_tie_policy(self):
        """
        With a uniform table, P(m0, m1) is proportional to [e^-1, e^-1, 1, 1],
        so pruning to 1 has to choose between the equally likely (1, 0) and
        (1, 1). Throw raises RuntimeError and leaves the tree unchanged;
        Ignore keeps one of them with probability 1.
        """
        bayes_tree = self.bayes_tree("1 1 1 1")

        with self.assertRaises(RuntimeError):
            bayes_tree.prune(1, PruneTiePolicy.Throw)
        self.gtsamAssertEquals(bayes_tree, self.bayes_tree("1 1 1 1"))

        bayes_tree.prune(1, PruneTiePolicy.Ignore)
        probabilities = [
            self.root_probability(bayes_tree, mode0, mode1)
            for mode0 in (0, 1) for mode1 in (0, 1)
        ]
        np.testing.assert_allclose(sorted(probabilities), [0, 0, 0, 1])
        self.assertEqual(probabilities[0] + probabilities[1], 0.0)


if __name__ == "__main__":
    unittest.main()
