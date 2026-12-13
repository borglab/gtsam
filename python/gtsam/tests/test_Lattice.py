"""Python wrapper unit tests for gtsam.Lattice (Schnorr-Euchner, LLL, KZ, MLAMBDA)."""

import unittest
import numpy as np
import gtsam


class TestLattice(unittest.TestCase):
    """Verify Python bindings for gtsam.Lattice, LLL/KZ/MLAMBDA reduction, and K-best search."""

    def test_default_reduction(self):
        """All Python construction paths use MLAMBDA unless overridden."""
        matrix = np.array([[4.0, 1.0], [1.0, 2.0]])
        for construct in (gtsam.Lattice, gtsam.Lattice.FromCovariance,
                          gtsam.Lattice.FromInformation):
            with self.subTest(construct=construct):
                self.assertEqual(construct(matrix).reduction(), gtsam.LatticeReduction.MLAMBDA)
                lll = construct(matrix, gtsam.LatticeReduction.LLL)
                self.assertEqual(lll.reduction(), gtsam.LatticeReduction.LLL)

    def test_reduction_identities_and_predicates(self):
        """All strategies preserve the lattice and satisfy their reduction criteria."""
        rng = np.random.default_rng(123)
        G = rng.normal(size=(6, 6))
        reduction = gtsam.LatticeReduction
        none = reduction.None_ if hasattr(reduction, "None_") else getattr(reduction, "None")
        for red in (none, reduction.LLL, reduction.KZ, reduction.MLAMBDA):
            lat = gtsam.Lattice(G, red)
            W = lat.unimodularTransform()
            G2 = lat.reducedGenerator()
            G3 = lat.lowerTriangular()
            Q = lat.rotation()
            H3 = lat.inverseLowerTriangular()

            self.assertAlmostEqual(abs(float(np.linalg.det(W))), 1.0, places=9)
            self.assertTrue(np.allclose(W, np.round(W), atol=1e-12))
            self.assertTrue(np.allclose(G2, W @ G, atol=1e-9))
            self.assertTrue(np.allclose(G2, G3 @ Q, atol=1e-9))
            self.assertTrue(np.allclose(H3 @ G3, np.eye(6), atol=1e-9))

            if red == gtsam.LatticeReduction.LLL:
                self.assertTrue(lat.isLllReduced(0.99, 1e-8))
            elif red == gtsam.LatticeReduction.KZ:
                self.assertTrue(lat.isKzReduced(1e-7))

    def test_from_covariance_k_closest_integers(self):
        """FromCovariance + kClosestIntegers matches exact Mahalanobis distances across reductions."""
        rng = np.random.default_rng(7)
        A = rng.normal(size=(7, 7))
        Q = A @ A.T + 0.02 * np.eye(7)
        Lambda = np.linalg.inv(Q)
        u_hat = np.array([1.2, -0.7, 3.4, -2.1, 0.55, 1.8, -1.3])

        lat_lll = gtsam.Lattice.FromCovariance(Q, gtsam.LatticeReduction.LLL)
        lat_kz = gtsam.Lattice.FromCovariance(Q, gtsam.LatticeReduction.KZ)

        r_lll = lat_lll.kClosestIntegers(u_hat, 15)
        r_kz = lat_kz.kClosestIntegers(u_hat, 15)

        mlambda = gtsam.Lattice.FromCovariance(Q, gtsam.LatticeReduction.MLAMBDA)
        self.assertEqual(mlambda.reduction(), gtsam.LatticeReduction.MLAMBDA)
        np.testing.assert_array_equal(
            mlambda.kClosestIntegers(u_hat, 2).coordinates, r_lll.coordinates[:2]
        )
        info = gtsam.Lattice.FromInformation(Lambda, gtsam.LatticeReduction.MLAMBDA)
        for lattice in (mlambda, info):
            result = lattice.kClosestIntegers(u_hat, 15)
            np.testing.assert_array_equal(result.coordinates, r_lll.coordinates)
            np.testing.assert_allclose(result.squaredDistances, r_lll.squaredDistances)

        self.assertEqual(r_lll.size(), 15)
        self.assertTrue(np.allclose(r_lll.squaredDistances, r_kz.squaredDistances, atol=1e-9))
        self.assertTrue(np.allclose(r_lll.coordinates, r_kz.coordinates, atol=1e-12))
        self.assertAlmostEqual(float(np.sum(r_kz.weights)), 1.0, places=12)

        for i in range(15):
            du = r_kz.coordinates[i] - u_hat
            self.assertAlmostEqual(float(du @ Lambda @ du), float(r_kz.squaredDistances[i]), places=9)

    def test_shared_reference_ambiguities(self):
        """Check K-best ambiguities with strong common reference noise by enumeration."""
        covariance = np.ones((3, 3)) + np.diag([1e-4, 2e-4, 1.5e-4])
        estimate = np.array([1.19, -2.80, 4.18])
        candidates = np.rint(estimate) + np.indices((9, 9, 9)).reshape(3, -1).T - 4
        residuals = candidates - estimate
        whitened = np.linalg.solve(np.linalg.cholesky(covariance), residuals.T)
        distances = np.sum(whitened**2, axis=0)
        best = np.argsort(distances)[:5]
        # Outside this box at least one residual exceeds 4.5. Its marginal
        # squared distance alone bounds the full Mahalanobis distance below.
        self.assertLess(distances[best[-1]], 4.5**2 / covariance.diagonal().max())
        lattice = gtsam.Lattice.FromCovariance(covariance, gtsam.LatticeReduction.MLAMBDA)
        result = lattice.kClosestIntegers(estimate, 5)
        np.testing.assert_array_equal(result.coordinates, candidates[best])
        np.testing.assert_allclose(result.squaredDistances, distances[best], atol=1e-10)

    def test_shortest_vector_a2(self):
        """Shortest vector on sheared hexagonal A2 lattice has squared norm 1.0."""
        Ghex = np.array([[1.0, 0.0], [0.5, np.sqrt(3.0) / 2.0]])
        shear = np.array([[5.0, 3.0], [3.0, 2.0]])  # det = 1
        lat = gtsam.Lattice(shear @ Ghex, gtsam.LatticeReduction.KZ)
        sv = lat.shortestVector()
        self.assertAlmostEqual(sv.squaredDistance, 1.0, places=10)


if __name__ == "__main__":
    unittest.main()
