"""Python wrapper unit tests for gtsam.Lattice (Schnorr-Euchner, LLL, KZ)."""

import unittest
import numpy as np
import gtsam


class TestLattice(unittest.TestCase):
    """Verify Python bindings for gtsam.Lattice, LLL/KZ reduction, and K-best search."""

    def test_reduction_identities_and_predicates(self):
        """None, LLL, and KZ preserve the lattice and satisfy their reduction criteria."""
        rng = np.random.default_rng(123)
        G = rng.normal(size=(6, 6))
        for red in (gtsam.LatticeReduction.None_, gtsam.LatticeReduction.LLL, gtsam.LatticeReduction.KZ) if hasattr(gtsam.LatticeReduction, "None_") else (getattr(gtsam.LatticeReduction, "None"), gtsam.LatticeReduction.LLL, gtsam.LatticeReduction.KZ):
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
        """FromCovariance + kClosestIntegers matches exact Mahalanobis distances across LLL and KZ."""
        rng = np.random.default_rng(7)
        A = rng.normal(size=(7, 7))
        Q = A @ A.T + 0.02 * np.eye(7)
        Lambda = np.linalg.inv(Q)
        u_hat = np.array([1.2, -0.7, 3.4, -2.1, 0.55, 1.8, -1.3])

        lat_lll = gtsam.Lattice.FromCovariance(Q, gtsam.LatticeReduction.LLL)
        lat_kz = gtsam.Lattice.FromCovariance(Q, gtsam.LatticeReduction.KZ)

        r_lll = lat_lll.kClosestIntegers(u_hat, 15)
        r_kz = lat_kz.kClosestIntegers(u_hat, 15)

        self.assertEqual(r_lll.size(), 15)
        self.assertTrue(np.allclose(r_lll.squaredDistances, r_kz.squaredDistances, atol=1e-9))
        self.assertTrue(np.allclose(r_lll.coordinates, r_kz.coordinates, atol=1e-12))
        self.assertAlmostEqual(float(np.sum(r_kz.weights)), 1.0, places=12)

        for i in range(15):
            du = r_kz.coordinates[i] - u_hat
            self.assertAlmostEqual(float(du @ Lambda @ du), float(r_kz.squaredDistances[i]), places=9)

    def test_shortest_vector_a2(self):
        """Shortest vector on sheared hexagonal A2 lattice has squared norm 1.0."""
        Ghex = np.array([[1.0, 0.0], [0.5, np.sqrt(3.0) / 2.0]])
        shear = np.array([[5.0, 3.0], [3.0, 2.0]])  # det = 1
        lat = gtsam.Lattice(shear @ Ghex, gtsam.LatticeReduction.KZ)
        sv = lat.shortestVector()
        self.assertAlmostEqual(sv.squaredDistance, 1.0, places=10)


if __name__ == "__main__":
    unittest.main()
