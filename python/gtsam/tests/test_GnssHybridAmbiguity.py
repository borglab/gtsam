"""Unit tests for differential GNSS + hybrid integer ambiguity resolution.

Author: Frank Dellaert
"""

import os
import sys
import unittest
import numpy as np
import gtsam

# Ensure local python examples are importable
sys.path.insert(0, os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "examples", "navigation")))
import gnss_hybrid_ambiguity as gha


class TestGnssHybridAmbiguity(unittest.TestCase):
    """Verify exact equivalence with DD, LLL unimodularity, K-best sphere decoding, and all scenarios."""

    def test_exact_equivalence_with_classical_dd(self):
        """Both ambiguity gauges recover the classical double-difference float solution."""
        scen = gha.simulate_gnss_scenario(
            n_satellites=7, n_epochs=1, n_receivers=2,
            sigma_code=0.5, sigma_phase=0.004, seed=11,
        )
        res_cut = gha.solve_gnss_hybrid(scen, gauge="cut_space", k_best=15)
        res_tree = gha.solve_gnss_hybrid(scen, gauge="spanning_tree", k_best=15)
        x_dd, _ = gha.solve_classical_dd_float(scen, pivot_sat=0)

        err_cut_dd = np.linalg.norm(res_cut.float_positions[1, 0] - x_dd)
        err_tree_dd = np.linalg.norm(res_tree.float_positions[1, 0] - x_dd)
        err_cut_tree = np.linalg.norm(res_cut.float_positions[1, 0] - res_tree.float_positions[1, 0])

        self.assertLess(err_cut_dd, 1e-7)
        self.assertLess(err_tree_dd, 1e-7)
        self.assertLess(err_cut_tree, 1e-8)

        # Cycle-space covariances and float means must be identical across gauge choices
        self.assertTrue(np.allclose(res_cut.Q_dd, res_tree.Q_dd, atol=1e-9))
        self.assertTrue(np.allclose(res_cut.N_dd_hat, res_tree.N_dd_hat, atol=1e-8))
        self.assertTrue(np.allclose(res_cut.weights, res_tree.weights, atol=1e-9))

    def test_cut_cycle_orthogonality_and_lll_unimodularity(self):
        """D @ B.T == 0, |det(Z)| == 1, M @ B.T == 0, and LLL reduces condition number."""
        scen = gha.simulate_gnss_scenario(
            n_satellites=8, n_epochs=1, n_receivers=2,
            sigma_code=0.8, sigma_phase=0.004, seed=21,
        )
        res = gha.solve_gnss_hybrid(scen, gauge="cut_space", k_best=20)

        # Exact orthogonality of cycle space and cut space
        self.assertTrue(np.array_equal(res.D_cycle @ res.B_cut.T, np.zeros((res.D_cycle.shape[0], res.B_cut.shape[0]), dtype=int)))
        self.assertTrue(np.array_equal(res.M_combined @ res.B_cut.T, np.zeros((res.M_combined.shape[0], res.B_cut.shape[0]), dtype=int)))

        # Unimodularity of Z
        det_z = round(float(np.linalg.det(res.Z_lll.astype(float))))
        self.assertIn(det_z, (-1, 1))

        # LLL should significantly reduce condition number
        cond_before = np.linalg.cond(res.Q_dd)
        cond_after = np.linalg.cond(res.Q_z)
        self.assertLess(cond_after, cond_before)

    def test_k_best_sphere_decoder_exact_vs_bruteforce(self):
        """C++ gtsam.Lattice K-best Schnorr-Euchner search matches brute-force on a sheared 3D lattice."""
        A = np.array([[1.0, 2.3, -1.7], [0.0, 0.35, 0.8], [0.0, 0.0, 0.25]])
        Q = A @ A.T
        u_hat = np.array([1.42, -0.37, 0.61])

        k_best = 10
        lat = gtsam.Lattice.FromCovariance(Q, gtsam.LatticeReduction.LLL)
        kres = lat.kClosestIntegers(u_hat, k_best)
        energies = 0.5 * np.asarray(kres.squaredDistances, dtype=float)
        weights = np.asarray(kres.weights, dtype=float)

        # Brute-force over a generous integer box around round(u_hat)
        Q_inv = np.linalg.inv(Q)
        center = np.round(u_hat).astype(int)
        all_pts = []
        for i in range(-12, 13):
            for j in range(-12, 13):
                for k in range(-12, 13):
                    v = center + np.array([i, j, k])
                    e = 0.5 * float((v - u_hat) @ Q_inv @ (v - u_hat))
                    all_pts.append((e, v))
        all_pts.sort(key=lambda item: item[0])
        bf_energies = np.array([e for e, _ in all_pts[:k_best]])

        self.assertTrue(np.allclose(energies, bf_energies, atol=1e-10))
        self.assertAlmostEqual(float(np.sum(weights)), 1.0, places=12)

    def test_multi_epoch_and_cycle_slip_recovery(self):
        """Multi-epoch recovers exact integers; cycle slip spawns 2-cycle and recovers exact +7 jump."""
        # Example 2: Multi-epoch continuous lock
        scen_multi = gha.simulate_gnss_scenario(
            n_satellites=7, n_epochs=8, n_receivers=2, dt_sec=20.0,
            sigma_code=0.6, sigma_phase=0.004, odom_sigma=0.05, seed=7,
        )
        res_multi = gha.solve_gnss_hybrid(scen_multi, gauge="cut_space", k_best=20)
        self.assertTrue(res_multi.map_matches_truth)
        pos_err_m = np.linalg.norm(res_multi.map_positions[1, -1] - scen_multi.true_positions[1, -1])
        self.assertLess(pos_err_m, 0.02)  # cm-level!
        self.assertIsNotNone(res_multi.hybrid_graph)

        # Example 3: Multi-epoch with +7 cycle slip on Rover 1, Sat 2 at epoch 4
        scen_slip = gha.simulate_gnss_scenario(
            n_satellites=7, n_epochs=8, n_receivers=2, dt_sec=20.0,
            sigma_code=0.6, sigma_phase=0.004, odom_sigma=0.05,
            slips=[(1, 2, 4, +7)], seed=7,
        )
        # Should have 1 extra ambiguity edge and 1 extra integer cycle!
        self.assertEqual(len(scen_slip.amb_edges), len(scen_multi.amb_edges) + 1)
        res_slip = gha.solve_gnss_hybrid(scen_slip, gauge="cut_space", k_best=20)
        self.assertEqual(res_slip.D_cycle.shape[0], res_multi.D_cycle.shape[0] + 1)
        self.assertTrue(res_slip.map_matches_truth)
        slip_pos_err = np.linalg.norm(res_slip.map_positions[1, -1] - scen_slip.true_positions[1, -1])
        self.assertLess(slip_pos_err, 0.02)

    def test_multi_rover_network(self):
        """Multi-rover (R=3: Base + 2 Rovers, S=7) recovers all (3-1)*(7-1)=12 integer cycles."""
        scen = gha.simulate_gnss_scenario(
            n_satellites=7, n_epochs=6, n_receivers=3, dt_sec=20.0,
            sigma_code=0.6, sigma_phase=0.004, odom_sigma=0.05, baseline_sigma=0.1, seed=31,
        )
        res = gha.solve_gnss_hybrid(scen, gauge="cut_space", k_best=20)
        self.assertEqual(res.D_cycle.shape[0], (3 - 1) * (7 - 1))
        self.assertTrue(res.map_matches_truth)
        for r in (1, 2):
            err = np.linalg.norm(res.map_positions[r, -1] - scen.true_positions[r, -1])
            self.assertLess(err, 0.02)


if __name__ == "__main__":
    unittest.main()
