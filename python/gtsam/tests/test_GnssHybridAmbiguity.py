"""Unit tests for differential GNSS + hybrid integer ambiguity resolution.

Author: Frank Dellaert
"""

import unittest

import numpy as np

import gtsam
from gtsam.examples.gnss import gnss_hybrid_ambiguity as gha
from gtsam.examples.gnss import real_rinex_example as rre


class TestGnssHybridAmbiguity(unittest.TestCase):
    """Verify exact equivalence with DD, LLL unimodularity, K-best sphere decoding, and all scenarios."""

    def test_exact_equivalence_with_classical_dd(self):
        """Both ambiguity gauges recover the classical double-difference float solution."""
        scen = gha.GnssScenario.Atlanta(1, 15.0, code_sigma=0.5, seed=11)
        res_cut = gha.solve_gnss_hybrid(scen, gauge="cut_space", k_best=15)
        res_tree = gha.solve_gnss_hybrid(scen, gauge="spanning_tree", k_best=15)
        x_dd, _ = gha.solve_classical_dd_float(scen, pivot_sat=0)

        err_cut_dd = np.linalg.norm(res_cut.float_positions[1, 0] - x_dd)
        err_tree_dd = np.linalg.norm(res_tree.float_positions[1, 0] - x_dd)
        err_cut_tree = np.linalg.norm(res_cut.float_positions[1, 0] - res_tree.float_positions[1, 0])

        # The three nonlinear solves use ECEF coordinates of order 1e6 m.
        # Allow sub-micrometer roundoff differences across compilers.
        position_tolerance = 1e-7
        self.assertLess(err_cut_dd, position_tolerance)
        self.assertLess(err_tree_dd, position_tolerance)
        self.assertLess(err_cut_tree, position_tolerance)

        # Cycle-space covariances and float means must be identical across gauge choices
        self.assertTrue(np.allclose(res_cut.Q_dd, res_tree.Q_dd, atol=1e-9))
        self.assertTrue(np.allclose(res_cut.N_dd_hat, res_tree.N_dd_hat, atol=1e-8))
        self.assertTrue(np.allclose(res_cut.weights, res_tree.weights, atol=1e-9))

    def test_cut_cycle_orthogonality_and_lll_unimodularity(self):
        """D @ B.T == 0, |det(Z)| == 1, M @ B.T == 0, and LLL reduces condition number."""
        scen = gha.GnssScenario.Atlanta(1, 15.0, satellites=8, code_sigma=0.8, seed=21)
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
        scen_multi = gha.GnssScenario.Atlanta(8, 20.0, code_sigma=0.6, odom_sigma=0.05, seed=7)
        res_multi = gha.solve_gnss_hybrid(scen_multi, gauge="cut_space", k_best=20)
        self.assertTrue(res_multi.map_matches_truth)
        pos_err_m = np.linalg.norm(res_multi.map_positions[1, -1] - scen_multi.true_positions[1, -1])
        self.assertLess(pos_err_m, 0.02)  # cm-level!
        self.assertIsNotNone(res_multi.hybrid_graph)

        # Example 3: Multi-epoch with +7 cycle slip on Rover 1, Sat 2 at epoch 4
        scen_slip = gha.GnssScenario.Atlanta(
            8, 20.0, code_sigma=0.6, odom_sigma=0.05, slips=[(1, 2, 4, +7)], seed=7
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
        scen = gha.GnssScenario.Atlanta(
            6,
            20.0,
            rovers=2,
            code_sigma=0.6,
            odom_sigma=0.05,
            baseline_sigma=0.1,
            seed=31,
        )
        res = gha.solve_gnss_hybrid(scen, gauge="cut_space", k_best=20)
        self.assertEqual(res.D_cycle.shape[0], (3 - 1) * (7 - 1))
        self.assertTrue(res.map_matches_truth)
        for r in (1, 2):
            err = np.linalg.norm(res.map_positions[r, -1] - scen.true_positions[r, -1])
            self.assertLess(err, 0.02)

    def _check_base_cycle_slip(self, n_receivers, rover_slip=0):
        sat, epoch, base_slip = 2, 4, 7
        slips = [(0, sat, epoch, base_slip)]
        if rover_slip:
            slips.append((1, sat, epoch, rover_slip))
        scen = gha.GnssScenario.Atlanta(
            8, 20.0, rovers=n_receivers - 1, code_sigma=0.6, odom_sigma=0.05,
            baseline_sigma=0.1 if n_receivers > 2 else None,
            slips=slips, seed=7 if n_receivers == 2 else 31,
        )
        edges, obs_edges = gha.single_difference_ambiguities(scen)
        res = gha.solve_gnss_hybrid(scen, gauge="cut_space", k_best=20)
        self.assertEqual(len(edges), 8 * (n_receivers - 1))
        self.assertEqual(res.D_cycle.shape, (7 * (n_receivers - 1), len(edges)))
        self.assertTrue(res.map_matches_truth)

        for r in range(1, n_receivers):
            before = obs_edges[(r, sat, epoch - 1, 0)]
            after = obs_edges[(r, sat, epoch, 0)]
            self.assertNotEqual(edges[before].key, edges[after].key)
            expected_jump = (rover_slip if r == 1 else 0) - base_slip
            self.assertEqual(edges[after].true_integer - edges[before].true_integer,
                             expected_jump)
            for other in range(scen.n_satellites):
                if other != sat:
                    self.assertEqual(obs_edges[(r, other, epoch - 1, 0)],
                                     obs_edges[(r, other, epoch, 0)])

            # The difference of the two tracking arcs is an integer cycle.
            contrast = np.zeros(len(edges))
            contrast[after], contrast[before] = 1., -1.
            coefficients = np.linalg.lstsq(res.D_cycle.T, contrast, rcond=None)[0]
            np.testing.assert_allclose(res.D_cycle.T @ coefficients, contrast, atol=1e-10)
            self.assertAlmostEqual(coefficients @ res.dd_candidates[0], expected_jump)
            self.assertLess(np.linalg.norm(res.map_positions[r, -1] - scen.true_positions[r, -1]), 0.02)

    def test_base_cycle_slip_single_rover(self):
        self._check_base_cycle_slip(2)

    def test_base_cycle_slip_multi_rover(self):
        # Both rovers split on a base slip, including a simultaneous rover slip.
        for rover_slip in (0, 4):
            with self.subTest(rover_slip=rover_slip):
                self._check_base_cycle_slip(3, rover_slip)

    def test_base_dropout_starts_new_single_difference_arc(self):
        scen = gha.GnssScenario.Atlanta(
            8, 20.0, odom_sigma=0.05, dropouts=[(0, 2, 3, 3)], seed=7,
        )
        edges, obs_edges = gha.single_difference_ambiguities(scen)
        self.assertNotIn((1, 2, 3, 0), obs_edges)
        self.assertNotEqual(obs_edges[(1, 2, 2, 0)], obs_edges[(1, 2, 4, 0)])
        self.assertEqual(len(edges), 8)
        res = gha.solve_gnss_hybrid(scen, gauge="cut_space", k_best=20)
        self.assertTrue(res.map_matches_truth)

    def test_dual_frequency_motion(self):
        """The notebook resolves seven cycles per band over a moving trajectory."""
        data = gha.GnssScenario.Atlanta(
            10, 12.0, satellites=8, dual_frequency=True, code_sigma=0.8,
            odom_sigma=0.04, seed=55,
        )
        self.assertTrue(np.all(np.linalg.norm(
            data.true_sat_pos[:, -1] - data.true_sat_pos[:, 0], axis=1
        ) > 1e5))
        result = gha.solve_gnss_hybrid(data)
        self.assertEqual(len(result.D_cycle), 14)
        self.assertTrue(result.map_matches_truth)
        self.assertLess(np.linalg.norm(result.map_positions[1, -1] - data.true_positions[1, -1]), 0.02)

    def test_canyon_reacquisition_and_prefixes(self):
        """The showcase loses three links and splits five arcs on each band."""
        data = gha.GnssScenario.Atlanta(
            16,
            12.0,
            satellites=8,
            dual_frequency=True,
            code_sigma=0.8,
            odom_sigma=0.04,
            seed=55,
            dropouts=[(1, 3, 5, 9), (1, 5, 5, 9), (1, 6, 6, 10)],
            slips=[(1, 1, 6, 11), (1, 2, 10, -5)],
        )
        self.assertEqual(len(data.amb_edges), 42)
        for f in range(2):
            def arc(s, t):
                return data.amb_edges[data.obs_amb_edge[1, s, t, f]]

            for s, start in [(3, 5), (5, 5), (6, 6)]:
                for t in range(start, start + 5):
                    self.assertNotIn((1, s, t, f), data.obs_amb_edge)
                    with self.assertRaises(KeyError):
                        data.observation((1, s, t, f))
                    self.assertIsInstance(data.observation((0, s, t, f)), gtsam.GnssObservation)
                self.assertNotEqual(arc(s, start - 1).key, arc(s, start + 5).key)
            for s, t, jump in [(1, 6, 11), (2, 10, -5)]:
                self.assertEqual(arc(s, t).true_integer - arc(s, t - 1).true_integer, jump)
        for n, count in [(5, 32), (7, 34), (11, 40), (16, 42)]:
            prefix = gha.slice_scenario(data, n)
            self.assertEqual(len(prefix.amb_edges), count)
            self.assertEqual(set(prefix.obs_amb_edge.values()), set(range(count)))
            for key, index in prefix.obs_amb_edge.items():
                self.assertLess(key[2], n)
                self.assertEqual(prefix.amb_edges[index].key, data.amb_edges[data.obs_amb_edge[key]].key)
        solution = gha.solve_gnss_hybrid(data, build_gtsam_hybrid=False)
        self.assertEqual(len(solution.D_cycle), 24)
        self.assertTrue(solution.map_matches_truth)

    def test_real_rinex_sagnac_and_satellite_clock_conventions(self):
        """real_rinex_example returns transmit-frame positions and removes -c*(b_s,R - b_s,B)."""
        # Synthetic broadcast ephemeris at realistic GPS orbital radius with nonzero inclination and af1
        eph_base = dict(
            prn=1, toc=0.0, af0=1.2e-4, af1=2.0e-8, af2=0.0,
            crs=0.0, deln=0.0, M0=0.4,
            cuc=0.0, e=0.01, cus=0.0, sqrtA=np.sqrt(26560e3),
            toe=0.0, cic=0.0, OMG0=0.8, cis=0.0,
            i0=0.96, crc=0.0, omg=0.3, OMGd=-8.0e-9,
            idot=0.0, svh=0.0, tgd=0.0,
        )
        eph_sat2 = dict(eph_base, prn=2, M0=1.9, OMG0=2.3, af0=-0.7e-4, af1=-1.5e-8)
        ephs = {1: [eph_base], 2: [eph_sat2]}

        base_rx = np.array([-2694210.0, -4295090.0, 3860510.0])
        rover_rx = base_rx + np.array([4200.0, -3500.0, 2100.0])  # ~5.86 km baseline
        base_pt = gtsam.Point3(*base_rx)
        rover_pt = gtsam.Point3(*rover_rx)
        t_rx = 100.0

        def rotated_range(pos_tx, rx):
            tau = np.linalg.norm(pos_tx - rx) / rre.C_LIGHT
            theta = rre.OMGE_GPS * tau
            ct, st = np.cos(theta), np.sin(theta)
            pos_rx = np.array([
                ct * pos_tx[0] + st * pos_tx[1],
                -st * pos_tx[0] + ct * pos_tx[1],
                pos_tx[2],
            ])
            return float(np.linalg.norm(pos_rx - rx))

        # 1. Verify sat_pos_clk returns unrotated transmit-frame position so GTSAM's internal
        # first-order Sagnac matches an explicitly rotated receive-frame geometric range.
        pos_b1, sclk_b1 = rre.sat_pos_clk(ephs, 1, t_rx, 2.2e7)
        pos_r1, sclk_r1 = rre.sat_pos_clk(ephs, 1, t_rx, 2.2e7 + 4000.0)
        self.assertNotAlmostEqual(sclk_r1, sclk_b1, places=15)

        # A satellite clock bias shifts the pseudorange, but the signal leaves the same position.
        bias = 6e-4
        unbiased = {1: [dict(eph_base, af0=0.0, af1=0.0)]}
        biased = {1: [dict(eph_base, af0=bias, af1=0.0)]}
        expected, _ = rre.sat_pos_clk(unbiased, 1, t_rx, 2.2e7)
        actual, _ = rre.sat_pos_clk(biased, 1, t_rx, 2.2e7 - rre.C_LIGHT * bias)
        np.testing.assert_allclose(actual, expected, rtol=0, atol=1e-6)

        vals_spp = gtsam.Values()
        vals_spp.insert(0, base_pt)
        vals_spp.insert(1, 0.0)
        pf = gtsam.PseudorangeFactor(0, 1)
        pf.add(gtsam.gnss.Pseudorange(gtsam.Point3(*pos_b1), 0.0), rotated_range(pos_b1, base_rx), 1.0)
        self.assertLess(abs(float(pf.unwhitenedError(vals_spp)[0])), 1e-4)

        vals_dd = gtsam.Values()
        vals_dd.insert(0, rover_pt)
        dd_geo = gtsam.DoubleDifferencePseudorangeFactor(0)
        pos_b2, _ = rre.sat_pos_clk(ephs, 2, t_rx, 2.1e7)
        pos_r2, _ = rre.sat_pos_clk(ephs, 2, t_rx, 2.1e7 - 3000.0)
        dd_geo.add(
            gtsam.gnss.DifferencedPseudorange(base_pt, gtsam.Point3(*pos_b1), gtsam.Point3(*pos_r1)),
            rotated_range(pos_r1, rover_rx) - rotated_range(pos_b1, base_rx), 1.0,
        )
        dd_geo.add(
            gtsam.gnss.DifferencedPseudorange(base_pt, gtsam.Point3(*pos_b2), gtsam.Point3(*pos_r2)),
            rotated_range(pos_r2, rover_rx) - rotated_range(pos_b2, base_rx), 1.0,
        )
        self.assertLess(float(np.linalg.norm(dd_geo.unwhitenedError(vals_dd))), 1e-5)

        # 2. Verify differential satellite clock sign (+c*(sclk_r - sclk_b)) gives zero residual
        # on noise-free raw observations synthesized using z = g + c*(b_rx - b_sat) [+ lam*N].
        b_rx_base = 1.2e-6
        b_rx_rover = -3.4e-6
        sclk_pairs = [
            (pos_b1, pos_r1, 5.0e-5, 5.0e-5 + 0.01 / rre.C_LIGHT, 12.0, 17.0),
            (pos_b2, pos_r2, -2.0e-5, -2.0e-5 - 0.02 / rre.C_LIGHT, -4.0, 9.0),
        ]
        code_ok = gtsam.DoubleDifferencePseudorangeFactor(0)
        code_bad = gtsam.DoubleDifferencePseudorangeFactor(0)
        phase_ok = gtsam.DoubleDifferenceCarrierPhaseFactor(0)
        vals_dd.insert(10, 0.0)
        vals_dd.insert(11, 0.0)

        for idx, (sp_b, sp_r, sb, sr, nb, nr) in enumerate(sclk_pairs):
            def raw_range(sp, rx):
                pf_tmp = gtsam.PseudorangeFactor(0, 1)
                pf_tmp.add(gtsam.gnss.Pseudorange(gtsam.Point3(*sp), 0.0), 0.0, 1.0)
                v_tmp = gtsam.Values()
                v_tmp.insert(0, gtsam.Point3(*rx))
                v_tmp.insert(1, 0.0)
                return float(pf_tmp.unwhitenedError(v_tmp)[0])

            dp_model = gtsam.gnss.DifferencedPseudorange(base_pt, gtsam.Point3(*sp_b), gtsam.Point3(*sp_r))
            cp_model = gtsam.gnss.DifferencedCarrierPhase.WithGpsL1(base_pt, gtsam.Point3(*sp_b), gtsam.Point3(*sp_r))
            pr_b = raw_range(sp_b, base_rx) + rre.C_LIGHT * (b_rx_base - sb)
            pr_r = raw_range(sp_r, rover_rx) + rre.C_LIGHT * (b_rx_rover - sr)
            cp_b = raw_range(sp_b, base_rx) + rre.C_LIGHT * (b_rx_base - sb) + cp_model.wavelength * nb
            cp_r = raw_range(sp_r, rover_rx) + rre.C_LIGHT * (b_rx_rover - sr) + cp_model.wavelength * nr

            code_ok.add(dp_model, rre.sd_measurement_from_raw(pr_r, pr_b, sr, sb), 1.0)
            code_bad.add(dp_model, (pr_r - pr_b) - rre.C_LIGHT * (sr - sb), 1.0)
            phase_ok.add(10 + idx, cp_model, rre.sd_measurement_from_raw(cp_r, cp_b, sr, sb), 0.01)
            vals_dd.update(10 + idx, nr - nb)

        self.assertLess(float(np.linalg.norm(code_ok.unwhitenedError(vals_dd))), 1e-8)
        self.assertLess(float(code_ok.error(vals_dd)), 1e-15)
        self.assertLess(float(np.linalg.norm(phase_ok.unwhitenedError(vals_dd))), 1e-6)
        self.assertLess(float(phase_ok.error(vals_dd)), 1e-12)
        self.assertGreater(float(np.linalg.norm(code_bad.unwhitenedError(vals_dd))), 0.01)


if __name__ == "__main__":
    unittest.main()
