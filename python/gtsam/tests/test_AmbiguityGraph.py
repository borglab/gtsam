"""Unit tests for gtsam.AmbiguityGraph and gtsam.AmbiguityCutSpaceFactor.

Author: Frank Dellaert
"""

import gc
import math
import unittest
import numpy as np
import gtsam
from gtsam.symbol_shorthand import N, X


class TestAmbiguityGraph(unittest.TestCase):
    """Tests for AmbiguityGraph, AmbiguityCutSpaceFactor, and MAP/hybrid resolution."""

    def test_bipartite_orthogonality_and_cycle_slip(self):
        """D @ B.T == 0 on multi-rover, dual-frequency graph with a cycle slip."""
        R, S, F = 3, 5, 2
        edges = []
        for f in range(F):
            for r in range(R):
                for s in range(S):
                    edges.append(gtsam.AmbiguityEdge(r, s, f, N(len(edges))))
        # Add parallel cycle-slip edge on (r=1, s=2, f=0)
        edges.append(gtsam.AmbiguityEdge(1, 2, 0, N(len(edges))))

        amb_graph = gtsam.AmbiguityGraph(edges)
        D = np.asarray(amb_graph.cycleBasis(), dtype=float)
        B = np.asarray(amb_graph.cutBasis(), dtype=float)
        self.assertEqual(D.shape, (F * (R - 1) * (S - 1) + 1, len(edges)))
        self.assertEqual(B.shape, (F * (R + S - 1), len(edges)))
        self.assertTrue(np.allclose(D @ B.T, 0.0, atol=1e-12))
        self.assertEqual(amb_graph.cutSpaceFactors(1.0).size(), B.shape[0])

    def test_batch_and_isam2_dd_resolution_map_and_hybrid(self):
        """MAP resolve() and opt-in resolveHybrid() fix exact DD integers for batch and ISAM2."""
        S, T = 7, 3
        lam_l1 = 299792458.0 / 1575.42e6
        base = np.array([1112000.0, -4840000.0, 3980000.0])
        rover = np.array([1112140.2, -4840095.6, 3980052.4])
        true_n = [4 * s - 9 for s in range(S)]

        edges = []
        for s in range(S):
            edges.append(gtsam.AmbiguityEdge(0, s, 0, N(100 + s)))
            edges.append(gtsam.AmbiguityEdge(1, s, 0, N(s)))
        amb_graph = gtsam.AmbiguityGraph(edges)

        batch_graph = gtsam.NonlinearFactorGraph()
        init = gtsam.Values()
        init.insert(X(1), gtsam.Point3(*(rover + np.array([1.5, -1.2, 0.9]))))
        for s in range(S):
            init.insert(N(100 + s), 0.0)
            init.insert(N(s), 0.0)
            batch_graph.add(gtsam.PriorFactorDouble(
                N(100 + s), 0.0, gtsam.noiseModel.Isotropic.Sigma(1, 1e-6)
            ))
        batch_graph.add(gtsam.PriorFactorDouble(
            N(0), 0.0, gtsam.noiseModel.Isotropic.Sigma(1, 1.0)
        ))

        isam_params = gtsam.ISAM2Params()
        isam_params.setFactorization("QR")
        isam = gtsam.ISAM2(isam_params)

        for t in range(T):
            sats = []
            for s in range(S):
                az = 2.0 * np.pi * s / S + 0.18 * t
                el = 0.35 + 0.09 * (s % 4) + 0.03 * t
                rxy = 26560e3 * np.cos(el)
                sats.append(np.array([rxy * np.cos(az), rxy * np.sin(az), 26560e3 * np.sin(el)]))

            step_graph = gtsam.NonlinearFactorGraph()
            step_init = gtsam.Values()
            if t == 0:
                step_graph.push_back(batch_graph)
                step_init = init

            def geodist(sat, rx):
                omega_e = 7.2921151467e-5
                c_light = 299792458.0
                return float(np.linalg.norm(sat - rx) + omega_e * (sat[0] * rx[1] - sat[1] * rx[0]) / c_light)

            rb0 = geodist(sats[0], base)
            rr0 = geodist(sats[0], rover)
            p_s0 = gtsam.Point3(*sats[0])
            p_base = gtsam.Point3(*base)
            for s in range(1, S):
                rbs = geodist(sats[s], base)
                rrs = geodist(sats[s], rover)
                p_ss = gtsam.Point3(*sats[s])
                noise_c = 0.15 * np.sin(2.1 * s + 3.1 * t)
                noise_p = 0.0015 * np.cos(1.7 * s + 2.3 * t)
                f_pr = gtsam.DoubleDifferencePseudorangeFactor(
                    X(1), rr0, rb0, rrs + noise_c, rbs, p_s0, p_ss, p_s0, p_ss,
                    p_base, gtsam.noiseModel.Isotropic.Sigma(1, 0.5),
                )
                f_cp = gtsam.DoubleDifferenceCarrierPhaseFactor(
                    X(1), N(0), N(s), rr0 + lam_l1 * true_n[0], rb0,
                    rrs + lam_l1 * true_n[s] + noise_p, rbs, p_s0, p_ss, p_s0,
                    p_ss, p_base, lam_l1, gtsam.noiseModel.Isotropic.Sigma(1, 0.004),
                )
                batch_graph.add(f_pr)
                batch_graph.add(f_cp)
                step_graph.add(f_pr)
                step_graph.add(f_cp)
            isam.update(step_graph, step_init)

        batch_est = gtsam.GaussNewtonOptimizer(batch_graph, init).optimize()
        isam_est = isam.calculateEstimate()

        target_keys = gtsam.KeyVector([X(1)])
        res_batch = amb_graph.resolve(batch_graph, batch_est, target_keys)
        res_isam = amb_graph.resolve(isam, isam_est, target_keys)

        true_edge_n = np.zeros(len(edges))
        for s in range(S):
            true_edge_n[2 * s + 1] = true_n[s]
        true_cycles = np.asarray(amb_graph.cycleBasis(), dtype=float) @ true_edge_n

        self.assertTrue(math.isnan(res_batch.secondSquaredDistance))
        self.assertTrue(math.isnan(res_isam.secondSquaredDistance))
        self.assertTrue(np.allclose(res_batch.integerCycles, true_cycles, atol=1e-9))
        self.assertTrue(np.allclose(res_isam.integerCycles, true_cycles, atol=1e-9))
        self.assertLess(np.linalg.norm(res_batch.targetState - rover), 0.01)
        self.assertLess(np.linalg.norm(res_isam.targetState - rover), 0.01)

        # Opt-in runner-up squared distance and hybrid posterior
        res_batch2 = amb_graph.resolve(
            batch_graph, batch_est, target_keys, True, gtsam.LatticeReduction.KZ
        )
        self.assertTrue(math.isfinite(res_batch2.secondSquaredDistance))
        self.assertGreater(res_batch2.secondSquaredDistance, res_batch2.squaredDistance)

        hyb = amb_graph.resolveHybrid(batch_graph, batch_est, target_keys, 20)
        self.assertTrue(np.allclose(hyb.integerCandidates[0], true_cycles, atol=1e-9))
        self.assertEqual(hyb.posterior.mpe()[hyb.modeKey[0]], 0)
        self.assertTrue(np.allclose(hyb.posterior.optimize().continuous().at(X(1)), res_batch.targetState, atol=1e-9))
        self.assertTrue(np.allclose(hyb.bieState(), res_batch.targetState, atol=1e-6))

    def test_overlapping_unsorted_high_keys_and_hybrid_mixture_lifetime(self):
        """Tests Defect #1 overlap, high-valued keys, nontrivial hybrid mixture, and lifetimes."""
        k_n0 = gtsam.symbol('n', (1 << 40) + 1)
        k_n1 = gtsam.symbol('n', (1 << 40) + 2)
        k_hi = gtsam.symbol('x', (1 << 40) + 9)
        k_lo = X(2)

        with self.assertRaises(ValueError):
            gtsam.AmbiguityGraph([
                gtsam.AmbiguityEdge(0, 0, 0, k_n0),
                gtsam.AmbiguityEdge(0, 1, 0, k_n0),
            ])

        amb_graph = gtsam.AmbiguityGraph([
            gtsam.AmbiguityEdge(0, 0, 0, k_n0),
            gtsam.AmbiguityEdge(0, 0, 0, k_n1),
        ])

        graph = gtsam.NonlinearFactorGraph()
        init = gtsam.Values()
        init.insert(k_n0, 0.1)
        init.insert(k_n1, 0.2)
        init.insert(k_hi, np.array([3.0, -1.0]))
        init.insert(k_lo, 5.0)
        graph.add(gtsam.PriorFactorDouble(k_n0, 0.1, gtsam.noiseModel.Isotropic.Sigma(1, 1.0)))
        graph.add(gtsam.PriorFactorDouble(k_n1, 0.2, gtsam.noiseModel.Isotropic.Sigma(1, 2.0)))
        graph.add(gtsam.PriorFactorVector(k_hi, np.array([3.0, -1.0]), gtsam.noiseModel.Isotropic.Sigma(2, 0.5)))
        graph.add(gtsam.PriorFactorDouble(k_lo, 5.0, gtsam.noiseModel.Isotropic.Sigma(1, 0.25)))

        est = gtsam.GaussNewtonOptimizer(graph, init).optimize()

        with self.assertRaises(ValueError):
            amb_graph.resolve(graph, est, gtsam.KeyVector([k_n1, k_n1]))

        res_overlap = amb_graph.resolve(graph, est, gtsam.KeyVector([k_n1]))
        self.assertAlmostEqual(float(res_overlap.targetState[0]), 0.12, places=12)
        self.assertAlmostEqual(float(res_overlap.targetCovariance[0, 0]), 0.8, places=12)

        # Full cycle targets succeed in resolve() (PSD covariance) but are rejected in resolveHybrid().
        res_full_cycle = amb_graph.resolve(graph, est, gtsam.KeyVector([k_n1, k_n0]))
        self.assertTrue(np.allclose(res_full_cycle.targetState, [0.12, 0.12], atol=1e-12))
        self.assertTrue(np.allclose(res_full_cycle.targetCovariance, 0.8 * np.ones((2, 2)), atol=1e-12))
        with self.assertRaises(ValueError):
            amb_graph.resolveHybrid(graph, est, gtsam.KeyVector([k_n1, k_n0]), 3)

        # Unsorted high-valued keys + nontrivial hybrid mixture (u_hat = 0.1, var = 5.0)
        hyb = amb_graph.resolveHybrid(graph, est, gtsam.KeyVector([k_n1, k_hi, k_lo]), 5)
        del amb_graph, graph, est
        gc.collect()

        mpe = hyb.posterior.mpe()
        self.assertEqual(mpe[hyb.modeKey[0]], 0)
        chosen = hyb.posterior.choose(mpe)
        self.assertAlmostEqual(float(chosen.optimize().at(k_n1)[0]), 0.12, places=10)
        opt_cont = hyb.posterior.optimize().continuous()
        self.assertTrue(np.allclose(opt_cont.at(k_hi), [3.0, -1.0], atol=1e-10))
        self.assertAlmostEqual(float(opt_cont.at(k_lo)[0]), 5.0, places=10)
        disc_marg = hyb.posterior.discreteMarginal()
        probs = []
        for m in range(5):
            dv = gtsam.DiscreteValues()
            dv[hyb.modeKey[0]] = m
            probs.append(disc_marg.evaluate(dv))
        self.assertAlmostEqual(sum(probs), 1.0, places=10)
        sample = hyb.posterior.sample()
        self.assertTrue(sample.continuous().exists(k_hi))
        self.assertTrue(sample.continuous().exists(k_lo))
        # BIE differs from MAP because var(u) = 5.0 spreads mass over multiple integers.
        self.assertGreater(abs(float(hyb.bieState()[0]) - 0.12), 1e-2)

    def test_frontend_map_default_vs_opt_in_ratio_and_par(self):
        """Distinguishes MAP default from opt-in ratio validation, PAR singularity recovery, and ties."""
        from gtsam.examples.navigation.gnss_frontend import _resolve_grouped_sd_lattice

        x_float = np.zeros(3)
        p_xn = np.array([[1.0, 0.0, 0.0, 0.0],
                         [0.0, 1.0, 0.0, 0.0],
                         [0.0, 0.0, 1.0, 0.0]])
        group_ids = [("G", 0)] * 4
        elevations = [1.2, 0.8, 0.6, 0.4]

        # Low-ratio case: u_hat = [0.42, 0.42, 0.42] with identity covariance.
        # MAP (ratio_thresh=None) returns the full 3-difference fix, whereas
        # opt-in ratio_thresh=3.0 rejects it.
        n_low_ratio = np.array([0.0, 0.42, 0.42, 0.42])
        q_eye = np.eye(4)
        nb_map, x_map = _resolve_grouped_sd_lattice(
            x_float, n_low_ratio, p_xn, q_eye, group_ids, elevations
        )
        self.assertEqual(nb_map, 3)
        self.assertIsNotNone(x_map)

        nb_val, x_val = _resolve_grouped_sd_lattice(
            x_float, n_low_ratio, p_xn, q_eye, group_ids, elevations,
            ratio_thresh=3.0,
        )
        self.assertEqual(nb_val, 0)
        self.assertIsNone(x_val)

        # 5-satellite regression: Q_n = diag(1, 0, 0, 1, 1), index 0 is highest-el ref,
        # index 1 is lowest-el. Initial 4-diff Q_diff is singular; dropping index 1
        # yields a 3-diff SPD system that fixes cleanly under both MAP and ratio_thresh=3.0.
        n_float = np.array([0.0, 2.0, 3.0, 4.0, 5.0])
        q_n = np.diag([1.0, 0.0, 0.0, 1.0, 1.0])
        p_xn5 = np.zeros((3, 5))
        group_ids5 = [("G", 0)] * 5
        elevations5 = [1.2, 0.3, 0.6, 0.8, 1.0]

        nb, x_fixed = _resolve_grouped_sd_lattice(
            x_float, n_float, p_xn5, q_n, group_ids5, elevations5,
            ratio_thresh=3.0,
        )
        self.assertEqual(nb, 3)
        self.assertIsNotNone(x_fixed)
        self.assertTrue(np.allclose(x_fixed, x_float))

        # Half-integer tie: d2[0] == d2[1] (even with tiny scale 1e-14) must be rejected.
        n_tie = np.array([0.0, 0.5, 0.5, 0.5])
        q_tiny = 1e-14 * np.eye(4)
        nb_tie, x_tie = _resolve_grouped_sd_lattice(
            x_float, n_tie, np.zeros((3, 4)), q_tiny,
            group_ids, elevations, ratio_thresh=3.0,
        )
        self.assertEqual(nb_tie, 0)
        self.assertIsNone(x_tie)

    def test_z_space_par(self):
        """Tests Lattice.bootstrappedSuccessRate and AmbiguityGraph.resolvePartial."""
        cov = np.diag([1.0, 0.04, 0.0025])
        lat = gtsam.Lattice.FromCovariance(cov, gtsam.LatticeReduction.None_) if hasattr(
            gtsam.LatticeReduction, "None_"
        ) else gtsam.Lattice.FromCovariance(cov, gtsam.LatticeReduction.MLAMBDA)
        self.assertLessEqual(lat.bootstrappedSuccessRate(0), lat.bootstrappedSuccessRate(1) + 1e-12)
        self.assertAlmostEqual(lat.bootstrappedSuccessRate(3), 1.0, places=12)

        # 4 parallel cycle-slip pairs on receiver 0 -> 4 fundamental 2-cycles
        edges = [
            gtsam.AmbiguityEdge(0, s, 0, N(s)) for s in range(4)
        ] + [
            gtsam.AmbiguityEdge(0, s, 0, N(10 + s)) for s in range(4)
        ]
        amb_graph = gtsam.AmbiguityGraph(edges)
        D = amb_graph.cycleBasis()
        self.assertEqual(D.shape[0], 4)

        x_true = np.array([10.0, -5.0, 2.0])
        u_true = np.array([3.0, -2.0, 5.0, 1.0])
        dirs = [
            np.array([1.0, 0.0, 0.2]),
            np.array([0.0, 1.0, 0.3]),
            np.array([-0.6, 0.4, 0.7]),
            np.array([0.5, -0.7, 0.5]),
        ]
        dirs = [d / np.linalg.norm(d) for d in dirs]
        lam = 0.19

        fg = amb_graph.cutSpaceFactors(1.0)
        init = gtsam.Values()
        zeros = gtsam.Values()
        init.insert(X(0), np.array([10.005, -4.995, 2.005]))
        zeros.insert(X(0), np.zeros(3))
        fg.addPriorPoint3(
            X(0), np.array([10.005, -4.995, 2.005]),
            gtsam.noiseModel.Isotropic.Sigma(3, 0.015),
        )
        for e in edges:
            init.insert(e.key, 0.0)
            zeros.insert(e.key, 0.0)

        # 3 tight cycles + 1 weak cycle (each 2-cycle connects X(0) + 2 ambiguity keys)
        sigmas = [0.05, 0.05, 0.05, 2.0]
        noises = [0.02, -0.015, 0.01, 0.45]
        for c in range(4):
            nz = [j for j in range(len(edges)) if abs(D[c, j]) > 0.5]
            self.assertEqual(len(nz), 2)
            j0, j1 = nz[0], nz[1]
            obs = np.array([float(dirs[c] @ x_true + lam * (u_true[c] + noises[c]))])
            jf = gtsam.JacobianFactor(
                X(0), dirs[c].reshape(1, 3),
                edges[j0].key, np.array([[lam * D[c, j0]]]),
                edges[j1].key, np.array([[lam * D[c, j1]]]),
                obs, gtsam.noiseModel.Isotropic.Sigma(1, lam * sigmas[c]),
            )
            fg.add(gtsam.LinearContainerFactor(jf, zeros))

        batch_est = gtsam.GaussNewtonOptimizer(fg, init).optimize()
        isam_params = gtsam.ISAM2Params()
        isam_params.setFactorization("QR")
        isam = gtsam.ISAM2(isam_params)
        isam.update(fg, init)
        isam_est = isam.calculateEstimate()

        params = gtsam.GnssPartialAmbiguityParams(
            0.99, 2.0, 2, gtsam.LatticeReduction.MLAMBDA
        )
        par_batch = amb_graph.resolvePartial(fg, batch_est, [X(0)], params)
        par_isam = amb_graph.resolvePartial(isam, isam_est, [X(0)], params)

        self.assertTrue(par_batch.fixed)
        self.assertEqual(par_batch.numFixed, 3)
        self.assertEqual(par_batch.numTotal, 4)
        self.assertGreaterEqual(par_batch.successRate, 0.99)
        self.assertGreaterEqual(par_batch.ratio(), 2.0)
        np.testing.assert_allclose(par_batch.targetState, par_isam.targetState, atol=1e-8)
        np.testing.assert_allclose(par_batch.targetCovariance, par_isam.targetCovariance, atol=1e-8)
        self.assertLess(np.trace(par_batch.targetCovariance), np.trace(isam.marginalCovariance(X(0))))

        # Python ratioThresholdFn callback (e.g. dimension-adaptive FFRT).
        called = []
        params_cb = gtsam.GnssPartialAmbiguityParams(
            0.99, 3.0, 2, gtsam.LatticeReduction.MLAMBDA
        )
        params_cb.ratioThresholdFn = lambda m, ps: (called.append((m, ps)), 2.0)[1]
        par_cb = amb_graph.resolvePartial(fg, batch_est, [X(0)], params_cb)
        self.assertTrue(par_cb.fixed)
        self.assertEqual(par_cb.numFixed, 3)
        self.assertGreaterEqual(len(called), 1)

    def test_pose3_target_binding(self):
        """Python bindings expose targetValues and bieValues() for Pose3 targets."""
        pose_true = gtsam.Pose3(gtsam.Rot3.Ypr(0.8, -0.15, 0.25), gtsam.Point3(12.0, -5.0, 3.0))
        pose_prior = pose_true.retract(np.array([0.002, -0.002, 0.003, 0.04, -0.03, 0.02]))
        edges = [gtsam.AmbiguityEdge(0, 0, 0, N(i)) for i in range(2)]
        amb_graph = gtsam.AmbiguityGraph(edges)

        fg = amb_graph.cutSpaceFactors(1.0)
        fg.addPriorPose3(X(0), pose_prior, gtsam.noiseModel.Isotropic.Sigma(6, 0.05))
        fg.add(gtsam.DoubleDifferenceCarrierPhaseFactorArm(
            X(0), N(0), N(1), 0.19 * 100.0, 0.0, 0.19 * 103.0, 0.0,
            gtsam.Point3(0.0, 0.0, 2.0e7), gtsam.Point3(1.5e7, 0.0, 1.5e7),
            gtsam.Point3(0.0, 0.0, 2.0e7), gtsam.Point3(1.5e7, 0.0, 1.5e7),
            gtsam.Point3(0.0, 0.0, 0.0), 0.19, gtsam.Point3(0.0, 0.0, 0.0),
            gtsam.noiseModel.Isotropic.Sigma(1, 0.005),
        ))
        init = gtsam.Values()
        init.insert(X(0), pose_prior)
        init.insert(N(0), 0.0)
        init.insert(N(1), 3.05)
        float_est = gtsam.GaussNewtonOptimizer(fg, init).optimize()

        res_map = amb_graph.resolve(fg, float_est, [X(0)], True, gtsam.LatticeReduction.MLAMBDA)
        self.assertEqual(res_map.targetState.size, 0)
        self.assertIsInstance(res_map.targetValues.atPose3(X(0)), gtsam.Pose3)

        params = gtsam.GnssPartialAmbiguityParams(0.0, 0.0, 1, gtsam.LatticeReduction.MLAMBDA)
        res_par = amb_graph.resolvePartial(fg, float_est, [X(0)], params)
        self.assertTrue(res_par.fixed)
        self.assertEqual(res_par.targetState.size, 0)
        self.assertIsInstance(res_par.targetValues.atPose3(X(0)), gtsam.Pose3)

        res_hyb = amb_graph.resolveHybrid(fg, float_est, [X(0)], 3, gtsam.LatticeReduction.MLAMBDA)
        self.assertTrue(res_hyb.tangentSpace)
        self.assertIsInstance(res_hyb.bieValues().atPose3(X(0)), gtsam.Pose3)


if __name__ == "__main__":
    unittest.main()
