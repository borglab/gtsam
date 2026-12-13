"""Unit tests for gtsam.AmbiguityGraph and gtsam.AmbiguityCutSpaceFactor.

Author: Frank Dellaert
"""

import unittest
import numpy as np
import gtsam
from gtsam.symbol_shorthand import N, X


class TestAmbiguityGraph(unittest.TestCase):
    """Tests for AmbiguityGraph, AmbiguityCutSpaceFactor, and ISAM2 resolution."""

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

    def test_batch_and_isam2_dd_resolution(self):
        """AmbiguityGraph.resolve() fixes exact DD integers for both batch and ISAM2."""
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
        res_batch = amb_graph.resolve(batch_graph, batch_est, target_keys, 20)
        res_isam = amb_graph.resolve(isam, isam_est, target_keys, 20)

        true_edge_n = np.zeros(len(edges))
        for s in range(S):
            true_edge_n[2 * s + 1] = true_n[s]
        true_cycles = np.asarray(amb_graph.cycleBasis(), dtype=float) @ true_edge_n

        self.assertTrue(np.allclose(res_batch.lattice.coordinates[0], true_cycles, atol=1e-9))
        self.assertTrue(np.allclose(res_isam.lattice.coordinates[0], true_cycles, atol=1e-9))
        self.assertLess(np.linalg.norm(res_batch.mapState - rover), 0.01)
        self.assertLess(np.linalg.norm(res_isam.mapState - rover), 0.01)


if __name__ == "__main__":
    unittest.main()
