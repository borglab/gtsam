"""Time independent, disconnected, and batched forward LM on learned-odometry paths.

Author: Frank Dellaert
"""

import argparse
import json
import statistics
import time

import gtsam
import numpy as np


def odometry_path(path, offset=0):
    """Nine Point2 positions with fixed learned corrections and two anchors."""
    rng = np.random.default_rng(7 + path)
    angles = 0.8 * np.arange(8) + 0.8 * path
    features = np.sin(angles)
    steps = np.column_stack((0.45 + 0.08 * np.cos(angles), 0.16 * features))
    bias = np.column_stack((0.12 + 0.18 * np.sin(1.4 * features),
                            -0.08 + 0.14 * features ** 2))
    measured = steps + bias + rng.normal(0, 0.005, steps.shape)
    corrections = 0.8 * bias
    anchors = np.array([np.zeros(2), steps.sum(axis=0)]) + rng.normal(0, 0.01, (2, 2))
    graph, initial = gtsam.NonlinearFactorGraph(), gtsam.Values()
    odometry = gtsam.noiseModel.Diagonal.Sigmas(np.array([0.08, 0.12]))
    positions = anchors[0] + np.vstack((np.zeros(2), measured.cumsum(axis=0)))
    for i, position in enumerate(positions):
        initial.insert(offset + i, position)
    for i, step in enumerate(measured - corrections):
        graph.add(gtsam.BetweenFactorPoint2(offset + i, offset + i + 1, step, odometry))
    for key, anchor, sigma in zip([offset, offset + 8], anchors, [0.03, 0.25]):
        graph.add(gtsam.PriorFactorPoint2(key, anchor, gtsam.noiseModel.Isotropic.Sigma(2, sigma)))
    return graph, initial


def measure(run, repeats):
    run()  # Warm CUDA initialization and library loading.
    durations = []
    for _ in range(repeats):
        start = time.perf_counter()
        result = run()
        durations.append(time.perf_counter() - start)
    return statistics.median(durations), result


def benchmark(count, backend, repeats):
    cuda = gtsam.cuda
    params = cuda.SparseLevenbergMarquardtParams()
    linear = cuda.LinearSolverOptions()
    linear.backend = getattr(cuda.LinearSolverType, backend)
    params.linear = linear
    params.fallbackOnUnsupported = False
    graphs, initials = zip(*(odometry_path(i) for i in range(count)))
    combined, initial = gtsam.NonlinearFactorGraph(), gtsam.Values()
    for i in range(count):
        graph, values = odometry_path(i, 9 * i)
        combined.push_back(graph)
        initial.insert(values)
    references = [gtsam.LevenbergMarquardtOptimizer(g, v, params).optimize()
                  for g, v in zip(graphs, initials)]

    def single(g, v):
        if backend == "DenseCholesky":
            return cuda.optimizeBatch([g], [v], params).values[0]
        return cuda.SparseLevenbergMarquardtOptimizer(g, v, params).optimize()

    def batch():
        result = cuda.optimizeBatch(graphs, initials, params)
        assert all(r.backend == cuda.SparseLevenbergMarquardtBackend.Device
                   for r in result.diagnostics)
        return result.values

    for label, run in [
            ("cpu_independent", lambda: [gtsam.LevenbergMarquardtOptimizer(g, v, params).optimize()
                                         for g, v in zip(graphs, initials)]),
            ("cpu_disconnected", lambda: [gtsam.LevenbergMarquardtOptimizer(combined, initial, params).optimize()]),
            ("independent", lambda: [single(g, v) for g, v in zip(graphs, initials)]),
            ("disconnected", lambda: [single(combined, initial)]),
            ("batch", batch)]:
        seconds, solutions = measure(run, repeats)
        for i, ref in enumerate(references):
            if label.endswith("disconnected"):
                for key in range(9):
                    np.testing.assert_allclose(solutions[0].atPoint2(9*i + key),
                                               ref.atPoint2(key), atol=2e-5, rtol=0)
            else:
                assert solutions[i].equals(ref, 2e-5)
                np.testing.assert_allclose(graphs[i].error(solutions[i]),
                                           graphs[i].error(ref), atol=1e-8)
        print(json.dumps(dict(backend=backend, mode=label, graphs=count,
                              seconds=seconds, trajectories_per_second=count/seconds)), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=["Pcg", "Cudss", "DenseCholesky"], default="Cudss")
    parser.add_argument("--sizes", nargs="+", type=int, default=[1, 4, 16, 64, 256])
    parser.add_argument("--repeats", type=int, default=3)
    args = parser.parse_args()
    for size in args.sizes:
        benchmark(size, args.backend, args.repeats)
