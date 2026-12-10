"""Compare complete CUDA LM and Bayes-tree backward passes on learned odometry."""

import argparse
import json
import statistics
import time

import gtsam
import numpy as np
import torch
from torch.nn.utils import parameters_to_vector

from timeBatchedLM import odometry_path


def workload(count):
    """Use the Gradients tutorial's 1-8-2 correction network and parameter VJP."""
    torch.manual_seed(7)
    model = torch.nn.Sequential(torch.nn.Linear(1, 8), torch.nn.Tanh(), torch.nn.Linear(8, 2)).double()
    with torch.no_grad():
        model[-1].weight.mul_(0.1)
        model[-1].bias.zero_()
    weights = tuple(model.parameters())
    tag = gtsam.ParameterTag("odometry MLP")
    graphs, initials, targets = [], [], []
    callback_seconds = [0.]
    noise = gtsam.noiseModel.Diagonal.Sigmas(np.array([0.08, 0.12]))

    def factor(first, measured, feature):
        feature = torch.tensor([feature], dtype=torch.float64)
        with torch.no_grad():
            corrected = measured - model(feature).numpy()

        def error(_, values, jacobians):
            if jacobians is not None:
                jacobians[0], jacobians[1] = -np.eye(2), np.eye(2)
            return values.atPoint2(first + 1) - values.atPoint2(first) - corrected

        def vjp(_, values, requested, cotangent):
            if requested != tag:
                return None
            start = time.perf_counter()
            gradient = torch.autograd.grad(model(feature), weights,
                                           grad_outputs=torch.tensor(cotangent))
            flat = parameters_to_vector(gradient).detach().numpy()
            callback_seconds[0] += time.perf_counter() - start
            return flat

        return gtsam.CustomFactor(noise, [first, first + 1], error, vjp)

    for path in range(count):
        original, initial = odometry_path(path)
        graph = gtsam.NonlinearFactorGraph()
        angles = 0.8 * np.arange(8) + 0.8 * path
        for i, feature in enumerate(np.sin(angles)):
            measured = initial.atPoint2(i + 1) - initial.atPoint2(i)
            graph.add(factor(i, measured, feature))
        graph.add(original.at(8))
        graph.add(original.at(9))
        targets.append(np.column_stack((0.45 + 0.08*np.cos(angles), 0.16*np.sin(angles))).cumsum(axis=0))
        graphs.append(graph)
        initials.append(initial)
    return graphs, initials, targets, tag, callback_seconds


def run(count, backend, repeats):
    graphs, initials, targets, tag, callback_seconds = workload(count)
    params = gtsam.cuda.SparseLevenbergMarquardtParams()
    linear = gtsam.cuda.LinearSolverOptions()
    linear.backend = getattr(gtsam.cuda.LinearSolverType, backend)
    params.linear = linear
    params.fallbackOnUnsupported = False
    reference = None
    for mode in ("cpu_independent", "independent", "batch"):
        batched = mode == "batch"
        samples = []
        for rep in range(repeats + 1):
            start = time.perf_counter()
            if batched:
                solutions = gtsam.cuda.optimizeBatch(graphs, initials, params).values
            elif mode == "cpu_independent":
                solutions = [gtsam.LevenbergMarquardtOptimizer(g, v, params).optimize()
                             for g, v in zip(graphs, initials)]
            elif backend == "DenseCholesky":
                solutions = [gtsam.cuda.optimizeBatch([g], [v], params).values[0]
                             for g, v in zip(graphs, initials)]
            else:
                solutions = [gtsam.cuda.SparseLevenbergMarquardtOptimizer(g, v, params).optimize()
                             for g, v in zip(graphs, initials)]
            forward_end = time.perf_counter()
            seeds = []
            for solution, truth in zip(solutions, targets):
                seed = gtsam.VectorValues()
                for i, target in enumerate(truth, 1):
                    seed.insert(i, (solution.atPoint2(i) - target) / (8 * count))
                seeds.append(seed)
            construct_start = time.perf_counter()
            if batched:
                gradients = gtsam.BatchedGradients(graphs, solutions)
            else:
                gradients = [gtsam.Gradients(g, v) for g, v in zip(graphs, solutions)]
            construct_end = time.perf_counter()
            callback_seconds[0] = 0.
            if batched:
                contributions = [r.parameters[0] for r in gradients.backward(seeds, [tag], [])]
            else:
                contributions = [g.parameterGradient(s, tag) for g, s in zip(gradients, seeds)]
            end = time.perf_counter()
            # A separate probe measures the two Bayes-tree substitutions. It is
            # deliberately outside the wall time for the complete training pass.
            probe_start = time.perf_counter()
            if batched:
                gradients.adjoint(seeds)
            else:
                for g, s in zip(gradients, seeds):
                    g.adjoint(s)
            adjoint_probe = time.perf_counter() - probe_start
            if reference is None:
                reference = contributions
            np.testing.assert_allclose(contributions, reference, rtol=1e-6, atol=1e-9)
            if rep:
                samples.append(dict(total=end-start, forward=forward_end-start,
                                    backward=end-forward_end, construction=construct_end-construct_start,
                                    query=end-construct_end, vjp=callback_seconds[0],
                                    adjoint_probe=adjoint_probe))
        print(json.dumps(dict(mode=mode, backend=backend,
                              graphs=count, seconds={k: statistics.median(s[k] for s in samples)
                                                     for k in samples[0]})), flush=True)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--backend", choices=["Cudss", "DenseCholesky", "Pcg"], default="Cudss")
    parser.add_argument("--sizes", type=int, nargs="+", default=[1, 4, 16, 64, 256])
    parser.add_argument("--repeats", type=int, default=3)
    args = parser.parse_args()
    for size in args.sizes:
        run(size, args.backend, args.repeats)
