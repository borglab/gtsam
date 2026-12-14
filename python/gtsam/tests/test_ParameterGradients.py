"""ParameterTag identity and parameter VJPs through real Python callbacks.

GTSAM Copyright 2010-2026, Georgia Tech Research Corporation,
Atlanta, Georgia 30332-0415. All Rights Reserved. See LICENSE.
"""

import copy
import gc
import unittest
import weakref

import numpy as np

import gtsam
from gtsam.symbol_shorthand import X


KEY = X(42)
CALIBRATION = gtsam.ParameterTag("parameter")
SCALE = gtsam.ParameterTag("parameter")  # Same label, different identity.
STATE_COTANGENT = np.array([0.6, -0.7])
STATE_JACOBIAN = np.array([[1.3, -0.2], [0.4, 0.9]])
PARAMETER_JACOBIAN = np.array([[0.2, 0.7], [-0.5, 1.1]])
DIRECTIONS = (np.array([0.7, -0.2]), np.array([-0.3, 0.8]))
COVARIANCE = np.array([[0.7, 0.2], [0.2, 1.4]])


def vector_factor(callback=None):
    """A custom factor with an identity state Jacobian and optional VJP."""
    def error(this, values, jacobians):
        if jacobians is not None:
            jacobians[0] = np.eye(2)
        return values.atPoint2(KEY)

    return gtsam.CustomFactor(
        gtsam.noiseModel.Unit.Create(2), [KEY], error, callback
    )


def problem(calibration, scale):
    """Two parameterized factors share tags; ordinary factors also affect the solve."""
    graph = gtsam.NonlinearFactorGraph()
    noises = (
        gtsam.noiseModel.Diagonal.Sigmas(np.array([0.4, 1.3])),
        gtsam.noiseModel.Gaussian.Covariance(COVARIANCE),
    )

    def factor(state_jacobian, parameter_jacobian, direction, noise):
        def error(this, values, jacobians):
            if jacobians is not None:
                jacobians[0] = state_jacobian
            return (
                state_jacobian @ values.atPoint2(KEY)
                - parameter_jacobian @ calibration - scale * direction
            )

        def vjp(this, values, parameter, factor_residual_cotangent):
            if parameter == CALIBRATION:
                return -parameter_jacobian.T @ factor_residual_cotangent
            if parameter == SCALE:
                return np.array([-direction @ factor_residual_cotangent])
            return None

        return gtsam.CustomFactor(noise, [KEY], error, vjp)

    graph.add(factor(np.eye(2), np.eye(2), DIRECTIONS[0], noises[0]))
    graph.resize(2)  # A null slot does not require parameter bookkeeping.
    graph.add(factor(STATE_JACOBIAN, PARAMETER_JACOBIAN, DIRECTIONS[1], noises[1]))
    graph.add(gtsam.PriorFactorPoint2(
        KEY, np.array([0.1, -0.4]), gtsam.noiseModel.Unit.Create(2)
    ))
    graph.add(vector_factor())  # A custom factor without a parameter callback.
    initial = gtsam.Values()
    initial.insert(KEY, np.zeros(2))
    solution = gtsam.GaussNewtonOptimizer(graph, initial).optimize()
    assert graph.linearize(solution).gradientAtZero().norm() < 1e-10
    return graph, solution


class TestParameterGradients(unittest.TestCase):
    """Check identity, numerical derivatives, failure behavior, and ownership."""

    def test_tag_identity_copy_and_hash(self):
        tag = gtsam.ParameterTag("calibration")
        self.assertEqual(tag.name(), "calibration")
        self.assertIn("calibration", repr(tag))
        self.assertNotEqual(tag, gtsam.ParameterTag("calibration"))
        self.assertNotEqual(gtsam.ParameterTag(), gtsam.ParameterTag())
        self.assertNotEqual(tag, None)
        copies = [gtsam.ParameterTag(tag), copy.copy(tag), copy.deepcopy(tag)]
        mapping = {tag: "shared parameter"}
        for other in copies:
            self.assertEqual(tag, other)
            self.assertTrue(tag.equals(other))
            self.assertEqual(hash(tag), hash(other))
            self.assertEqual(mapping[other], "shared parameter")
        del tag, mapping
        gc.collect()
        self.assertEqual(copies[0], copies[1])
        self.assertEqual(copies[0].name(), "calibration")

    def test_shared_parameters_and_fixed_noise(self):
        calibration, scale = np.array([0.3, -0.2]), 0.8
        graph, solution = problem(calibration, scale)
        cotangents = gtsam.VectorValues()
        cotangents.insert(KEY, STATE_COTANGENT)
        self.assertGreater(KEY, 2**53)
        first_information = np.diag(1 / np.array([0.4, 1.3])**2)
        second_information = np.linalg.inv(COVARIANCE)
        hessian = (first_information + 2 * np.eye(2)
                   + STATE_JACOBIAN.T @ second_information @ STATE_JACOBIAN)
        adjoint = np.linalg.solve(hessian, STATE_COTANGENT)
        expected_calibration = (
            first_information
            + PARAMETER_JACOBIAN.T @ second_information @ STATE_JACOBIAN
        ) @ adjoint
        expected_scale = (
            DIRECTIONS[0] @ first_information @ adjoint
            + DIRECTIONS[1] @ second_information @ STATE_JACOBIAN @ adjoint
        )
        ordering = gtsam.Ordering()
        ordering.push_back(KEY)
        for method in (gtsam.Gradients.Factorization.CHOLESKY,
                       gtsam.Gradients.Factorization.QR):
            for gradients in (gtsam.Gradients(graph, solution, method),
                              gtsam.Gradients(graph, solution, ordering, method)):
                for _ in range(3):
                    np.testing.assert_allclose(
                        gradients.parameterGradient(cotangents, CALIBRATION),
                        expected_calibration, atol=1e-12,
                    )
                    np.testing.assert_allclose(
                        gradients.parameterGradient(cotangents, SCALE),
                        [expected_scale], atol=1e-12,
                    )
                self.assertIsNone(gradients.parameterGradient(
                    cotangents, gtsam.ParameterTag("parameter")
                ))
                np.testing.assert_array_equal(gradients.parameterGradient(
                    gtsam.VectorValues(), CALIBRATION
                ), np.zeros(2))
                # C++ tag copies preserve parameter identity.
                np.testing.assert_allclose(gradients.parameterGradient(
                    cotangents, gtsam.ParameterTag(CALIBRATION)
                ), expected_calibration, atol=1e-12)

        def loss(parameter, factor_scale):
            _, estimate = problem(parameter, factor_scale)
            return STATE_COTANGENT @ estimate.atPoint2(KEY)

        for step in (1e-4, 1e-5, 1e-6):
            for coordinate in range(2):
                direction = np.eye(2)[coordinate] * step
                finite = (loss(calibration + direction, scale)
                          - loss(calibration - direction, scale)) / (2 * step)
                self.assertAlmostEqual(expected_calibration[coordinate], finite, places=8)
            finite = (loss(calibration, scale + step)
                      - loss(calibration, scale - step)) / (2 * step)
            self.assertAlmostEqual(expected_scale, finite, places=8)

    def test_batch_rejects_topology_before_callbacks(self):
        a, b = X(1), X(2)
        calls = []
        def residual(factor, values, jacobians):
            calls.append(factor.keys())
            raise AssertionError("topology validation evaluated a residual")

        def graph(keys=(a, b), rows=1):
            result = gtsam.NonlinearFactorGraph()
            result.add(gtsam.CustomFactor(gtsam.noiseModel.Unit.Create(rows),
                                          list(keys), residual))
            return result

        reference = graph()
        solution = gtsam.Values()
        solution.insert(a, 0.)
        solution.insert(b, 1.)
        bad_dim = gtsam.Values(solution)
        bad_dim.erase(b)
        bad_dim.insert(b, np.zeros(2))
        empty_slot = gtsam.NonlinearFactorGraph(reference)
        empty_slot.remove(0)
        native = gtsam.NonlinearFactorGraph()
        native.add(gtsam.BetweenFactorDouble(a, b, 1., gtsam.noiseModel.Unit.Create(1)))
        cases = [
            (graph((b, a)), solution, r"factor\[0\].*key\[0\]"),
            (graph((a, a)), solution, r"factor\[0\].*key\[1\]"),
            (graph((a,)), solution, r"factor\[0\].*keys"),
            (graph(rows=2), solution, r"factor\[0\].*residual rows"),
            (native, solution, r"factor\[0\].*caller-thread"),
            (empty_slot, solution, r"factor\[0\].*empty slot"),
            (gtsam.NonlinearFactorGraph(), solution, r"factor slots"),
            (reference, bad_dim, r"dimension"),
            (reference, gtsam.Values(), r"missing key"),
        ]
        for other, values, detail in cases:
            with self.subTest(detail=detail):
                pattern = r"batch\[1\].*" + detail
                with self.assertRaisesRegex(ValueError, pattern):
                    gtsam.BatchedGradients([reference, other], [solution, values])
                if hasattr(gtsam, "cuda"):
                    with self.assertRaisesRegex(ValueError, pattern):
                        gtsam.cuda.optimizeBatch([reference, other], [solution, values],
                                                 gtsam.cuda.SparseLevenbergMarquardtParams())
        self.assertEqual(calls, [])
        self.assertEqual(gtsam.BatchedGradients([], []).backward([], [], []), [])

    def test_batch_shares_residual_pullbacks(self):
        graphs, solutions = zip(*(problem(np.array([0.3, -0.2]), scale)
                                  for scale in [0.8, 1.1]))
        seed = gtsam.VectorValues()
        seed.insert(KEY, STATE_COTANGENT)
        seeds = [seed, gtsam.VectorValues()]
        unused = gtsam.ParameterTag("unused")
        model = graphs[0].at(0).noiseModel()
        for method in (gtsam.Gradients.Factorization.CHOLESKY,
                       gtsam.Gradients.Factorization.QR):
            batch = gtsam.BatchedGradients(graphs, solutions, method)
            results = batch.backward(seeds, [CALIBRATION, SCALE, unused], [model])
            for i, result in enumerate(results):
                scalar = gtsam.Gradients(graphs[i], solutions[i], method)
                for j, tag in enumerate([CALIBRATION, SCALE]):
                    expected = scalar.parameterGradient(seeds[i], tag)
                    np.testing.assert_allclose(result.parameters[j], expected)
                    np.testing.assert_allclose(batch.parameterGradient(seeds, tag)[i], expected)
                self.assertIsNone(result.parameters[2])
                expected = scalar.noiseGradient(seeds[i], model)
                if expected is None:
                    self.assertIsNone(result.noise[0])
                else:
                    np.testing.assert_allclose(result.noise[0], expected)
                    np.testing.assert_allclose(batch.noiseGradient(seeds, model)[i], expected)

    def test_batch_shared_parameter_dimension(self):
        solution = gtsam.Values()
        solution.insert(KEY, np.zeros(2))
        seed = gtsam.VectorValues()
        seed.insert(KEY, STATE_COTANGENT)
        graphs = []
        for size in (None, 2, None, 1):
            def vjp(this, values, tag, cotangent, size=size):
                if tag == SCALE and size is not None:
                    return np.zeros(size)
                return None

            graph = gtsam.NonlinearFactorGraph()
            graph.add(vector_factor(vjp))
            graphs.append(graph)

        # Only the second graph contributes to this prefix of the batch.
        prefix = gtsam.BatchedGradients(graphs[:3], [solution] * 3)
        single = prefix.parameterGradient([seed] * 3, SCALE)
        combined = prefix.backward([seed] * 3, [CALIBRATION, SCALE], [])
        for results in (single, [item.parameters[1] for item in combined]):
            self.assertIsNone(results[0])
            np.testing.assert_array_equal(results[1], np.zeros(2))
            self.assertIsNone(results[2])

        batch = gtsam.BatchedGradients(graphs, [solution] * 4)
        with self.assertRaisesRegex(
            ValueError, r"batch\[3\].*parameter\[0\].*expected dimension 2, got 1"
        ):
            batch.parameterGradient([seed] * 4, SCALE)
        with self.assertRaisesRegex(
            ValueError, r"batch\[3\].*parameter\[1\].*expected dimension 2, got 1"
        ):
            batch.backward([seed] * 4, [CALIBRATION, SCALE], [])

    def test_batch_calibration_for_weighted_loss(self):
        calibration = np.array([0.3, -0.2])
        scales = [0.8, 1.1]
        weights = [0.25, 0.75]
        graphs, solutions = zip(*(problem(calibration, scale) for scale in scales))
        seeds = []
        for weight in weights:
            seed = gtsam.VectorValues()
            seed.insert(KEY, weight * STATE_COTANGENT)
            seeds.append(seed)

        results = gtsam.BatchedGradients(graphs, solutions).backward(seeds, [CALIBRATION], [])
        gradient = sum(result.parameters[0] for result in results)

        def loss(parameter):
            return sum(weight * (STATE_COTANGENT @ problem(parameter, scale)[1].atPoint2(KEY))
                       for weight, scale in zip(weights, scales))

        for i in range(calibration.size):
            step = np.eye(2)[i] * 1e-5
            finite = (loss(calibration + step) - loss(calibration - step)) / 2e-5
            self.assertAlmostEqual(gradient[i], finite, places=8)

    def test_batch_noise_gradient_matches_weighted_mean_derivative(self):
        cold = gtsam.noiseModel.Isotropic.Sigma(1, 0.1, False)
        hot = gtsam.noiseModel.Isotropic.Sigma(1, 0.3, False)
        graphs, solutions, seeds = [], [], []
        for observation in (0.7, 2.0):
            graph = gtsam.NonlinearFactorGraph()
            graph.add(gtsam.PriorFactorDouble(KEY, 0., cold))
            graph.add(gtsam.PriorFactorDouble(KEY, observation, hot))
            initial = gtsam.Values()
            initial.insert(KEY, 0.)
            solution = gtsam.GaussNewtonOptimizer(graph, initial).optimize()
            self.assertAlmostEqual(solution.atDouble(KEY), observation * 0.1)
            seed = gtsam.VectorValues()
            seed.insert(KEY, np.ones(1))
            graphs.append(graph)
            solutions.append(solution)
            seeds.append(seed)
        gradients = gtsam.BatchedGradients(graphs, solutions)
        for obs, result in zip((0.7, 2.), gradients.backward(seeds, [], [hot])):
            def mean(sigma):
                return obs * 0.1**2 / (0.1**2 + sigma**2)
            finite_difference = (mean(0.300001) - mean(0.299999)) / 2e-6
            self.assertAlmostEqual(result.noise[0][0], finite_difference, places=8)

    @unittest.skipUnless(hasattr(gtsam, "cuda"), "requires a CUDA build")
    def test_cuda_batch_to_bayes_tree_backward(self):
        graphs, reference = zip(*(problem(np.array([0.3, -0.2]), scale)
                                  for scale in [0.8, 1.1]))
        initial = gtsam.Values()
        initial.insert(KEY, np.zeros(2))
        params = gtsam.cuda.SparseLevenbergMarquardtParams()
        options = gtsam.cuda.LinearSolverOptions()
        options.backend = gtsam.cuda.LinearSolverType.Pcg
        params.linear = options
        # The default CPU fallback keeps this test usable on CUDA build hosts
        # without an attached GPU. Check device use in the GPU benchmarks.
        result = gtsam.cuda.optimizeBatch(graphs, [initial, initial], params)

        def loss_seed(solution):
            # Gradient of half the squared norm at this graph's solution.
            seed = gtsam.VectorValues()
            seed.insert(KEY, solution.atPoint2(KEY))
            return seed

        solutions = result.values
        self.assertEqual(len(solutions), len(reference))
        for actual, expected in zip(solutions, reference):
            np.testing.assert_allclose(
                actual.atPoint2(KEY), expected.atPoint2(KEY), atol=1e-7
            )
        gradients = gtsam.BatchedGradients(graphs, solutions)
        seeds = [loss_seed(solution) for solution in solutions]
        for i, item in enumerate(gradients.backward(seeds, [SCALE], [])):
            expected = gtsam.Gradients(graphs[i], reference[i])
            expected_gradient = expected.parameterGradient(loss_seed(reference[i]), SCALE)
            np.testing.assert_allclose(item.parameters[0], expected_gradient, atol=1e-7)

    def test_callback_and_tag_lifetimes(self):
        tag = gtsam.ParameterTag("temporary")
        retained_tags, observed_states = [], []
        error_calls = []

        def error(this, values, jacobians):
            error_calls.append(1)
            if jacobians is not None:
                jacobians[0] = np.eye(2)
            return values.atPoint2(KEY)

        def vjp(this, values, parameter, cotangent, recognized=gtsam.ParameterTag(tag)):
            retained_tags.append(parameter)
            observed_states.append(values.atPoint2(KEY).copy())
            return -cotangent if parameter == recognized else None

        callback_reference = weakref.ref(vjp)
        factor = gtsam.CustomFactor(gtsam.noiseModel.Unit.Create(2), [KEY], error, vjp)
        graph = gtsam.NonlinearFactorGraph()
        graph.add(factor)
        solution = gtsam.Values()
        solution.insert(KEY, np.zeros(2))
        gradients = gtsam.Gradients(graph, solution)
        calls_at_construction = len(error_calls)
        solution.update(KEY, np.array([100., 200.]))
        query_tag = gtsam.ParameterTag(tag)
        del tag, graph, factor, solution, error, vjp
        gc.collect()
        self.assertIsNotNone(callback_reference())
        cotangents = gtsam.VectorValues()
        cotangents.insert(KEY, STATE_COTANGENT)
        for _ in range(3):
            result = gradients.parameterGradient(cotangents, query_tag)
            np.testing.assert_allclose(result, STATE_COTANGENT, atol=1e-12)
        self.assertEqual(len(error_calls), calls_at_construction)
        for observed in observed_states:
            np.testing.assert_array_equal(observed, np.zeros(2))
        del gradients, query_tag
        gc.collect()
        self.assertIsNone(callback_reference())
        self.assertEqual(retained_tags[0], retained_tags[-1])
        self.assertEqual(retained_tags[0].name(), "temporary")
        np.testing.assert_allclose(result, STATE_COTANGENT, atol=1e-12)

    def test_absent_and_invalid_callbacks(self):
        values = gtsam.Values()
        values.insert(KEY, np.zeros(2))
        cotangents = gtsam.VectorValues()
        cotangents.insert(KEY, STATE_COTANGENT)
        for callback in (None, lambda *_: None):
            graph = gtsam.NonlinearFactorGraph()
            factor = vector_factor(callback)
            graph.add(factor)
            self.assertIsNone(factor.parameterVjp(values, SCALE, np.ones(2)))
            self.assertIsNone(gtsam.Gradients(graph, values).parameterGradient(cotangents, SCALE))
        empty = gtsam.Gradients(gtsam.NonlinearFactorGraph(), gtsam.Values())
        self.assertIsNone(empty.parameterGradient(gtsam.VectorValues(), SCALE))
        gaussian = gtsam.Gradients(gtsam.GaussianFactorGraph())
        with self.assertRaises(RuntimeError):
            gaussian.parameterGradient(gtsam.VectorValues(), SCALE)
        for invalid in (np.empty(0), np.array([np.nan]), np.array([np.inf])):
            graph = gtsam.NonlinearFactorGraph()
            graph.add(vector_factor(lambda *_, result=invalid: result))
            with self.assertRaises(ValueError):
                gtsam.Gradients(graph, values).parameterGradient(cotangents, SCALE)
        graph = gtsam.NonlinearFactorGraph()
        graph.add(vector_factor(lambda *_: np.zeros(1)))
        graph.add(vector_factor(lambda *_: np.zeros(2)))
        with self.assertRaises(ValueError):
            gtsam.Gradients(graph, values).parameterGradient(cotangents, SCALE)

        def failing(*_):
            raise ValueError("parameter callback failed")

        graph = gtsam.NonlinearFactorGraph()
        graph.add(vector_factor(failing))
        with self.assertRaisesRegex(ValueError, "parameter callback failed"):
            gtsam.Gradients(graph, values).parameterGradient(cotangents, SCALE)

    def test_noise_gradient_matches_identity(self):
        sigmas = np.array([0.4, 1.3])
        noise = gtsam.noiseModel.Diagonal.Sigmas(sigmas, False)
        self.assertNotIsInstance(noise, gtsam.noiseModel.Isotropic)

        def make_graph(first, second):
            graph = gtsam.NonlinearFactorGraph()
            graph.add(gtsam.PriorFactorPoint2(KEY, np.zeros(2), first))
            graph.add(gtsam.PriorFactorPoint2(KEY, np.array([0.3, 0.4]), second))
            graph.add(gtsam.PriorFactorPoint2(
                KEY, np.array([1.0, -0.5]), gtsam.noiseModel.Isotropic.Sigma(2, 0.5)
            ))
            return graph

        def solve(graph):
            initial = gtsam.Values()
            initial.insert(KEY, np.zeros(2))
            return gtsam.GaussNewtonOptimizer(graph, initial).optimize()

        target = np.array([0.2, -0.3])
        graph = make_graph(noise, noise)
        solution = solve(graph)
        cotangents = gtsam.VectorValues()
        cotangents.insert(KEY, solution.atPoint2(KEY) - target)
        gradients = gtsam.Gradients(graph, solution)
        gradient = gradients.noiseGradient(cotangents, noise)
        self.assertEqual(gradient.shape, (2,))
        # Repeated queries with the same Python object keep matching.
        np.testing.assert_array_equal(gradients.noiseGradient(cotangents, noise), gradient)

        step = 1e-6
        for coordinate in range(2):
            plus, minus = sigmas.copy(), sigmas.copy()
            plus[coordinate] += step
            minus[coordinate] -= step
            perturbed = [gtsam.noiseModel.Diagonal.Sigmas(s, False) for s in (plus, minus)]
            dx = (solve(make_graph(perturbed[0], perturbed[0])).atPoint2(KEY)
                  - solve(make_graph(perturbed[1], perturbed[1])).atPoint2(KEY))
            self.assertAlmostEqual(
                gradient[coordinate], cotangents.at(KEY).dot(dx) / (2 * step), places=6
            )

        # An equal-valued but distinct model is not in the graph.
        self.assertIsNone(gradients.noiseGradient(
            cotangents, gtsam.noiseModel.Diagonal.Sigmas(sigmas, False)
        ))

    def test_noise_gradient_isotropic(self):
        noise = gtsam.noiseModel.Isotropic.Sigma(2, 0.7, False)
        graph = gtsam.NonlinearFactorGraph()
        graph.add(gtsam.PriorFactorPoint2(KEY, np.zeros(2), noise))
        graph.add(gtsam.PriorFactorPoint2(
            KEY, np.array([1.0, -0.5]), gtsam.noiseModel.Isotropic.Sigma(2, 0.5)
        ))
        initial = gtsam.Values()
        initial.insert(KEY, np.zeros(2))
        solution = gtsam.GaussNewtonOptimizer(graph, initial).optimize()
        cotangents = gtsam.VectorValues()
        cotangents.insert(KEY, solution.atPoint2(KEY))
        gradient = gtsam.Gradients(graph, solution).noiseGradient(cotangents, noise)
        self.assertEqual(gradient.shape, (1,))
        self.assertTrue(np.all(np.isfinite(gradient)))


if __name__ == "__main__":
    unittest.main()
