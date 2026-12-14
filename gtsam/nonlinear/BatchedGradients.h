/* GTSAM Copyright 2026, Georgia Tech Research Corporation. See LICENSE. */
#pragma once

#include <gtsam/nonlinear/Gradients.h>

#include <vector>

namespace gtsam {

/// Contributions from one graph in the same order as the requested tags and
/// models.
struct BatchGradientContributions {
  std::vector<std::optional<Vector>> parameters;
  std::vector<std::optional<Vector>> noise;
};

/**
 * Differentiate independent instances of one nonlinear graph topology.
 * Solutions use the same keys and tangent dimensions and cover the graph's
 * variable keys. At each factor slot the graphs agree on presence, ordered
 * keys, declared residual dimension (factor.dim()) and sendability.
 * Measurements, noise parameters, activity at the solution and loss seeds can
 * differ.
 *
 * Construction checks the whole batch before residual linearization. A topology
 * mismatch throws std::invalid_argument with the input index. Each graph is
 * then linearized at its own solution and retains its own undamped Gaussian
 * Bayes tree. Input lifetimes, residual coordinates and the Gauss-Newton
 * differentiation model follow Gradients. Queries run factor callbacks on the
 * caller's thread and return one result per graph. Contributions to a requested
 * parameter tag must have the same dimension in every graph that supplies one.
 */
class GTSAM_EXPORT BatchedGradients {
 public:
  /// Build one undamped Bayes tree per graph using the selected elimination.
  BatchedGradients(
      const std::vector<NonlinearFactorGraph>& graphs,
      const std::vector<Values>& solutions,
      Gradients::Factorization factorization = Gradients::CHOLESKY);

  /// Solve for the state adjoint for each graph.
  std::vector<VectorValues> adjoint(
      const std::vector<VectorValues>& seeds) const;
  /// Return whitened residual cotangents in original factor slots for each
  /// graph.
  std::vector<Errors> pullback(const std::vector<VectorValues>& seeds) const;
  /// Apply each graph's forward derivative to its residual directions.
  std::vector<VectorValues> pushforward(
      const std::vector<Errors>& directions) const;
  /// Accumulate each graph's contribution to the requested parameter.
  std::vector<std::optional<Vector>> parameterGradient(
      const std::vector<VectorValues>& seeds,
      const ParameterTag& parameter) const;
  /// Accumulate each graph's contribution to the sigmas of this model instance.
  std::vector<std::optional<Vector>> noiseGradient(
      const std::vector<VectorValues>& seeds,
      const SharedNoiseModel& model) const;
  /// Share one pullback per graph across every parameter tag and noise model.
  std::vector<BatchGradientContributions> backward(
      const std::vector<VectorValues>& seeds,
      const std::vector<ParameterTag>& parameterTags,
      const std::vector<SharedNoiseModel>& noiseModels) const;

 private:
  std::vector<Gradients> gradients_;
};

}  // namespace gtsam
