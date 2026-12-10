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
 * Independent Gradients objects sharing a batch interface. Each graph is
 * linearized at its supplied solution and retains its own Gaussian Bayes tree.
 * Keys are local to each graph. Input lifetimes, residual coordinates and the
 * Gauss-Newton differentiation model follow Gradients. Queries run factor
 * callbacks on the caller's thread and return one result per graph.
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
