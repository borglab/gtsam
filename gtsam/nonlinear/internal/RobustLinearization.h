/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    RobustLinearization.h
 * @brief   Robust weights for variables with a fixed linearization point
 * @author  DLuminary
 * @date    December 2026
 *
 * After marginalization, a smoother keeps the linearization point theta of
 * every variable in a marginal factor. The linear terms still follow the
 * estimate, through delta. A robust weight does not: linearize(theta) computes
 * it from the error at theta, however far the estimate has moved since. The
 * functions below linearize such a factor at theta as well, but weight it by
 * the error that its linear model has at the estimate, theta + delta.
 */

#pragma once

#include <gtsam/inference/Key.h>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/linear/VectorValues.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>

#include <algorithm>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace gtsam::internal {

/// Return the factor if it has a robust noise model, and a null pointer if not.
inline const NoiseModelFactor* asRobust(
    const NonlinearFactor::shared_ptr& factor) {
  const auto* noisy = dynamic_cast<const NoiseModelFactor*>(factor.get());
  const auto* model = noisy ? noisy->noiseModel().get() : nullptr;
  return dynamic_cast<const noiseModel::Robust*>(model) ? noisy : nullptr;
}

/// The same, but only for a factor on a fixed variable.
inline const NoiseModelFactor* asRobustOn(
    const KeySet& fixed, const NonlinearFactor::shared_ptr& factor) {
  const bool onFixed =
      factor && std::any_of(factor->begin(), factor->end(),
                            [&](Key key) { return fixed.exists(key); });
  return onFixed ? asRobust(factor) : nullptr;
}

/// Linearize a robust factor at theta, but take its weights at theta + delta.
/// delta has to hold all variables of the factor.
inline GaussianFactor::shared_ptr linearizeRobust(
    const NoiseModelFactor& factor, const Values& theta,
    const VectorValues& delta) {
  if (!factor.active(theta)) return nullptr;
  const KeyVector& keys = factor.keys();

  // The linear model without noise model, and its right-hand side at delta
  std::vector<Matrix> A(keys.size());
  const Vector b = -factor.unwhitenedError(theta, A);
  // A specialized linearize() can bypass unwhitenedError. Validate the
  // residual we actually received before using its Jacobians.
  if (static_cast<size_t>(b.size()) != factor.noiseModel()->dim()) {
    throw std::invalid_argument(
        "NoiseModelFactor: NoiseModel has dimension " +
        std::to_string(factor.noiseModel()->dim()) + " instead of " +
        std::to_string(b.size()) + ".");
  }
  std::vector<DenseIndex> dimensions(keys.size());
  for (size_t j = 0; j < keys.size(); ++j) dimensions[j] = A[j].cols();
  VerticalBlockMatrix Ab(dimensions, b.size(), true);
  Vector bAtDelta = b;
  for (size_t j = 0; j < keys.size(); ++j) {
    Ab(j) = A[j];
    bAtDelta.noalias() -= A[j] * delta.at(keys[j]);
  }
  Ab(keys.size()) = b;

  // WhitenSystem takes the weights from the right-hand side that it is given.
  // Give it the one at delta. The one at theta is the last column of Ab.
  factor.noiseModel()->WhitenSystem(Ab.matrix(), bAtDelta);
  return std::make_shared<JacobianFactor>(keys, std::move(Ab));
}

/// Linearize a graph at theta, but take the weights of robust factors on fixed
/// variables at theta + delta.
inline GaussianFactorGraph::shared_ptr linearize(
    const NonlinearFactorGraph& graph, const Values& theta,
    const VectorValues& delta, const KeySet& fixed) {
  if (fixed.empty()) return graph.linearize(theta);

  // A graph may linearize in parallel, so leave all other factors to it.
  NonlinearFactorGraph others = graph;
  std::vector<std::pair<size_t, const NoiseModelFactor*>> robustFactors;
  for (size_t i = 0; i < graph.size(); ++i) {
    if (const NoiseModelFactor* robust = asRobustOn(fixed, graph[i])) {
      robustFactors.emplace_back(i, robust);
      others[i].reset();
    }
  }
  auto linearized = others.linearize(theta);
  for (const auto& [i, robust] : robustFactors)
    (*linearized)[i] = linearizeRobust(*robust, theta, delta);
  return linearized;
}

}  // namespace gtsam::internal
