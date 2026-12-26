/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/*
 * File: RobustLinearization.cpp
 * Purpose: Robust weights for variables with a fixed linearization point
 * Author: DLuminary
 */

#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/linear/NoiseModel.h>
#include <gtsam/nonlinear/internal/RobustLinearization.h>

#include <algorithm>
#include <utility>
#include <vector>

namespace gtsam::internal {

/* ************************************************************************* */
void ReweightedFactor::moveTo(const VectorValues& estimate) {
  DenseIndex position = 0;
  for (const Key key : factor->keys()) {
    const Vector& d = estimate.at(key);
    const DenseIndex end = position + d.size();
    if (delta.size() < end) delta.conservativeResize(end);
    delta.segment(position, d.size()) = d;
    position = end;
  }
}

/* ************************************************************************* */
GaussianFactor::shared_ptr ReweightedFactor::linearize(
    const Values& theta) const {
  if (!factor->active(theta)) return nullptr;

  // First the linear model without noise model
  const size_t n = factor->size();
  std::vector<Matrix> A(n);
  const Vector error = factor->unwhitenedError(theta, A);
  std::vector<DenseIndex> dimensions(n);
  for (size_t j = 0; j < n; ++j) dimensions[j] = A[j].cols();
  VerticalBlockMatrix Ab(dimensions, error.size(), true);
  for (size_t j = 0; j < n; ++j) Ab(j) = A[j];
  Ab(n) = -error;

  // WhitenSystem takes the weights from the right-hand side that it is given.
  // Give it the one that the linear model has at delta, and the one at theta as
  // the last column of the Jacobian.
  Vector b = Ab.matrix().col(delta.size());
  b.noalias() -= Ab.matrix().leftCols(delta.size()) * delta;
  factor->noiseModel()->WhitenSystem(Ab.matrix(), b);
  return std::make_shared<JacobianFactor>(factor->keys(), std::move(Ab));
}

/* ************************************************************************* */
std::shared_ptr<const NoiseModelFactor> robustOnFixedVariable(
    const NonlinearFactor::shared_ptr& factor, const KeySet& fixedVariables) {
  if (fixedVariables.empty()) return nullptr;
  const auto* robust = dynamic_cast<const NoiseModelFactor*>(factor.get());
  if (!robust ||
      !dynamic_cast<const noiseModel::Robust*>(robust->noiseModel().get())) {
    return nullptr;
  }
  const bool fixed = std::any_of(robust->begin(), robust->end(), [&](Key key) {
    return fixedVariables.exists(key);
  });
  if (!fixed) return nullptr;
  return {factor, robust};
}

/* ************************************************************************* */
ReweightedFactors findReweightedFactors(const NonlinearFactorGraph& graph,
                                        const KeySet& fixedVariables) {
  ReweightedFactors result;
  for (size_t i = 0; i < graph.size(); ++i) {
    if (const auto robust = robustOnFixedVariable(graph[i], fixedVariables))
      result.emplace(i, robust);
  }
  return result;
}

/* ************************************************************************* */
GaussianFactorGraph::shared_ptr linearize(const NonlinearFactorGraph& graph,
                                          const Values& theta,
                                          const VectorValues& delta,
                                          ReweightedFactors* reweighted) {
  if (reweighted->empty()) return graph.linearize(theta);

  // Leave the loop to a graph, which may linearize in parallel. It does not own
  // the reweighted factors.
  NonlinearFactorGraph reweightedGraph = graph;
  for (auto& [index, robust] : *reweighted) {
    robust.moveTo(delta);
    reweightedGraph[index] = NonlinearFactor::shared_ptr(
        NonlinearFactor::shared_ptr(), &robust);
  }
  return reweightedGraph.linearize(theta);
}

}  // namespace gtsam::internal
