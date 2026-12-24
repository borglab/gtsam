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
 * the error that its linear model has at the estimate, theta + delta. Solving
 * and weighting by turns is then iteratively reweighted least squares on one
 * linear model.
 */

#pragma once

#include <gtsam/dllexport.h>
#include <gtsam/inference/Factor.h>
#include <gtsam/inference/Key.h>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <gtsam/linear/VectorValues.h>
#include <gtsam/nonlinear/NonlinearFactorGraph.h>
#include <gtsam/nonlinear/Values.h>

#include <memory>
#include <unordered_map>

namespace gtsam::internal {

/// A robust factor with a fixed variable
struct GTSAM_EXPORT ReweightedFactor : public NonlinearFactor {
  /// The factor itself. It may gain variables, so always ask it for its keys.
  std::shared_ptr<const NoiseModelFactor> factor;

  /// The delta of its variables at which it was last weighted, one after the
  /// other in the order of its keys. It is empty if that is not known.
  Vector delta;

  explicit ReweightedFactor(
      const std::shared_ptr<const NoiseModelFactor>& robust,
      const Vector& weightedDelta = Vector())
      : NonlinearFactor(robust->keys()), factor(robust), delta(weightedDelta) {}

  /// Weight it at this estimate from now on.
  void moveTo(const VectorValues& estimate);

  /// Linearize it at theta, with the weights that this linear model has at
  /// theta + delta.
  GaussianFactor::shared_ptr linearize(const Values& theta) const override;

  size_t dim() const override { return factor->dim(); }
  bool sendable() const override { return factor->sendable(); }
};

using ReweightedFactors = std::unordered_map<FactorIndex, ReweightedFactor>;

/**
 * Return the factor if it has a robust noise model and a fixed variable, or
 * nullptr otherwise.
 */
GTSAM_EXPORT std::shared_ptr<const NoiseModelFactor> robustOnFixedVariable(
    const NonlinearFactor::shared_ptr& factor, const KeySet& fixedVariables);

/// Return all robust factors on fixed variables, at their places in the graph.
GTSAM_EXPORT ReweightedFactors findReweightedFactors(
    const NonlinearFactorGraph& graph, const KeySet& fixedVariables);

/// Linearize a graph at theta, but weight the given factors at theta + delta.
GTSAM_EXPORT GaussianFactorGraph::shared_ptr linearize(
    const NonlinearFactorGraph& graph, const Values& theta,
    const VectorValues& delta, ReweightedFactors* reweighted);

}  // namespace gtsam::internal
