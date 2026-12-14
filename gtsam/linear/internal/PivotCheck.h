/* ----------------------------------------------------------------------------
 * GTSAM Copyright 2010-2026, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415. See LICENSE for the license information.
 * -------------------------------------------------------------------------- */

#pragma once

#include <gtsam/base/CholeskyCheck.h>
#include <gtsam/linear/GaussianConditional.h>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/linear/VectorValues.h>
#include <gtsam/linear/linearExceptions.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <memory>
#include <set>
#include <stdexcept>

namespace gtsam::internal {

/// Scalar columns touched by hard equations, which carry no finite weight.
using HardColumns = std::set<std::pair<Key, DenseIndex>>;

/**
 * Accumulate unconstrained rows starting at the given factor slot.
 * Hard-constrained rows (sigma == 0) have no information scale and are skipped
 * row-wise so mixed-constraint factors still contribute their unconstrained
 * rows.
 */
inline void addUnconstrainedDiagonal(const GaussianFactorGraph& graph,
                                     size_t first,
                                     VectorValues& originalDiagonal,
                                     HardColumns* hardColumns = nullptr) {
  for (size_t index = first; index < graph.size(); ++index) {
    const auto& factor = graph[index];
    if (!factor) continue;
    const auto jacobian = std::dynamic_pointer_cast<JacobianFactor>(factor);
    if (!jacobian || !jacobian->isConstrained()) {
      factor->hessianDiagonalAdd(originalDiagonal);
      continue;
    }
    const SharedDiagonal& model = jacobian->get_model();
    const DenseIndex rows = jacobian->rows();
    if (hardColumns) {
      for (auto key = jacobian->begin(); key != jacobian->end(); ++key) {
        const auto block = jacobian->getA(key);
        for (DenseIndex r = 0; r < rows; ++r) {
          if (model->sigma(r) != 0.0) continue;
          for (DenseIndex c = 0; c < block.cols(); ++c)
            if (block(r, c) != 0.0) hardColumns->emplace(*key, c);
        }
      }
    }
    bool hasUnconstrainedRow = false;
    for (DenseIndex r = 0; r < rows; ++r) {
      if (model->sigma(r) != 0.0) {
        hasUnconstrainedRow = true;
        break;
      }
    }
    if (!hasUnconstrainedRow) continue;

    for (size_t pos = 0; pos < jacobian->size(); ++pos) {
      const Key key = jacobian->keys()[pos];
      const auto block = jacobian->getA(jacobian->begin() + pos);
      const DenseIndex cols = block.cols();
      auto [it, inserted] = originalDiagonal.emplace(key, cols);
      Vector& diag = it->second;
      if (inserted) diag.setZero();
      for (DenseIndex r = 0; r < rows; ++r) {
        const double sigma = model->sigma(r);
        if (sigma == 0.0) continue;
        const double invSigma = 1.0 / sigma;
        for (DenseIndex c = 0; c < cols; ++c) {
          const double whitened = block(r, c) * invSigma;
          diag(c) += whitened * whitened;
        }
      }
    }
  }
}

/// Compute the diagonal using only finite-noise rows.
inline VectorValues unconstrainedHessianDiagonal(
    const GaussianFactorGraph& graph, HardColumns* hardColumns = nullptr) {
  VectorValues originalDiagonal;
  addUnconstrainedDiagonal(graph, 0, originalDiagonal, hardColumns);
  return originalDiagonal;
}

/**
 * Reuse the undamped diagonal across LM trials. Default damping appends
 * priors to the same linear factors. A custom solve (e.g., Schur reduction)
 * can supply a different graph, which needs its own diagonal.
 */
struct PivotReference {
  const GaussianFactorGraph& linear;
  const VectorValues& diagonal;

  /// Add only the appended factors when the linearization is unchanged.
  VectorValues forGraph(const GaussianFactorGraph& graph) const {
    if (graph.size() < linear.size() ||
        !std::equal(linear.begin(), linear.end(), graph.begin()))
      return unconstrainedHessianDiagonal(graph);
    VectorValues result = diagonal;
    addUnconstrainedDiagonal(graph, linear.size(), result);
    return result;
  }
};

/**
 * Check a conditional's unconstrained frontal pivots against the original
 * graph's unconstrained Hessian diagonal using the shared overflow-safe
 * CholeskyCheck predicate.
 */
inline double checkConditionalPivots(const GaussianConditional& conditional,
                                     const VectorValues& originalDiagonal,
                                     double tolerance,
                                     const HardColumns* hardColumns = nullptr) {
  double minimum = std::numeric_limits<double>::infinity();
  const SharedDiagonal& model = conditional.get_model();
  const auto R = conditional.R();
  DenseIndex row = 0;
  for (auto frontal = conditional.beginFrontals();
       frontal != conditional.endFrontals(); ++frontal) {
    const DenseIndex dim = conditional.getDim(frontal);
    const auto entry = originalDiagonal.find(*frontal);
    if (entry == originalDiagonal.end()) {
      row += dim;
      continue;
    }
    const Vector& diagonal = entry->second;
    if (diagonal.size() != dim)
      throw std::invalid_argument("Pivot reference dimension mismatch");
    for (DenseIndex i = 0; i < diagonal.size(); ++i, ++row) {
      if (model && model->sigma(row) == 0.0) continue;
      const double rawPivot =
          model ? R(row, row) / model->sigma(row) : R(row, row);
      const double pivot = std::abs(rawPivot);
      // Eliminating a hard equality can transfer information to a component
      // with no original soft coefficient. As for a wholly constrained key,
      // there is no scale to normalize by. Still reject invalid soft pivots.
      if (diagonal(i) == 0.0 && pivot > 0.0 && std::isfinite(pivot) &&
          hardColumns && hardColumns->count({*frontal, i}))
        continue;
      if (!CholeskyCheck::accept(pivot, diagonal(i), tolerance)) {
        throw IndeterminateSystemException(*frontal);
      }
      minimum = std::min(minimum, (pivot / diagonal(i)) * pivot);
    }
  }
  return minimum;
}

/// Check each clique once, including trees with multiple frontal keys.
template <class TREE>
double checkTreePivots(const TREE& tree, const VectorValues& diagonal,
                       double tolerance,
                       const HardColumns* hardColumns = nullptr) {
  double minimum = std::numeric_limits<double>::infinity();
  for (const auto& [key, clique] : tree.nodes()) {
    if (!clique || !clique->conditional()) continue;
    const auto& conditional = *clique->conditional();
    if (key != conditional.firstFrontalKey()) continue;
    minimum = std::min(minimum, checkConditionalPivots(conditional, diagonal,
                                                       tolerance, hardColumns));
  }
  return minimum;
}

}  // namespace gtsam::internal
