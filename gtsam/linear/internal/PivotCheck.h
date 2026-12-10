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

#include <cmath>
#include <memory>

namespace gtsam::internal {

/**
 * Compute the Hessian diagonal of the unconstrained rows of a factor graph.
 * Hard-constrained rows (sigma == 0) have no information scale and are skipped
 * row-wise so mixed-constraint factors still contribute their unconstrained
 * rows.
 */
inline VectorValues unconstrainedHessianDiagonal(
    const GaussianFactorGraph& eliminated) {
  VectorValues originalDiagonal;
  for (const auto& factor : eliminated) {
    if (!factor) continue;
    const auto jacobian = std::dynamic_pointer_cast<JacobianFactor>(factor);
    if (!jacobian || !jacobian->isConstrained()) {
      factor->hessianDiagonalAdd(originalDiagonal);
      continue;
    }
    const SharedDiagonal& model = jacobian->get_model();
    const DenseIndex rows = jacobian->rows();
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
  return originalDiagonal;
}

/**
 * Check a conditional's unconstrained frontal pivots against the original
 * graph's unconstrained Hessian diagonal using the shared overflow-safe
 * CholeskyCheck predicate.
 */
inline void checkConditionalPivots(const GaussianConditional& conditional,
                                   const VectorValues& originalDiagonal,
                                   double tolerance) {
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
    for (DenseIndex i = 0; i < diagonal.size(); ++i, ++row) {
      if (model && model->sigma(row) == 0.0) continue;
      const double rawPivot =
          model ? R(row, row) / model->sigma(row) : R(row, row);
      const double pivot = std::abs(rawPivot);
      if (!CholeskyCheck::accept(pivot, diagonal(i), tolerance)) {
        throw IndeterminateSystemException(*frontal);
      }
    }
  }
}

}  // namespace gtsam::internal
