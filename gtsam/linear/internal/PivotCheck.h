/* ----------------------------------------------------------------------------
 * GTSAM Copyright 2010-2026, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415. See LICENSE for the license information.
 * -------------------------------------------------------------------------- */

#pragma once

#include <gtsam/base/CholeskyCheck.h>
#include <gtsam/linear/GaussianBayesNet.h>
#include <gtsam/linear/GaussianBayesTree.h>
#include <gtsam/linear/GaussianConditional.h>
#include <gtsam/linear/GaussianFactorGraph.h>
#include <gtsam/linear/JacobianFactor.h>
#include <gtsam/linear/VectorValues.h>
#include <gtsam/linear/linearExceptions.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <memory>
#include <set>
#include <stdexcept>
#include <unordered_map>
#include <utility>
#include <vector>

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

/**
 * Thresholds for the check that sequential and multifrontal solves in
 * Gauss-Newton, Dogleg and Levenberg-Marquardt run after checkPivots. With D
 * the diagonal used by checkPivots, S = D^{-1/2} H D^{-1/2} has a unit
 * diagonal, and the normalized squared pivots are the squared diagonal of the
 * factor of S. Each of them is at least lambda_min(S), but the last pivot is
 * about lambda_min(S) / v^2, where v is the last variable's component of the
 * weakest unit eigenvector. Roundoff leaves lambda_min(S) small but nonzero
 * for a singular system, so its pivots can all pass when v is small, as with
 * widely varying weights.
 */
struct ScaledEigenvalueCheck {
  /**
   * Below this lambda_min(S) a Cholesky factor is singular to working
   * precision. Since S has a unit diagonal, 1 / lambda_min(S) is its condition
   * number up to the norm of S, and Cholesky error bounds grow with that
   * condition number times the unit roundoff 1.1e-16; below 1e-15 no digit is
   * guaranteed along the weakest direction. LAPACK's DPOSVX scales the same
   * way and reports a reciprocal condition number below machine precision as
   * singular to working precision. In validation, exactly singular Pose2
   * trees and loop graphs gave bounds of at most 2.5e-16 and anchored ones at
   * least 2.3e-14. Like LAPACK's warning, the check is conservative: some
   * structured systems below the tolerance still solve accurately.
   */
  static constexpr double choleskyTolerance = 1e-15;

  /**
   * Below this lambda_min(S) a QR factor is singular. QR factors the Jacobian
   * itself, so a singular system leaves lambda_min(S), the squared smallest
   * singular value of R D^{-1/2}, near the square of the roundoff. Every
   * normalized QR pivot is at least that singular value, so applying the
   * per-pivot QR tolerance to lambda_min(S) is that check made independent of
   * the ordering. In validation, singular loop graphs whose QR pivots all
   * passed gave bounds of at most 1.7e-34 and anchored graphs at least 2.3e-14.
   */
  static constexpr double qrTolerance =
      CholeskyCheck::qrMinimumNormalizedPivotSquared;

  /**
   * Smallest normalized squared pivot below which the bound is computed. The
   * bound costs three triangular solves, so solves whose pivots are all at
   * least 1e-6 skip it. In validation, singular graphs that passed the pivot
   * checks had minimum pivots between 1.6e-11 and 1.8e-8 with Cholesky and
   * between 2.2e-28 and 4.8e-26 with QR. A singular system above the trigger
   * needs v^2 below about 1e-10, i.e., diagonal entries spread over roughly ten
   * orders of magnitude along the weakest direction.
   */
  static constexpr double trigger = 1e-6;

  /**
   * Inverse-iteration steps. The first application of S^{-1} amplifies a
   * direction at roundoff level by orders of magnitude over the others, and
   * stopping early can only raise the bound.
   */
  static constexpr size_t iterations = 2;
};

/// Conditionals of a Bayes net in elimination order.
inline std::vector<const GaussianConditional*> eliminationOrder(
    const GaussianBayesNet& bayesNet) {
  std::vector<const GaussianConditional*> conditionals;
  for (const auto& conditional : bayesNet)
    if (conditional) conditionals.push_back(conditional.get());
  return conditionals;
}

/// Clique conditionals of a Bayes tree, each after all of its descendants.
inline std::vector<const GaussianConditional*> eliminationOrder(
    const GaussianBayesTree& bayesTree) {
  std::vector<const GaussianConditional*> conditionals;
  std::vector<GaussianBayesTree::sharedClique> stack(bayesTree.roots().begin(),
                                                     bayesTree.roots().end());
  while (!stack.empty()) {
    const GaussianBayesTree::sharedClique clique = stack.back();
    stack.pop_back();
    if (!clique) continue;
    if (clique->conditional())
      conditionals.push_back(clique->conditional().get());
    for (const auto& child : clique->children) stack.push_back(child);
  }
  // Pre-order lists each clique before its descendants.
  std::reverse(conditionals.begin(), conditionals.end());
  return conditionals;
}

/**
 * The factor R of a Gaussian Bayes net or tree laid out in one vector, in
 * elimination order, with the square roots of the diagonal D used by
 * checkPivots. Solving on the flat vector avoids the per-variable containers
 * of backSubstitute and backSubstituteTranspose. defined is false where
 * S = D^{-1/2} R^T R D^{-1/2} is undefined: a conditional whose noise model
 * is not unit (e.g., from hard constraints), a frontal variable without a
 * positive diagonal entry, or a parent outside the factorization.
 */
struct ScaledFactor {
  std::vector<const GaussianConditional*> conditionals;
  std::vector<DenseIndex> frontalOffsets;  ///< First entry of each conditional
  /// Offset and dimension of each conditional's parents.
  std::vector<std::vector<std::pair<DenseIndex, DenseIndex>>> parentBlocks;
  Vector roots;  ///< Square roots of D in the same layout
  bool defined = false;

  /// Lay out conditionals given in elimination order.
  ScaledFactor(std::vector<const GaussianConditional*> ordered,
               const VectorValues& diagonal)
      : conditionals(std::move(ordered)) {
    std::unordered_map<Key, DenseIndex> offsets;
    DenseIndex size = 0;
    for (const GaussianConditional* conditional : conditionals) {
      const SharedDiagonal& model = conditional->get_model();
      if (model && !model->isUnit()) return;
      frontalOffsets.push_back(size);
      for (auto frontal = conditional->beginFrontals();
           frontal != conditional->endFrontals(); ++frontal) {
        const auto entry = diagonal.find(*frontal);
        if (entry == diagonal.end() || !(entry->second.array() > 0.0).all())
          return;
        if (entry->second.size() != conditional->getDim(frontal))
          throw std::invalid_argument("Pivot reference dimension mismatch");
        offsets.emplace(*frontal, size);
        size += entry->second.size();
      }
    }
    roots.resize(size);
    forEachVariable([&](Key key, DenseIndex offset, DenseIndex dimension) {
      roots.segment(offset, dimension) = diagonal.at(key).cwiseSqrt();
    });
    for (const GaussianConditional* conditional : conditionals) {
      auto& blocks = parentBlocks.emplace_back();
      for (auto parent = conditional->beginParents();
           parent != conditional->endParents(); ++parent) {
        const auto entry = offsets.find(*parent);
        if (entry == offsets.end()) return;
        blocks.emplace_back(entry->second, conditional->getDim(parent));
      }
    }
    defined = size > 0;
  }

  /// Call function(key, offset, dimension) for each variable in layout order.
  template <class FUNCTION>
  void forEachVariable(FUNCTION&& function) const {
    for (size_t index = 0; index < conditionals.size(); ++index) {
      const GaussianConditional& conditional = *conditionals[index];
      DenseIndex offset = frontalOffsets[index];
      for (auto frontal = conditional.beginFrontals();
           frontal != conditional.endFrontals(); ++frontal) {
        const DenseIndex dimension = conditional.getDim(frontal);
        function(*frontal, offset, dimension);
        offset += dimension;
      }
    }
  }

  /// Overwrite values with R^{-T} values, first-eliminated variables first.
  void solveTranspose(Vector& values) const {
    for (size_t index = 0; index < conditionals.size(); ++index) {
      const GaussianConditional& conditional = *conditionals[index];
      const auto R = conditional.R();
      auto frontal = values.segment(frontalOffsets[index], R.rows());
      R.transpose().triangularView<Eigen::Lower>().solveInPlace(frontal);
      const auto S = conditional.S();
      DenseIndex column = 0;
      for (const auto& [offset, dimension] : parentBlocks[index]) {
        values.segment(offset, dimension).noalias() -=
            S.middleCols(column, dimension).transpose() * frontal;
        column += dimension;
      }
    }
  }

  /// Overwrite values with R^{-1} values, last-eliminated variables first.
  void solve(Vector& values) const {
    for (size_t step = 0; step < conditionals.size(); ++step) {
      const size_t index = conditionals.size() - 1 - step;
      const GaussianConditional& conditional = *conditionals[index];
      const auto R = conditional.R();
      auto frontal = values.segment(frontalOffsets[index], R.rows());
      const auto S = conditional.S();
      DenseIndex column = 0;
      for (const auto& [offset, dimension] : parentBlocks[index]) {
        frontal.noalias() -=
            S.middleCols(column, dimension) * values.segment(offset, dimension);
        column += dimension;
      }
      R.triangularView<Eigen::Upper>().solveInPlace(frontal);
    }
  }
};

/// Pseudo-random value in [-0.5, 0.5) that depends only on key and component.
inline double inverseIterationStart(Key key, DenseIndex component) {
  // SplitMix64, so the start does not depend on container traversal order.
  std::uint64_t mixed =
      key + 0x9E3779B97F4A7C15ULL * static_cast<std::uint64_t>(component + 1);
  mixed = (mixed ^ (mixed >> 30)) * 0xBF58476D1CE4E5B9ULL;
  mixed = (mixed ^ (mixed >> 27)) * 0x94D049BB133111EBULL;
  mixed ^= mixed >> 31;
  return static_cast<double>(mixed >> 11) * 0x1p-53 - 0.5;
}

/**
 * Upper bound on lambda_min(S), S = D^{-1/2} R^T R D^{-1/2}, for the factor R
 * of a Gaussian Bayes net or tree and the diagonal D passed to checkPivots.
 * Inverse iteration from a fixed pseudo-random start applies S^{-1} with the
 * triangular solves of ScaledFactor and returns 1 / (x^T S^{-1} x) for the
 * last unit iterate x. The last iteration costs one triangular solve and every
 * other iteration two. More iterations can only lower the bound. Returns
 * infinity where S is undefined (see ScaledFactor). If weakest is not null, it
 * receives the variable with the largest share of the last iterate.
 */
template <class FACTORIZATION>
double scaledSmallestEigenvalueBound(const FACTORIZATION& factorization,
                                     const VectorValues& diagonal,
                                     size_t iterations,
                                     Key* weakest = nullptr) {
  const ScaledFactor factor(eliminationOrder(factorization), diagonal);
  if (!factor.defined) return std::numeric_limits<double>::infinity();
  Vector iterate(factor.roots.size());
  factor.forEachVariable(
      [&iterate](Key key, DenseIndex offset, DenseIndex dimension) {
        for (DenseIndex i = 0; i < dimension; ++i)
          iterate(offset + i) = inverseIterationStart(key, i);
      });

  double bound = std::numeric_limits<double>::infinity();
  for (size_t step = 0; step < iterations; ++step) {
    iterate.normalize();
    // With t = R^{-T} D^{1/2} x, x^T S^{-1} x = t^T t and the next iterate
    // S^{-1} x is D^{1/2} R^{-1} t.
    Vector transposed = iterate.cwiseProduct(factor.roots);
    factor.solveTranspose(transposed);
    bound = 1.0 / transposed.squaredNorm();
    if (step + 1 < iterations) {
      factor.solve(transposed);
      iterate = transposed.cwiseProduct(factor.roots);
    }
  }

  if (weakest) {
    *weakest = factor.conditionals.front()->firstFrontalKey();
    double largest = 0.0;
    factor.forEachVariable(
        [&](Key key, DenseIndex offset, DenseIndex dimension) {
          const double norm = iterate.segment(offset, dimension).norm();
          if (norm > largest) {
            largest = norm;
            *weakest = key;
          }
        });
  }
  return bound;
}

/**
 * Throw IndeterminateSystemException if a factorization that passed
 * checkPivots is singular by ScaledEigenvalueCheck, where tolerance is
 * ScaledEigenvalueCheck::choleskyTolerance or qrTolerance. minimumPivot is
 * what checkPivots returned for the same diagonal; at or above
 * ScaledEigenvalueCheck::trigger nothing is computed. The exception names the
 * variable with the largest share of the weakest direction.
 */
template <class FACTORIZATION>
void checkScaledSmallestEigenvalue(const FACTORIZATION& factorization,
                                   const VectorValues& diagonal,
                                   double minimumPivot, double tolerance) {
  if (!(minimumPivot < ScaledEigenvalueCheck::trigger)) return;
  Key weakest = 0;
  const double bound = scaledSmallestEigenvalueBound(
      factorization, diagonal, ScaledEigenvalueCheck::iterations, &weakest);
  if (!(bound >= tolerance)) throw IndeterminateSystemException(weakest);
}

}  // namespace gtsam::internal
