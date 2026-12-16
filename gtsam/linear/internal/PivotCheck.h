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

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <array>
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
 * factor of S. Each of them is at least lambda_min(S), but the last pivot,
 * 1 / (S^{-1})_{nn}, is at most, and usually about, lambda_min(S) / v^2, where
 * v is the last variable's component of the weakest unit eigenvector.
 * Roundoff leaves lambda_min(S) small but nonzero for a singular system, so
 * its pivots can all pass when v is small, as with widely varying weights.
 * The check estimates lambda_min(S) for each connected component of the
 * factorization. The estimate is an upper bound: it can miss a singular
 * system but, up to roundoff, does not reject one whose lambda_min(S) is at
 * least the tolerance.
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
   * least 2.2e-14. Like LAPACK's warning, the check is conservative: some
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
   * passed gave bounds of at most 1.7e-34 and anchored graphs at least 2.2e-14.
   */
  static constexpr double qrTolerance =
      CholeskyCheck::qrMinimumNormalizedPivotSquared;

  /**
   * The estimate is computed only when the smallest normalized squared pivot
   * is below trigger or the smallest diagonal entry is below
   * diagonalShareTrigger times the sum of the diagonal; otherwise it would
   * cost three triangular solves on every solve. The pivots of a singular
   * system stay above trigger only if v^2 is below lambda_min(S) / trigger,
   * about 2.5e-10 at the roundoff level of singular systems. For a free
   * translation, v^2 of a variable is its share of the diagonal, which the
   * share trigger catches with a margin of four. Both are heuristics for when
   * to look, not part of the test. In validation, singular trees and loop
   * graphs that passed the pivot checks had minimum pivots between 1.6e-11
   * and 1.8e-8 with Cholesky and between 2.2e-28 and 4.8e-26 with QR.
   * Singular four-position chains with weights spanning ten orders of
   * magnitude passed with minimum pivots up to 4.7e-6 and smallest shares of
   * about 1e-11. w10000 and sphere2500, with minimum pivots 4.5e-6 and 3.7e-5
   * and smallest shares 6.2e-8 and 8.8e-7, compute nothing.
   */
  static constexpr double trigger = 1e-6;
  static constexpr double diagonalShareTrigger = 1e-9;

  /**
   * Components whose two-step estimate is below refinementMargin times the
   * tolerance get a second estimate from three inverse-iteration vectors, for
   * two more triangular solves. Two steps can settle on a second weak
   * direction just above the tolerance when the start barely overlaps the
   * weakest one. If lambda_min(S) is below the tolerance but the two-step
   * estimate is above refinementMargin times the tolerance, the start's
   * component along the weakest direction is below refinementMargin^(-3/2),
   * 3e-5, times its component along the other. For starts with
   * random-looking entries that happens with probability at most about 2e-5,
   * or 6e-4 with a margin of 1e2. A larger margin would refine more
   * well-posed components, for two solves each.
   */
  static constexpr double refinementMargin = 1e3;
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
 * checkPivots and the connected component of each conditional. Solving on the
 * flat vector avoids the per-variable containers of backSubstitute and
 * backSubstituteTranspose. A component is left out where
 * S = D^{-1/2} R^T R D^{-1/2} is undefined for it: a conditional whose noise
 * model is not unit (e.g., from hard constraints), a frontal variable without
 * a positive diagonal entry, or a parent outside the factorization.
 */
struct ScaledFactor {
  /// Conditionals of the components kept, in elimination order.
  std::vector<const GaussianConditional*> conditionals;
  /// First entry of each conditional, then the total size.
  std::vector<DenseIndex> offsets;
  /// Component of each conditional, from 0 to componentCount - 1.
  std::vector<size_t> components;
  size_t componentCount = 0;
  /// Range of each conditional in parentBlocks, then the total.
  std::vector<size_t> parentBegin;
  /// Offset and dimension of each parent of each conditional.
  std::vector<std::pair<DenseIndex, DenseIndex>> parentBlocks;
  Vector sqrtDiagonal;           ///< Square roots of D in the same layout
  DenseIndex maxParentSize = 0;  ///< Largest total parent dimension

  /// Lay out conditionals given in elimination order.
  ScaledFactor(const std::vector<const GaussianConditional*>& ordered,
               const VectorValues& diagonal) {
    const size_t count = ordered.size();
    size_t frontalCount = 0, parentCount = 0;
    for (const GaussianConditional* conditional : ordered) {
      frontalCount += conditional->nrFrontals();
      parentCount += conditional->nrParents();
    }
    // Conditional of each frontal variable, and the variable's offset in it.
    std::unordered_map<Key, std::pair<size_t, DenseIndex>> owners;
    owners.reserve(frontalCount);
    for (size_t index = 0; index < count; ++index) {
      DenseIndex within = 0;
      for (auto frontal = ordered[index]->beginFrontals();
           frontal != ordered[index]->endFrontals(); ++frontal) {
        owners.emplace(*frontal, std::make_pair(index, within));
        within += ordered[index]->getDim(frontal);
      }
    }

    // Union-find over conditionals linked through their parents. Each key is
    // looked up once: the diagonal of each frontal variable and the owner of
    // each parent are kept, in order, for the layout below.
    std::vector<size_t> link(count);
    for (size_t index = 0; index < count; ++index) link[index] = index;
    const auto find = [&link](size_t index) {
      while (link[index] != index) index = link[index] = link[link[index]];
      return index;
    };
    const size_t none = std::numeric_limits<size_t>::max();
    std::vector<const Vector*> frontalDiagonals;
    frontalDiagonals.reserve(frontalCount);
    std::vector<std::pair<size_t, DenseIndex>> parentOwners;
    parentOwners.reserve(parentCount);
    std::vector<bool> usable(count, true);
    for (size_t index = 0; index < count; ++index) {
      const GaussianConditional& conditional = *ordered[index];
      const SharedDiagonal& model = conditional.get_model();
      if (model && !model->isUnit()) usable[index] = false;
      for (auto frontal = conditional.beginFrontals();
           frontal != conditional.endFrontals(); ++frontal) {
        const auto entry = diagonal.find(*frontal);
        if (entry == diagonal.end() || !(entry->second.array() > 0.0).all()) {
          usable[index] = false;
          frontalDiagonals.push_back(nullptr);
          continue;
        }
        if (entry->second.size() != conditional.getDim(frontal))
          throw std::invalid_argument("Pivot reference dimension mismatch");
        frontalDiagonals.push_back(&entry->second);
      }
      for (auto parent = conditional.beginParents();
           parent != conditional.endParents(); ++parent) {
        const auto entry = owners.find(*parent);
        if (entry == owners.end()) {
          usable[index] = false;
          parentOwners.emplace_back(none, 0);
        } else {
          link[find(index)] = find(entry->second.first);
          parentOwners.push_back(entry->second);
        }
      }
    }
    std::vector<bool> keep(count, true);
    for (size_t index = 0; index < count; ++index)
      if (!usable[index]) keep[find(index)] = false;

    std::vector<size_t> componentOfRoot(count, none);
    std::vector<DenseIndex> offsetOf(count, -1);  // -1 for those left out
    DenseIndex size = 0;
    for (size_t index = 0; index < count; ++index) {
      const size_t root = find(index);
      if (!keep[root]) continue;
      if (componentOfRoot[root] == none)
        componentOfRoot[root] = componentCount++;
      conditionals.push_back(ordered[index]);
      components.push_back(componentOfRoot[root]);
      offsets.push_back(size);
      offsetOf[index] = size;
      size += ordered[index]->R().rows();
    }
    offsets.push_back(size);

    sqrtDiagonal.resize(size);
    parentBegin.reserve(conditionals.size() + 1);
    size_t frontalCursor = 0, parentCursor = 0;
    for (size_t index = 0; index < count; ++index) {
      const GaussianConditional& conditional = *ordered[index];
      const size_t frontals = conditional.nrFrontals();
      const size_t parents = conditional.nrParents();
      if (offsetOf[index] >= 0) {
        DenseIndex offset = offsetOf[index];
        for (size_t i = 0; i < frontals; ++i) {
          const Vector& entries = *frontalDiagonals[frontalCursor + i];
          sqrtDiagonal.segment(offset, entries.size()) = entries.cwiseSqrt();
          offset += entries.size();
        }
        parentBegin.push_back(parentBlocks.size());
        auto parent = conditional.beginParents();
        for (size_t i = 0; i < parents; ++i, ++parent) {
          const auto& [owner, within] = parentOwners[parentCursor + i];
          parentBlocks.emplace_back(offsetOf[owner] + within,
                                    conditional.getDim(parent));
        }
        maxParentSize = std::max(maxParentSize, conditional.S().cols());
      }
      frontalCursor += frontals;
      parentCursor += parents;
    }
    parentBegin.push_back(parentBlocks.size());
  }

  /// Call function(key, offset, dimension, component) for each variable.
  template <class FUNCTION>
  void forEachVariable(FUNCTION&& function) const {
    for (size_t index = 0; index < conditionals.size(); ++index) {
      const GaussianConditional& conditional = *conditionals[index];
      DenseIndex offset = offsets[index];
      for (auto frontal = conditional.beginFrontals();
           frontal != conditional.endFrontals(); ++frontal) {
        const DenseIndex dimension = conditional.getDim(frontal);
        function(*frontal, offset, dimension, components[index]);
        offset += dimension;
      }
    }
  }

  /// Call function(component, offset, size) for the entries of each
  /// conditional.
  template <class FUNCTION>
  void forEachBlock(FUNCTION&& function) const {
    for (size_t index = 0; index < conditionals.size(); ++index)
      function(components[index], offsets[index],
               offsets[index + 1] - offsets[index]);
  }

  /// Scale each component's part of values to unit norm.
  void normalizeComponents(Vector& values) const {
    std::vector<double> squaredNorms(componentCount, 0.0);
    forEachBlock([&](size_t component, DenseIndex offset, DenseIndex size) {
      squaredNorms[component] += values.segment(offset, size).squaredNorm();
    });
    forEachBlock([&](size_t component, DenseIndex offset, DenseIndex size) {
      values.segment(offset, size) /= std::sqrt(squaredNorms[component]);
    });
  }

  /// Overwrite values with R^{-T} values, first-eliminated variables first.
  void solveTranspose(Vector& values) const {
    Vector parents(maxParentSize);
    for (size_t index = 0; index < conditionals.size(); ++index) {
      const GaussianConditional& conditional = *conditionals[index];
      const auto R = conditional.R();
      auto frontal = values.segment(offsets[index], R.rows());
      R.transpose().triangularView<Eigen::Lower>().solveInPlace(frontal);
      const auto S = conditional.S();
      auto updates = parents.head(S.cols());
      updates.noalias() = S.transpose() * frontal;
      DenseIndex column = 0;
      for (size_t block = parentBegin[index]; block < parentBegin[index + 1];
           ++block) {
        const auto& [offset, dimension] = parentBlocks[block];
        values.segment(offset, dimension) -= updates.segment(column, dimension);
        column += dimension;
      }
    }
  }

  /// Overwrite values with R^{-1} values, last-eliminated variables first.
  void solve(Vector& values) const {
    Vector parents(maxParentSize);
    for (size_t step = 0; step < conditionals.size(); ++step) {
      const size_t index = conditionals.size() - 1 - step;
      const GaussianConditional& conditional = *conditionals[index];
      const auto R = conditional.R();
      const auto S = conditional.S();
      auto gathered = parents.head(S.cols());
      DenseIndex column = 0;
      for (size_t block = parentBegin[index]; block < parentBegin[index + 1];
           ++block) {
        const auto& [offset, dimension] = parentBlocks[block];
        gathered.segment(column, dimension) = values.segment(offset, dimension);
        column += dimension;
      }
      auto frontal = values.segment(offsets[index], R.rows());
      frontal.noalias() -= S * gathered;
      R.triangularView<Eigen::Upper>().solveInPlace(frontal);
    }
  }

  /// t = R^{-T} D^{1/2} x, so that x^T S^{-1} x = t^T t.
  Vector halfInverse(const Vector& x) const {
    Vector t = x.cwiseProduct(sqrtDiagonal);
    solveTranspose(t);
    return t;
  }

  /// S^{-1} x = D^{1/2} R^{-1} t for t = halfInverse(x), with each
  /// component's part scaled to unit norm.
  Vector nextIterate(const Vector& t) const {
    Vector x = t;
    solve(x);
    x.array() *= sqrtDiagonal.array();
    normalizeComponents(x);
    return x;
  }
};

/// Pseudo-random value in (-0.5, 0.5), never zero, that depends only on key
/// and component, so no component of the start vector is zero.
inline double inverseIterationStart(Key key, DenseIndex component) {
  // SplitMix64, so the start does not depend on container traversal order.
  std::uint64_t mixed =
      key + 0x9E3779B97F4A7C15ULL * static_cast<std::uint64_t>(component + 1);
  mixed = (mixed ^ (mixed >> 30)) * 0xBF58476D1CE4E5B9ULL;
  mixed = (mixed ^ (mixed >> 27)) * 0x94D049BB133111EBULL;
  mixed ^= mixed >> 31;
  return (static_cast<double>(mixed >> 12) + 0.5) * 0x1p-52 - 0.5;
}

/// Upper bound on lambda_min(S) and a variable in the corresponding direction.
struct ScaledEigenvalueBound {
  double bound = std::numeric_limits<double>::infinity();
  Key weakest = 0;
};

/**
 * Largest Rayleigh-Ritz value of S^{-1} on the span of vectors x_a, given
 * gram(a, b) = x_a^T x_b and inverse(a, b) = x_a^T S^{-1} x_b. coefficients
 * receives the Ritz vector in terms of the x_a. Directions where the x_a are
 * numerically dependent, with a gram eigenvalue below 1e-12 of the largest,
 * are dropped: roundoff in gram and inverse, near 1e-16 relative, is amplified
 * by up to the inverse of that eigenvalue, so to at most about 1e-4. Dropping
 * a direction only shrinks the subspace, so the reciprocal of the result stays
 * an upper bound on lambda_min(S).
 */
inline double largestRitzValue(const Matrix3& gram, const Matrix3& inverse,
                               Vector3* coefficients) {
  const Eigen::SelfAdjointEigenSolver<Matrix3> gramEigen(gram);
  const Vector3& values = gramEigen.eigenvalues();  // ascending
  Matrix3 basis;
  Eigen::Index rank = 0;
  for (Eigen::Index i = 2; i >= 0 && values(i) > 1e-12 * values(2); --i)
    basis.col(rank++) = gramEigen.eigenvectors().col(i) / std::sqrt(values(i));
  if (rank == 0) return 0.0;
  const auto kept = basis.leftCols(rank);
  const Eigen::SelfAdjointEigenSolver<Matrix> projected(kept.transpose() *
                                                        inverse * kept);
  *coefficients = kept * projected.eigenvectors().col(rank - 1);
  return projected.eigenvalues()(rank - 1);
}

/**
 * Upper bound on lambda_min(S), S = D^{-1/2} R^T R D^{-1/2}, for the factor R
 * of a Gaussian Bayes net or tree and the diagonal D passed to checkPivots,
 * over the connected components that ScaledFactor keeps. Two steps of inverse
 * iteration from a fixed pseudo-random start x0 cost three triangular solves
 * and give each component the quotient x^T x / x^T S^{-1} x of its part x of
 * x1 = S^{-1} x0. Components are independent: S is block diagonal over them,
 * and each one's part of every iterate is scaled to unit norm on its own. A
 * component whose quotient is at least tolerance but below refinementMargin
 * times tolerance also gets the Rayleigh-Ritz value of S^{-1} on its parts of
 * x0, x1 and x2, for two more solves. Each value is an upper bound on that
 * component's lambda_min(S).
 * weakest is the variable with the largest share of the vector behind the
 * smallest value, so it lies in the component that value comes from.
 */
template <class FACTORIZATION>
ScaledEigenvalueBound scaledSmallestEigenvalueBound(
    const FACTORIZATION& factorization, const VectorValues& diagonal,
    double tolerance,
    double refinementMargin = ScaledEigenvalueCheck::refinementMargin) {
  ScaledEigenvalueBound result;
  const ScaledFactor factor(eliminationOrder(factorization), diagonal);
  if (factor.componentCount == 0) return result;
  const size_t count = factor.componentCount;

  Vector x0(factor.sqrtDiagonal.size());
  factor.forEachVariable(
      [&x0](Key key, DenseIndex offset, DenseIndex dimension, size_t) {
        for (DenseIndex i = 0; i < dimension; ++i)
          x0(offset + i) = inverseIterationStart(key, i);
      });
  factor.normalizeComponents(x0);
  const Vector t0 = factor.halfInverse(x0);
  const Vector x1 = factor.nextIterate(t0);
  const Vector t1 = factor.halfInverse(x1);

  // Each component's part of x1 has unit norm, so its quotient is 1 / t^T t.
  std::vector<double> inverseForms(count, 0.0);
  factor.forEachBlock(
      [&](size_t component, DenseIndex offset, DenseIndex size) {
        inverseForms[component] += t1.segment(offset, size).squaredNorm();
      });
  std::vector<double> estimates(count);
  std::vector<bool> refine(count, false);
  bool refining = false;
  for (size_t component = 0; component < count; ++component) {
    estimates[component] = 1.0 / inverseForms[component];
    if (estimates[component] >= tolerance &&
        estimates[component] < refinementMargin * tolerance) {
      refine[component] = true;
      refining = true;
    }
  }

  // Coefficients of the vector behind each estimate in terms of x0, x1, x2.
  std::vector<Vector3> coefficients(count, Vector3(0.0, 1.0, 0.0));
  Vector x2, t2;
  if (refining) {
    x2 = factor.nextIterate(t1);
    t2 = factor.halfInverse(x2);
    const std::array<const Vector*, 3> xs{&x0, &x1, &x2}, ts{&t0, &t1, &t2};
    std::vector<Matrix3> grams(count, Matrix3::Zero());
    std::vector<Matrix3> inverses(count, Matrix3::Zero());
    factor.forEachBlock([&](size_t component, DenseIndex offset,
                            DenseIndex size) {
      if (!refine[component]) return;
      for (Eigen::Index a = 0; a < 3; ++a) {
        for (Eigen::Index b = a; b < 3; ++b) {
          grams[component](a, b) +=
              xs[a]->segment(offset, size).dot(xs[b]->segment(offset, size));
          inverses[component](a, b) +=
              ts[a]->segment(offset, size).dot(ts[b]->segment(offset, size));
        }
      }
    });
    for (size_t component = 0; component < count; ++component) {
      if (!refine[component]) continue;
      Matrix3 gram = grams[component].selfadjointView<Eigen::Upper>();
      Matrix3 inverse = inverses[component].selfadjointView<Eigen::Upper>();
      Vector3 ritzVector;
      const double ritzValue = largestRitzValue(gram, inverse, &ritzVector);
      if (ritzValue > 1.0 / estimates[component]) {
        estimates[component] = 1.0 / ritzValue;
        coefficients[component] = ritzVector;
      }
    }
  }

  size_t weakestComponent = 0;
  for (size_t component = 0; component < count; ++component) {
    // A NaN estimate comes from a breakdown of the solves: treat as singular.
    if (!(estimates[component] >= 0.0)) estimates[component] = 0.0;
    if (estimates[component] < result.bound) {
      result.bound = estimates[component];
      weakestComponent = component;
    }
  }
  const Vector3& c = coefficients[weakestComponent];
  double largest = -1.0;
  factor.forEachVariable(
      [&](Key key, DenseIndex offset, DenseIndex dimension, size_t component) {
        if (component != weakestComponent) return;
        const auto part = [&](const Vector& x) {
          return x.segment(offset, dimension);
        };
        const double share =
            refining ? (c(0) * part(x0) + c(1) * part(x1) + c(2) * part(x2))
                           .squaredNorm()
                     : part(x1).squaredNorm();
        if (share > largest) {
          largest = share;
          result.weakest = key;
        }
      });
  return result;
}

/// Smallest diagonal entry divided by the sum of all entries.
inline double smallestDiagonalShare(const VectorValues& diagonal) {
  double smallest = std::numeric_limits<double>::infinity(), sum = 0.0;
  for (const auto& [key, entries] : diagonal) {
    if (entries.size() == 0) continue;
    smallest = std::min(smallest, entries.minCoeff());
    sum += entries.sum();
  }
  return smallest / sum;
}

/**
 * Throw IndeterminateSystemException if a factorization that passed
 * checkPivots is singular by ScaledEigenvalueCheck, where tolerance is
 * ScaledEigenvalueCheck::choleskyTolerance or qrTolerance. minimumPivot is
 * what checkPivots returned for the same diagonal; see
 * ScaledEigenvalueCheck::trigger for when nothing is computed. The exception
 * names the variable with the largest share of the weakest direction found,
 * which need not be where elimination would detect a problem.
 */
template <class FACTORIZATION>
void checkScaledSmallestEigenvalue(const FACTORIZATION& factorization,
                                   const VectorValues& diagonal,
                                   double minimumPivot, double tolerance) {
  if (!(minimumPivot < ScaledEigenvalueCheck::trigger) &&
      !(smallestDiagonalShare(diagonal) <
        ScaledEigenvalueCheck::diagonalShareTrigger))
    return;
  const ScaledEigenvalueBound estimate =
      scaledSmallestEigenvalueBound(factorization, diagonal, tolerance);
  if (!(estimate.bound >= tolerance))
    throw IndeterminateSystemException(estimate.weakest);
}

/**
 * Check a sequential or multifrontal factorization of the system whose
 * diagonal is passed: checkPivots, then checkScaledSmallestEigenvalue, with
 * the QR or Cholesky thresholds.
 */
template <class FACTORIZATION>
void checkFactorization(const FACTORIZATION& factorization,
                        const VectorValues& diagonal, bool qr) {
  const double minimumPivot = factorization.checkPivots(
      diagonal, qr ? GaussianBayesNet::qrPivotTolerance
                   : GaussianBayesNet::choleskyPivotTolerance);
  checkScaledSmallestEigenvalue(factorization, diagonal, minimumPivot,
                                qr ? ScaledEigenvalueCheck::qrTolerance
                                   : ScaledEigenvalueCheck::choleskyTolerance);
}

}  // namespace gtsam::internal
