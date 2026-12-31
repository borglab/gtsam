/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    QcqpOptimality.h
 * @brief   Global optimality conditions of a QCQP: numerical routines shared by
 *          QcqpProblem::certify and RiemannianStaircaseOptimizer.
 * @author  Zhexin Xu
 * @author  David M. Rosen
 * @author  Avinash Subramanian
 */

#pragma once

#include <gtsam/base/Matrix.h>
#include <gtsam/constrained/NonlinearEqualityConstraint.h>
#include <gtsam/constrained/QuadraticConstraint.h>
#include <gtsam/linear/VectorValues.h>
#include <gtsam/nonlinear/Values.h>

#include <Eigen/Sparse>
#include <vector>

namespace gtsam {
namespace internal {

/// Entries of a sparse matrix under assembly. Duplicates are summed.
using Triplets = std::vector<Eigen::Triplet<double>>;

/**
 * Append a block of a symmetric matrix, together with its transpose when it is
 * off the diagonal. Only the upper triangle of a diagonal block is read.
 */
void appendSymmetricBlock(const Eigen::Ref<const Matrix>& block, size_t row,
                          size_t column, Triplets* triplets);

/**
 * Append (lambda / sigma) sym(A) for a quadratic equality at its variable's
 * offset. The multiplier lambda pairs with the factor's whitened residual,
 * which a GreaterEqual descriptor negates, so the term is then negated too.
 */
void appendMultiplierTerm(const QuadraticEqualityConstraintFactor& factor,
                          double lambda, size_t offset, Triplets* triplets);

/// Multipliers recovered from a point, with the residual they leave.
struct LeastSquaresMultipliers {
  /// One entry per constraint, paired with its whitened residual h / sigma.
  std::vector<Vector> lambda;
  /// Gradient of the Lagrangian, for every variable in the cost gradient.
  VectorValues residual;
  /// False if the constraint gradients on some variable are dependent.
  bool independent = true;
};

/**
 * Find the multipliers of unary equality constraints that best cancel the cost
 * gradient, min_lambda ||costGradient + sum_m lambda_m grad h_m(values)||.
 * The problem separates into one small rank-revealing QR per variable. If the
 * constraint gradients are dependent, this returns the least-norm solution.
 *
 * @param constraints Equality constraints on one variable each.
 * @param values Point at which to evaluate the constraint gradients.
 * @param costGradient Cost gradient at that point, with an entry for every
 * constrained variable. Matrix variables are vectorized by column.
 * @param rankTolerance QR pivots at most this fraction of the largest one count
 * as zero.
 * @throws std::invalid_argument if a constraint involves several variables.
 */
LeastSquaresMultipliers leastSquaresMultipliers(
    const NonlinearEqualityConstraints& constraints, const Values& values,
    VectorValues costGradient, double rankTolerance);

/**
 * Test a symmetric matrix by sparse Cholesky of S + tolerance * I. Success
 * shows that no eigenvalue is below -tolerance, and is much cheaper than an
 * eigenvalue computation. A matrix with NaN or infinite entries fails.
 */
bool isPositiveSemidefinite(const Eigen::SparseMatrix<double>& S,
                            double tolerance);

}  // namespace internal
}  // namespace gtsam
