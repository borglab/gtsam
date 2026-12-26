/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    cholesky.cpp
 * @brief   Efficient incomplete Cholesky on rank-deficient matrices, todo: constrained Cholesky
 * @author  Richard Roberts
 * @author  Frank Dellaert
 * @date    Nov 5, 2010
 */

#include <gtsam/base/cholesky.h>
#include <gtsam/base/CholeskyCheck.h>
#include <gtsam/base/timing.h>

#include <Eigen/Cholesky>
#include <cassert>
#include <cmath>
#include <limits>

using namespace std;

namespace gtsam {

static const double negativePivotThreshold = -1e-1;
static const double zeroPivotThreshold = 1e-6;
/* ************************************************************************* */
pair<size_t, bool> choleskyCareful(Matrix& ATA, int order) {
  // Check that the matrix is square (we do not check for symmetry)
  assert(ATA.rows() == ATA.cols());

  // Negative order means factor the entire matrix
  const Eigen::Index n = order < 0 ? ATA.rows() : order;
  assert(n <= ATA.rows());

  // A positive definite matrix does not need pivoting. For any other matrix,
  // choleskyPartial returns false and leaves ATA as it is.
  if (choleskyPartial(ATA, static_cast<size_t>(n))) {
    return {static_cast<size_t>(n), true};
  }

  // Judge roundoff separately for each variable, because their information can
  // differ by many orders of magnitude. A diagonal entry up to 1e-12 is no
  // information at all.
  const Matrix A = ATA.selfadjointView<Eigen::Upper>();
  Vector pivots = A.diagonal().head(n);
  const double negligible = zeroPivotThreshold * zeroPivotThreshold;
  const Vector epsilon = numeric_limits<double>::epsilon() * pivots;
  const Vector roundoff =
      (pivots.array() > negligible)
          .select(4.0 * static_cast<double>(n) * epsilon, negligible);

  // Find L with A = L * L', always taking the largest pivot that is left. A
  // small one can be all roundoff, and dividing by it would amplify that.
  Matrix L(A.rows(), n);
  Vector remaining = Vector::Ones(n);  // 0 for variables that had their pivot
  Eigen::Index rank = 0, k;
  bool accurate = true;
  while (true) {
    const double pivot =
        (pivots.array() > roundoff.array()).select(pivots, 0.0).maxCoeff(&k);
    if (!(pivot > 0.0)) break;
    auto column = L.col(rank);
    column = A.col(k);
    column.noalias() -= L.leftCols(rank) * L.row(k).head(rank).transpose();
    // Only roundoff can be left here for variables that had their pivot. After
    // a tiny pivot, a large right-hand side would amplify it, so leave it out.
    // For the same reason, use the same value of this pivot everywhere.
    column.head(n).array() *= remaining.array();
    column(k) = pivot;
    // This pivot takes column(i)^2 / pivot from diagonal entry i. In a
    // semidefinite matrix, that is at most what is left there, so at most the
    // largest pivot, or roundoff. If it is well above, this pivot is roundoff.
    if ((column.head(n).array().square() <=
         4.0 * pivot * epsilon.array().max(pivot))
            .all()) {
      accurate &= internal::CholeskyCheck::acceptSquared(pivot, A(k, k));
      column /= std::sqrt(pivot);
      pivots -= column.head(n).cwiseAbs2();
      remaining(k) = 0.0;
      ++rank;
    } else if ((pivots.array() - column.head(n).array().square() / pivot <
                    negativePivotThreshold &&
                column.head(n).array().abs() > roundoff.maxCoeff())
                   .any()) {
      // It would leave a clearly negative pivot, and not because of roundoff in
      // the largest entries. So the matrix is indefinite.
      return {static_cast<size_t>(rank), false};
    }
    pivots(k) = 0.0;
  }

  // Only roundoff is left of the other variables now, unless the matrix is
  // indefinite. If a pivot was close to roundoff, those that were left out can
  // be lost information. Then only accept a rest that is small in absolute
  // terms.
  if (rank > 0) {  // Eigen cannot update with an empty matrix
    ATA.selfadjointView<Eigen::Upper>().rankUpdate(L.leftCols(rank), -1.0);
  }
  Matrix rest = ATA.topLeftCorner(n, n).triangularView<Eigen::Upper>();
  rest = remaining.asDiagonal() * rest * remaining.asDiagonal();
  Vector limit = Vector::Constant(n, -negativePivotThreshold);
  if (accurate) limit = limit.cwiseMax(roundoff);
  limit = limit.cwiseSqrt();
  const bool success =
      (rest.array().abs() < (limit * limit.transpose()).array()).all();

  // Make L' upper trapezoidal, with a positive diagonal
  Matrix R = L.leftCols(rank).transpose();
  if (!R.isUpperTriangular(0.0)) inplace_QR(R);
  for (Eigen::Index i = 0; i < rank; ++i) {
    if (R(i, i) < 0.0) R.row(i) *= -1.0;
  }
  ATA.topRows(n).setZero();
  ATA.topRows(rank) = R;
  return {static_cast<size_t>(rank), success};
}

/* ************************************************************************* */
bool choleskyPartial(Matrix& ABC, size_t nFrontal, size_t topleft) {
  gttic(choleskyPartial);
  if (nFrontal == 0)
    return true;

  assert(ABC.cols() == ABC.rows());
  assert(size_t(ABC.rows()) >= topleft);
  const size_t n = static_cast<size_t>(ABC.rows() - topleft);
  assert(nFrontal <= size_t(n));

  // Create views on blocks
  auto A = ABC.block(topleft, topleft, nFrontal, nFrontal);
  auto B = ABC.block(topleft, topleft + nFrontal, nFrontal, n - nFrontal);
  auto C = ABC.block(topleft + nFrontal, topleft + nFrontal, n - nFrontal, n - nFrontal);

  // Compute Cholesky factorization A = R'*R.
  gttic(LLT);
  if (!A.diagonal().allFinite() || (A.diagonal().array() <= 0.0).any()) {
    return false;
  }
  Eigen::LLT<Matrix, Eigen::Upper> llt(A);
  Eigen::ComputationInfo lltResult = llt.info();
  if (lltResult != Eigen::Success) {
    return false;
  }
  const auto upperFactor = llt.matrixU();
  for (DenseIndex index = 0; index < upperFactor.rows(); ++index) {
    const double pivot = upperFactor(index, index);
    if (!internal::CholeskyCheck::accept(
            pivot, A(index, index))) {
      return false;
    }
  }
  auto R = A.triangularView<Eigen::Upper>();
  R = upperFactor;
  gttoc(LLT);

  // Compute S = inv(R') * B
  gttic(compute_S);
  if (nFrontal < n)
    R.transpose().solveInPlace(B);
  gttoc(compute_S);

  // Compute L = C - S' * S
  gttic(compute_L);
  if (nFrontal < n)
    C.selfadjointView<Eigen::Upper>().rankUpdate(B.transpose(), -1.0);
  gttoc(compute_L);

  return true;
}
}  // namespace gtsam
