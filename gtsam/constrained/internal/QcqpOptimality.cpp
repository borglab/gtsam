/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

// QcqpOptimality.cpp
// Global optimality conditions of a QCQP, shared by QcqpProblem::certify and
// RiemannianStaircaseOptimizer.
// Authors: Zhexin Xu, David M. Rosen, Avinash Subramanian

#include <gtsam/constrained/internal/QcqpOptimality.h>

#include <Eigen/QR>
#include <Eigen/SparseCholesky>
#include <map>
#include <stdexcept>
#include <utility>

namespace gtsam {
namespace internal {

/* ************************************************************************* */
void appendSymmetricBlock(const Eigen::Ref<const Matrix>& block, size_t row,
                          size_t column, Triplets* triplets) {
  const bool diagonal = row == column;
  for (DenseIndex r = 0; r < block.rows(); ++r) {
    for (DenseIndex c = diagonal ? r : 0; c < block.cols(); ++c) {
      const double value = block(r, c);
      if (value == 0.0) continue;
      const int i = static_cast<int>(row) + static_cast<int>(r);
      const int j = static_cast<int>(column) + static_cast<int>(c);
      triplets->emplace_back(i, j, value);
      if (i != j) triplets->emplace_back(j, i, value);
    }
  }
}

/* ************************************************************************* */
void appendMultiplierTerm(const QuadraticEqualityConstraintFactor& factor,
                          double lambda, size_t offset, Triplets* triplets) {
  const QuadraticConstraint& constraint = factor.quadraticConstraint();
  const bool negated =
      constraint.sense() == QuadraticConstraint::Sense::GreaterEqual;
  const double scale = (negated ? -0.5 : 0.5) * lambda / constraint.sigma();
  // Only sym(A) contributes to trace(X' A X).
  const Matrix& A = constraint.A();
  appendSymmetricBlock(scale * (A + A.transpose()), offset, offset, triplets);
}

/* ************************************************************************* */
LeastSquaresMultipliers leastSquaresMultipliers(
    const NonlinearEqualityConstraints& constraints, const Values& values,
    VectorValues costGradient, double rankTolerance) {
  LeastSquaresMultipliers result;
  result.lambda.resize(constraints.size());
  result.residual = std::move(costGradient);

  // Unary constraints separate the problem by variable.
  std::map<Key, std::vector<size_t>> constraintsOnKey;
  for (size_t m = 0; m < constraints.size(); ++m) {
    if (constraints[m]->size() != 1) {
      throw std::invalid_argument(
          "leastSquaresMultipliers: equality constraints must be unary.");
    }
    constraintsOnKey[constraints[m]->front()].push_back(m);
  }

  for (const auto& [key, indices] : constraintsOnKey) {
    // The rows of J are the constraint gradients on this variable.
    Vector& residual = result.residual.at(key);
    Matrix J(0, residual.size());
    for (size_t m : indices) {
      std::vector<Matrix> H(1);
      constraints[m]->unwhitenedError(values, &H);
      J.conservativeResize(J.rows() + H[0].rows(), Eigen::NoChange);
      J.bottomRows(H[0].rows()) = H[0];
    }

    Eigen::CompleteOrthogonalDecomposition<Matrix> qr;
    qr.setThreshold(rankTolerance);
    qr.compute(J.transpose());
    if (qr.rank() < J.rows()) result.independent = false;
    const Vector lambda = qr.solve(-residual);
    residual += J.transpose() * lambda;

    // lambda' h = (sigma * lambda)' (h / sigma). A zero sigma is a hard
    // constraint, which whitening leaves alone.
    DenseIndex row = 0;
    for (size_t m : indices) {
      const Vector sigmas = constraints[m]->sigmas();
      const Vector scale = (sigmas.array() == 0.0).select(1.0, sigmas);
      result.lambda[m] = lambda.segment(row, scale.size()).cwiseProduct(scale);
      row += scale.size();
    }
  }
  return result;
}

/* ************************************************************************* */
bool isPositiveSemidefinite(const Eigen::SparseMatrix<double>& S,
                            double tolerance) {
  Eigen::SparseMatrix<double> shifted = S;
  for (int k = 0; k < shifted.rows(); ++k) {
    shifted.coeffRef(k, k) += tolerance;
  }
  shifted.makeCompressed();
  // Cholesky does not report NaN pivots as a failure.
  if (!shifted.coeffs().allFinite()) return false;
  const Eigen::SimplicialLLT<Eigen::SparseMatrix<double>> cholesky(shifted);
  return cholesky.info() == Eigen::Success;
}

}  // namespace internal
}  // namespace gtsam
