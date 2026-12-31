/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file    QcqpProblem.cpp
 * @brief   QCQP problem implementations.
 * @author  Frank Dellaert
 */

#include <gtsam/constrained/QcqpProblem.h>
#include <gtsam/constrained/internal/QcqpOptimality.h>
#include <gtsam/linear/GaussianFactorGraph.h>

#include <limits>
#include <map>

namespace gtsam {
namespace {

/* ************************************************************************* */
// Throw unless certify supports this problem and the shape of its variables.
void checkCertifiable(const QcqpProblem& problem, const Values& candidate) {
  if (!problem.iConstraints().empty()) {
    throw std::invalid_argument(
        "QcqpProblem::certify: inequality constraints are not supported.");
  }
  for (const auto& cost : problem.costs()) {
    if (!dynamic_cast<const QpCost*>(cost.get())) {
      throw std::invalid_argument(
          "QcqpProblem::certify: every cost must be a QpCost.");
    }
  }
  for (const auto& constraint : problem.eConstraints()) {
    const auto* quadratic =
        dynamic_cast<const QuadraticEqualityConstraintFactor*>(
            constraint.get());
    if (quadratic) {
      const QuadraticConstraint& descriptor = quadratic->quadraticConstraint();
      const size_t dim = candidate.at(descriptor.key()).dim();
      if (static_cast<size_t>(descriptor.A().rows()) != dim) {
        throw std::invalid_argument(
            "QcqpProblem::certify: a quadratic constraint requires a vector "
            "variable of matching dimension.");
      }
    } else if (!dynamic_cast<const LinearEqualityConstraintFactor*>(
                   constraint.get())) {
      throw std::invalid_argument(
          "QcqpProblem::certify: equality constraints must be quadratic or "
          "linear.");
    }
  }
}

/* ************************************************************************* */
// Largest absolute entry, infinite unless all are finite, so that no tolerance
// accepts NaN.
double maxAbs(const Vector& v) {
  if (!v.allFinite()) return std::numeric_limits<double>::infinity();
  return v.size() == 0 ? 0.0 : v.cwiseAbs().maxCoeff();
}

/* ************************************************************************* */
// Hessian Q + 2 sum_m (lambda_m / sigma_m) A_m of the Lagrangian, with one
// block per entry of the gradient, in the same order.
Eigen::SparseMatrix<double> lagrangianHessian(
    const QcqpProblem& problem, const std::vector<Vector>& multipliers,
    const VectorValues& gradient) {
  std::map<Key, size_t> offsets;
  size_t dim = 0;
  for (const auto& [key, block] : gradient) {
    offsets.emplace(key, dim);
    dim += block.size();
  }

  internal::Triplets triplets;
  for (const auto& factor : problem.costs()) {
    const auto& hessian = static_cast<const QpCost&>(*factor).hessianFactor();
    const KeyVector& keys = hessian.keys();
    for (size_t i = 0; i < keys.size(); ++i) {
      for (size_t j = i; j < keys.size(); ++j) {
        internal::appendSymmetricBlock(hessian.info().blockView(i, j),
                                       offsets.at(keys[i]), offsets.at(keys[j]),
                                       &triplets);
      }
    }
  }
  for (size_t m = 0; m < multipliers.size(); ++m) {
    const auto* quadratic =
        dynamic_cast<const QuadraticEqualityConstraintFactor*>(
            problem.eConstraints()[m].get());
    if (!quadratic) continue;  // Linear equalities have no curvature.
    internal::appendMultiplierTerm(
        *quadratic, 2.0 * multipliers[m](0),
        offsets.at(quadratic->quadraticConstraint().key()), &triplets);
  }

  const int size = static_cast<int>(dim);
  Eigen::SparseMatrix<double> H(size, size);
  H.setFromTriplets(triplets.begin(), triplets.end());
  return H;
}

}  // namespace

/* ************************************************************************* */
QcqpProblem::QcqpProblem(const NonlinearFactorGraph& graph,
                         size_t columnDimension,
                         bool useRedundantConstraints) {
  if (columnDimension == 0) {
    throw std::invalid_argument(
        "QcqpProblem: columnDimension must be positive.");
  }

  // D=1 uses a distinct vector representation. Redundant constraints
  // have their own provider contract with no guarantee across ranks.
  if (columnDimension > 1 && !useRedundantConstraints) {
    minimumRank_ = columnDimension;
  }
  QcqpVariableConstraints variableConstraints;
  QcqpVariableConstraints redundantConstraints;
  for (const auto& factor : graph) {
    if (!factor) continue;

    factor->qcqpFactors(costs_, eqConstraints_, variableConstraints,
                        columnDimension);
    if (isRankIndependent()) {
      const auto* provider =
          dynamic_cast<const RankIndependentQcqpProvider*>(factor.get());
      if (!provider || !provider->isRankIndependent()) minimumRank_ = 0;
    }
    if (useRedundantConstraints) {
      const auto* provider =
          dynamic_cast<const RedundantQcqpProvider*>(factor.get());
      if (provider) {
        provider->appendRedundantConstraints(columnDimension,
                                              redundantConstraints);
      }
    }
  }
  eqConstraints_.add(variableConstraints.constraints());
  eqConstraints_.add(redundantConstraints.constraints());
}

/* ************************************************************************* */
QcqpProblem::shared_ptr QcqpProblem::withColumnDimension(
    size_t columnDim) const {
  if (!isRankIndependent() || columnDim < minimumRank_) {
    throw std::invalid_argument(
        "QcqpProblem: cannot reuse this lowering at the requested rank.");
  }
  auto result = std::make_shared<QcqpProblem>();
  result->minimumRank_ = minimumRank_;
  result->costs_.reserve(costs_.size());
  for (const auto& factor : costs_) {
    const auto* cost = dynamic_cast<const QpCost*>(factor.get());
    if (!cost) {
      throw std::invalid_argument("QcqpProblem: expected a row-space QpCost.");
    }
    result->costs_.push_back(cost->withColumnDimension(columnDim));
  }
  result->eqConstraints_ = eqConstraints_;
  result->ineqConstraints_ = ineqConstraints_;
  return result;
}

/* ************************************************************************* */
void QcqpProblem::addConstraint(const LinearConstraint& constraint) {
  minimumRank_ = 0;
  if (constraint.isEquality()) {
    eqConstraints_.push_back(constraint.createEqualityFactor());
  } else {
    ineqConstraints_.push_back(constraint.createInequalityFactor());
  }
}

/* ************************************************************************* */
void QcqpProblem::addConstraint(const QuadraticConstraint& constraint) {
  minimumRank_ = 0;
  if (constraint.isEquality()) {
    eqConstraints_.push_back(constraint.createEqualityFactor());
  } else {
    ineqConstraints_.push_back(constraint.createInequalityFactor());
  }
}

/* ************************************************************************* */
QcqpCertificate QcqpProblem::certify(
    const Values& candidate,
    const QcqpCertificateTolerances& tolerances) const {
  checkCertifiable(*this, candidate);
  QcqpCertificate result;
  result.primalResidual =
      maxAbs(eqConstraints_.violationVector(candidate, false));

  // Cost gradient Q x - g, including variables that only constraints involve.
  VectorValues gradient = costs_.linearize(candidate)->gradientAtZero();
  for (Key key : eqConstraints_.keys()) {
    gradient.tryInsert(key, Vector::Zero(candidate.at(key).dim()));
  }
  auto solution = internal::leastSquaresMultipliers(
      eqConstraints_, candidate, std::move(gradient), tolerances.rank);
  result.multipliers = std::move(solution.lambda);
  result.stationarityResidual = maxAbs(solution.residual.vector());

  result.positiveSemidefinite = internal::isPositiveSemidefinite(
      lagrangianHessian(*this, result.multipliers, solution.residual),
      tolerances.dualFeasibility);

  using Status = QcqpCertificate::Status;
  if (!(result.primalResidual <= tolerances.primalFeasibility)) {
    result.status = Status::Infeasible;
  } else if (!solution.independent) {
    result.status = Status::RankDeficient;
  } else if (!(result.stationarityResidual <= tolerances.stationarity)) {
    result.status = Status::NotStationary;
  } else if (!result.positiveSemidefinite) {
    result.status = Status::NotPositiveSemidefinite;
  } else {
    result.status = Status::Certified;
  }
  return result;
}

}  // namespace gtsam
