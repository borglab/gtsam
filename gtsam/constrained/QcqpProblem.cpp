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

namespace gtsam {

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

}  // namespace gtsam
