/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

// NonlinearHessianFactor.cpp
// Direct least-squares linearization by GTSAM contributors.

#include <gtsam/nonlinear/NonlinearHessianFactor.h>

#include <gtsam/linear/HessianFactor.h>
#include <gtsam/nonlinear/Values.h>

#include <cmath>
#include <stdexcept>
#include <utility>
#include <vector>

namespace gtsam {

NonlinearHessianFactor::NonlinearHessianFactor(const KeyVector& keys,
                                               double informationScale)
    : NonlinearFactor(keys) {
  setInformationScale(informationScale);
}

void NonlinearHessianFactor::setInformationScale(double informationScale) {
  if (!std::isfinite(informationScale) || informationScale <= 0.0) {
    throw std::invalid_argument("Information scale must be finite and positive");
  }
  informationScale_ = informationScale;
}

bool NonlinearHessianFactor::equals(const NonlinearFactor& other,
                                    double tol) const {
  const auto* factor = dynamic_cast<const NonlinearHessianFactor*>(&other);
  return factor && NonlinearFactor::equals(other, tol) &&
         std::abs(informationScale_ - factor->informationScale_) <= tol;
}

double NonlinearHessianFactor::error(const Values& values) const {
  if (!active(values)) return 0.0;
  return 0.5 * informationScale_ * evaluateHessian(values, nullptr);
}

std::shared_ptr<GaussianFactor> NonlinearHessianFactor::linearize(
    const Values& values) const {
  if (!active(values)) return nullptr;

  std::vector<size_t> dimensions;
  dimensions.reserve(size());
  for (Key key : keys()) dimensions.push_back(values.at(key).dim());

  SymmetricBlockMatrix system(dimensions, true);
  system.setZero();
  const double squaredError = evaluateHessian(values, &system);
  auto factor = std::make_shared<HessianFactor>(keys(), std::move(system));
  factor->constantTerm() = squaredError;
  if (!empty()) factor->linearTerm() *= -1.0;
  if (informationScale_ != 1.0) {
    factor->info().selfadjointView().nestedExpression()
        .triangularView<Eigen::Upper>() *= informationScale_;
  }
  return factor;
}

}  // namespace gtsam
