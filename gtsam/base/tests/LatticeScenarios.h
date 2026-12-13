/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

#pragma once

#include <gtsam/base/Matrix.h>

#include <Eigen/QR>
#include <cmath>
#include <cstdint>
#include <random>
#include <utility>

namespace gtsam::lattice_scenarios {

/// Generate a covariance and float ambiguity estimate as in LatticeExample.
/// Three broad position modes mix with tightly constrained phase modes.
inline std::pair<Matrix, Vector> gnssLike(Eigen::Index n, uint64_t seed,
                                          double condition = 1e5) {
  std::mt19937_64 engine(seed);
  std::normal_distribution<double> normal;
  const Matrix sample =
      Matrix::NullaryExpr(n, 3, [&] { return normal(engine); });
  const Matrix modes =
      sample.householderQr().householderQ() * Matrix::Identity(n, 3);
  const Vector3 scales{condition, std::sqrt(100.0 * condition), 100.0};
  Matrix covariance = Matrix::Identity(n, n);
  covariance.noalias() +=
      modes * (scales - Vector3::Ones()).asDiagonal() * modes.transpose();
  Vector estimate =
      Vector::NullaryExpr(n, [&] { return 2.0 * normal(engine); });
  return {0.04 * covariance, std::move(estimate)};
}

}  // namespace gtsam::lattice_scenarios
