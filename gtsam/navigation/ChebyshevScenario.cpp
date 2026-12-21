/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

#include <gtsam/basis/Chebyshev2.h>
#include <gtsam/navigation/ChebyshevScenario.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace gtsam {

ChebyshevScenario::ChebyshevScenario(double start, double end,
                                     const Pose3Vector& poses)
    : start_(start), end_(end) {
  if (!(end > start) || !std::isfinite(end - start)) {
    throw std::invalid_argument("Expected a finite positive time interval");
  }
  const size_t nodes = poses.size();
  if (nodes < 2) {
    throw std::invalid_argument("Expected at least two poses");
  }
  origin_ = poses.front();
  positions_.resize(3, nodes);
  rotations_.resize(3, nodes);
  for (size_t j = 0; j < nodes; ++j) {
    const Pose3& sample = poses[j];
    if (!sample.matrix().allFinite()) {
      throw std::invalid_argument("Expected finite poses");
    }
    // Subtract the origin before differentiating large absolute positions.
    positions_.col(j) = sample.translation() - origin_.translation();
    rotations_.col(j) =
        Rot3::Logmap(origin_.rotation().between(sample.rotation()));
  }

  // The samples are columns, so multiply by the transposed derivative matrix.
  const Matrix derivative =
      Chebyshev2::DifferentiationMatrix(nodes, start, end).transpose();
  velocities_ = positions_ * derivative;
  accelerations_ = velocities_ * derivative;
  rotationRates_ = rotations_ * derivative;
}

Vector ChebyshevScenario::weights(double t) const {
  if (!std::isfinite(t)) {
    throw std::invalid_argument("Expected a finite scenario time");
  }
  const double x = (std::clamp(t, start_, end_) - start_) / duration();
  return Chebyshev2::CalculateWeights(positions_.cols(), 2 * x - 1).transpose();
}

Pose3 ChebyshevScenario::pose(double t) const {
  const Vector w = weights(t);
  return Pose3(origin_.rotation() * Rot3::Expmap(rotations_ * w),
               origin_.translation() + positions_ * w);
}

Vector3 ChebyshevScenario::omega_b(double t) const {
  const Vector w = weights(t);
  // The right Jacobian maps rotation-vector rates into body angular velocity.
  return Rot3::ExpmapDerivative(rotations_ * w) * (rotationRates_ * w);
}

Vector3 ChebyshevScenario::velocity_n(double t) const {
  return velocities_ * weights(t);
}

Vector3 ChebyshevScenario::acceleration_n(double t) const {
  return accelerations_ * weights(t);
}

double ChebyshevScenario::duration() const { return end_ - start_; }

}  // namespace gtsam
