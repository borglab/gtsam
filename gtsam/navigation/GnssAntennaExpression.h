/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

#pragma once

#include <gtsam/navigation/CarrierPhaseFactor.h>
#include <gtsam/navigation/DopplerFactor.h>
#include <gtsam/navigation/PseudorangeFactor.h>
#include <gtsam/nonlinear/ExpressionInputFactor.h>
#include <gtsam/slam/expressions.h>

namespace gtsam::gnss {

/// Build a range or phase batch with a fixed body-frame offset (m).
template <class ArmBatch, class... Args>
ArmBatch positionBatch(Key pose, const Point3& arm, Args&&... args) {
  return ArmBatch(pose, LeverArm(arm), std::forward<Args>(args)...);
}

/// Estimate a body-frame offset (m) from an ECEF body pose.
template <class ArmBatch, class... Args>
auto positionBatch(Key pose, Key arm, Args&&... args) {
  using Batch = typename ArmBatch::AntennaBatch;
  return ExpressionInputFactor(Batch(pose, std::forward<Args>(args)...), pose,
                               transformFrom(Pose3_(pose), Point3_(arm)));
}

/// Build a Doppler batch with a fixed body-frame offset (m) and body rate
/// (rad/s).
template <class... Args>
auto dopplerBatch(Key pose, Key velocity, const Point3& arm,
                  const Vector3& omega, Args&&... args) {
  return SingleDifferenceDopplerFactorArm(pose, velocity, LeverArm(arm, omega),
                                          std::forward<Args>(args)...);
}

/// Estimate a body-frame offset (m) from ECEF states and body rate (rad/s).
template <class... Args>
auto dopplerBatch(Key pose, Key velocity, Key arm, const Vector3& omega,
                  Args&&... args) {
  auto antenna =
      Vector3_(velocity) +
      rotate(rotation(Pose3_(pose)), cross(Point3_(omega), Point3_(arm)));
  return ExpressionInputFactor(
      SingleDifferenceDopplerFactor(velocity, std::forward<Args>(args)...),
      velocity, antenna);
}

}  // namespace gtsam::gnss
