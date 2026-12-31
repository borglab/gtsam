/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   NhcFactor.cpp
 *  @author inuex35
 *  @brief  Implementation of the non-holonomic constraint (NHC) factors
 *  @date   July 4, 2026
 **/

#include <gtsam/navigation/NhcFactor.h>
#include <gtsam/navigation/VelocityAtFrame.h>

#include <iostream>

namespace gtsam {

namespace {
Vector2 lateralVerticalVelocity(const Pose3& pose, const Vector3& velocity,
                                const Vector3& angularVelocity,
                                const Pose3& frame, OptionalMatrixType H_pose,
                                OptionalMatrixType H_velocity,
                                OptionalMatrixType H_frame = nullptr) {
  Matrix36 D_pose, D_vehicle;
  Matrix3 D_velocity;
  const Vector3 vehicleVelocity = VelocityAtFrame(
      pose, velocity, angularVelocity, frame, H_pose ? &D_pose : nullptr,
      H_velocity ? &D_velocity : nullptr, H_frame ? &D_vehicle : nullptr);
  if (H_pose) *H_pose = D_pose.bottomRows<2>();
  if (H_velocity) *H_velocity = D_velocity.bottomRows<2>();
  if (H_frame) *H_frame = D_vehicle.bottomRows<2>();
  return vehicleVelocity.tail<2>();
}
}  // namespace

NhcFactor::NhcFactor(Key poseKey, Key velocityKey,
                     const Vector3& angularVelocity,
                     const Pose3& body_P_vehicle, const SharedNoiseModel& model)
    : Base(model, KeyVector{poseKey, velocityKey}),
      angularVelocity_(angularVelocity),
      body_P_vehicle_(body_P_vehicle) {
  if (poseKey == velocityKey)
    throw std::invalid_argument("Duplicate factor input");
}

/* ************************************************************************* */
NhcFactor::NhcFactor(Key poseKey, Key velocityKey,
                     const Vector3& angularVelocity, Key vehicleFrameKey,
                     const SharedNoiseModel& model)
    : Base(model, KeyVector{poseKey, velocityKey, vehicleFrameKey}),
      angularVelocity_(angularVelocity) {
  if (poseKey == velocityKey || poseKey == vehicleFrameKey ||
      velocityKey == vehicleFrameKey)
    throw std::invalid_argument("Duplicate factor input");
}

/* ************************************************************************* */
NhcFactor::NhcFactor(Key poseKey, Key velocityKey,
                     const Vector3& angularVelocity, const Vector3& leverArm,
                     const SharedNoiseModel& model, const Rot3& mountRotation)
    : NhcFactor(poseKey, velocityKey, angularVelocity,
                Pose3(mountRotation, leverArm), model) {}

const Pose3& NhcFactor::body_P_vehicle() const {
  if (size() != 2) {
    throw std::logic_error("Vehicle constraint frame is estimated");
  }
  return body_P_vehicle_;
}

Vector NhcFactor::unwhitenedError(const Values& values,
                                  OptionalMatrixVecType H) const {
  if (!active(values)) return Vector::Zero(dim());
  if (H && H->size() != size()) {
    throw std::invalid_argument(
        "NhcFactor: Jacobian vector size must match keys");
  }
  constexpr size_t kPose = 0, kVelocity = 1;
  const Pose3 pose = values.at<Pose3>(keys_[kPose]);
  const Vector3 velocity = values.at<Vector3>(keys_[kVelocity]);
  auto* H_pose = H ? &(*H)[kPose] : nullptr;
  auto* H_velocity = H ? &(*H)[kVelocity] : nullptr;
  if (size() == 2) return evaluateError(pose, velocity, H_pose, H_velocity);
  const Pose3 frame = values.at<Pose3>(keys_[2]);
  return evaluateError(pose, velocity, frame, H_pose, H_velocity,
                       H ? &(*H)[2] : nullptr);
}

void NhcFactor::print(const std::string& s,
                      const KeyFormatter& keyFormatter) const {
  Base::print(s + " NhcFactor", keyFormatter);
  std::cout << "  angularVelocity: " << angularVelocity_.transpose() << "\n";
  if (size() == 2) {
    body_P_vehicle_.print("  body_P_vehicle: ");
  }
}

bool NhcFactor::equals(const NonlinearFactor& expected, double tol) const {
  const This* other = dynamic_cast<const This*>(&expected);
  return other != nullptr && Base::equals(*other, tol) &&
         body_P_vehicle_.equals(other->body_P_vehicle_, tol) &&
         traits<Vector3>::Equals(angularVelocity_, other->angularVelocity_,
                                 tol);
}

Vector NhcFactor::evaluateError(const Pose3& pose, const Vector3& velocity,
                                OptionalMatrixType H_pose,
                                OptionalMatrixType H_velocity) const {
  if (size() != 2) {
    throw std::logic_error(
        "Use the keyed vehicle frame to evaluate this factor");
  }
  return lateralVerticalVelocity(pose, velocity, angularVelocity_,
                                 body_P_vehicle_, H_pose, H_velocity);
}

/* ************************************************************************* */
Vector NhcFactor::evaluateError(const Pose3& pose, const Vector3& velocity,
                                const Pose3& body_P_vehicle,
                                OptionalMatrixType H_pose,
                                OptionalMatrixType H_velocity,
                                OptionalMatrixType H_frame) const {
  if (size() != 3) {
    throw std::logic_error("Vehicle constraint frame is fixed");
  }
  return lateralVerticalVelocity(pose, velocity, angularVelocity_,
                                 body_P_vehicle, H_pose, H_velocity, H_frame);
}

}  // namespace gtsam
