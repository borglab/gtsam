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

#include <algorithm>
#include <cmath>
#include <iostream>

namespace gtsam {

namespace {
/**
 * Lateral and vertical velocity in the vehicle constraint frame,
 *   v_vehicle = bRv^T * (wRb^T * v_world + omega x leverArm),
 * returning the last two components of v_vehicle, with analytic Jacobians.
 * The pose and constraint-frame orientation Jacobians use right perturbations;
 * the pose translation block is zero.
 */
Vector2 lateralVerticalVelocity(const Pose3& pose, const Vector3& velocity,
                                const Rot3& mountRotation,
                                const Vector3& angularVelocity,
                                const Vector3& leverArm,
                                OptionalMatrixType H_pose,
                                OptionalMatrixType H_velocity,
                                const Vector2* angles = nullptr,
                                OptionalMatrixType H_angles = nullptr,
                                OptionalMatrixType H_arm = nullptr) {
  const Rot3 bRv = angles ? NhcFactor::MountRotation(*angles, mountRotation)
                          : mountRotation;
  const Pose3 body_P_vehicle(bRv, leverArm);
  Matrix36 D_pose, D_vehicle;
  Matrix3 D_velocity;
  const Vector3 vehicleVelocity = VelocityAtFrame(
      pose, velocity, angularVelocity, body_P_vehicle, H_pose ? &D_pose : nullptr,
      H_velocity ? &D_velocity : nullptr,
      (H_angles || H_arm) ? &D_vehicle : nullptr);
  if (H_pose) *H_pose = D_pose.bottomRows<2>();
  if (H_velocity) *H_velocity = D_velocity.bottomRows<2>();
  if (H_arm) {
    // Pose3 perturbs translation in vehicle axes, but the arm is in body axes.
    *H_arm = D_vehicle.bottomRightCorner<2, 3>() * bRv.transpose();
  }
  if (H_angles) {
    // Right-perturbation Jacobian of mountRotation * Rz(yaw) * Ry(pitch)
    // w.r.t. [pitch, yaw]: [e_y, Ry(pitch)^T * e_z].
    const double pitch = angles->x();
    Matrix32 J_mount;
    J_mount << 0.0, -std::sin(pitch),
               1.0,  0.0,
               0.0,  std::cos(pitch);
    *H_angles = D_vehicle.bottomLeftCorner<2, 3>() * J_mount;
  }
  return vehicleVelocity.tail<2>();
}
}  // namespace

/* ************************************************************************* */
NhcFactor::NhcFactor(Key poseKey, Key velocityKey,
                     const Vector3& angularVelocity, const Vector3& leverArm,
                     const SharedNoiseModel& model, const Rot3& mountRotation)
    : Base(model, KeyVector{poseKey, velocityKey}),
      angularVelocity_(angularVelocity),
      leverArm_(leverArm),
      mountRotation_(mountRotation) {}

NhcFactor::NhcFactor(Key poseKey, Key velocityKey,
                     const Vector3& angularVelocity, Key leverArmKey,
                     const Rot3& rotation, const SharedNoiseModel& model)
    : NhcFactor(poseKey, velocityKey, angularVelocity, Vector3::Zero(), model,
                rotation) {
  appendCalibrationKey(leverArmKey);
  estimateArm_ = true;
}

void NhcFactor::appendCalibrationKey(Key key) {
  if (std::find(keys_.begin(), keys_.end(), key) != keys_.end()) {
    throw std::invalid_argument("Duplicate factor input");
  }
  keys_.push_back(key);
}

Vector NhcFactor::unwhitenedError(const Values& values,
                                  OptionalMatrixVecType H) const {
  if (!active(values)) return Vector::Zero(dim());
  if (H && H->size() != size()) {
    throw std::invalid_argument("NhcFactor: Jacobian vector size must match keys");
  }
  constexpr size_t kPose = 0, kVelocity = 1;
  const Pose3 pose = values.at<Pose3>(keys_[kPose]);
  const Vector3 velocity = values.at<Vector3>(keys_[kVelocity]);
  auto* H_pose = H ? &(*H)[kPose] : nullptr;
  auto* H_velocity = H ? &(*H)[kVelocity] : nullptr;
  if (size() == 2) return evaluateError(pose, velocity, H_pose, H_velocity);
  size_t i = 2;
  Vector3 arm = leverArm_;
  Vector2 angles;
  OptionalMatrixType H_arm = nullptr, H_angles = nullptr;
  if (estimateArm_) {
    arm = values.at<Vector3>(keys_[i]);
    if (H) H_arm = &(*H)[i];
    ++i;
  }
  if (estimateAngles_) {
    angles = values.at<Vector2>(keys_[i]);
    if (H) H_angles = &(*H)[i];
  }
  return lateralVerticalVelocity(
      pose, velocity, mountRotation_, angularVelocity_, arm, H_pose, H_velocity,
      estimateAngles_ ? &angles : nullptr, H_angles, H_arm);
}

void NhcFactor::print(const std::string& s,
                      const KeyFormatter& keyFormatter) const {
  if (size() > 2) {
    Base::print(s + " NhcFactor", keyFormatter);
    return;
  }
  std::cout << (s.empty() ? "" : s + " ") << "NhcFactor("
            << keyFormatter(key<1>()) << "," << keyFormatter(key<2>()) << ")\n";
  std::cout << "  angularVelocity: " << angularVelocity_.transpose() << "\n";
  std::cout << "  leverArm:        " << leverArm_.transpose() << "\n";
  mountRotation_.print("  mountRotation: ");
  if (noiseModel_) noiseModel_->print("  noise model: ");
}

bool NhcFactor::equals(const NonlinearFactor& expected, double tol) const {
  const This* other = dynamic_cast<const This*>(&expected);
  return other != nullptr && estimateArm_ == other->estimateArm_ &&
         estimateAngles_ == other->estimateAngles_ &&
         Base::equals(*other, tol) &&
         traits<Vector3>::Equals(angularVelocity_, other->angularVelocity_,
                                 tol) &&
         traits<Vector3>::Equals(leverArm_, other->leverArm_, tol) &&
         mountRotation_.equals(other->mountRotation_, tol);
}

Vector NhcFactor::evaluateError(const Pose3& pose, const Vector3& velocity,
                                OptionalMatrixType H_pose,
                                OptionalMatrixType H_velocity) const {
  if (size() != 2) {
    throw std::logic_error("Use unwhitenedError(Values) for keyed mounting");
  }
  return lateralVerticalVelocity(pose, velocity, mountRotation_,
                                 angularVelocity_, leverArm_, H_pose,
                                 H_velocity);
}

}  // namespace gtsam
