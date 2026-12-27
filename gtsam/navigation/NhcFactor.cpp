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

#include <gtsam/navigation/BodyVelocityFactor.h>
#include <gtsam/navigation/NhcFactor.h>

#include <cmath>
#include <iostream>

namespace gtsam {

namespace {
/**
 * Lateral and vertical velocity of the vehicle reference point,
 *   v_vehicle = bRv^T * (wRb^T * v_world + omega x leverArm),
 * returning the last two components of v_vehicle, with analytic Jacobians.
 * The pose and mounting Jacobians are for right perturbations of the
 * rotations; the pose translation block is zero.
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
  const Rot3 bRv = angles ? NhcFactorCalib::MountRotation(*angles, mountRotation)
                          : mountRotation;
  Matrix36 D_pose, D_mount;
  Matrix3 D_velocity;
  const Vector3 vehicleVelocity = BodyVelocityFactor::SensorVelocity(
      pose, velocity, angularVelocity, Pose3(bRv, leverArm),
      H_pose ? &D_pose : nullptr, H_velocity ? &D_velocity : nullptr,
      (H_angles || H_arm) ? &D_mount : nullptr);
  if (H_pose) *H_pose = D_pose.bottomRows<2>();
  if (H_velocity) *H_velocity = D_velocity.bottomRows<2>();
  if (H_arm) {
    // Pose3 perturbs translation in vehicle axes, but the arm is in body axes.
    *H_arm = D_mount.bottomRightCorner<2, 3>() * bRv.transpose();
  }
  if (H_angles) {
    // Right-perturbation Jacobian of mountRotation * Rz(yaw) * Ry(pitch)
    // w.r.t. [pitch, yaw]: [e_y, Ry(pitch)^T * e_z].
    const double pitch = angles->x();
    Matrix32 J_mount;
    J_mount << 0.0, -std::sin(pitch),
               1.0,  0.0,
               0.0,  std::cos(pitch);
    *H_angles = D_mount.bottomLeftCorner<2, 3>() * J_mount;
  }
  return vehicleVelocity.tail<2>();
}
}  // namespace

/* ************************************************************************* */
NhcFactor::NhcFactor(Key poseKey, Key velocityKey,
                     const Vector3& angularVelocity, const Vector3& leverArm,
                     const SharedNoiseModel& model, const Rot3& mountRotation)
    : Base(model, poseKey, velocityKey),
      angularVelocity_(angularVelocity),
      leverArm_(leverArm),
      mountRotation_(mountRotation) {}

NhcFactor::NhcFactor(Key poseKey, Key velocityKey,
                     const Vector3& angularVelocity, Key leverArmKey,
                     const Rot3& rotation, const SharedNoiseModel& model)
    : NhcFactor(poseKey, velocityKey, angularVelocity, Vector3::Zero(), model,
                rotation) {
  variableArm_ = true;
  keys_.push_back(leverArmKey);
}

NhcFactor::NhcFactor(Key poseKey, Key velocityKey,
                     const Vector3& angularVelocity, const Vector3& leverArm,
                     Key pitchYawKey, const Rot3& reference,
                     const SharedNoiseModel& model)
    : NhcFactor(poseKey, velocityKey, angularVelocity, leverArm, model,
                reference) {
  keys_.push_back(pitchYawKey);
}

NhcFactor::NhcFactor(Key poseKey, Key velocityKey,
                     const Vector3& angularVelocity, Key leverArmKey,
                     Key pitchYawKey, const Rot3& reference,
                     const SharedNoiseModel& model)
    : NhcFactor(poseKey, velocityKey, angularVelocity, leverArmKey, reference,
                model) {
  keys_.push_back(pitchYawKey);
}

Vector NhcFactor::unwhitenedError(const Values& values,
                                  OptionalMatrixVecType H) const {
  if (size() == 2) return Base::unwhitenedError(values, H);
  const Vector3& arm = variableArm_ ? values.at<Vector3>(keys_[2]) : leverArm_;
  const size_t mountIndex = variableArm_ ? 3 : 2;
  const bool estimateMount = size() > mountIndex;
  Vector2 angles;
  if (estimateMount) angles = values.at<Vector2>(keys_[mountIndex]);
  return lateralVerticalVelocity(
      values.at<Pose3>(keys_[0]), values.at<Vector3>(keys_[1]), mountRotation_,
      angularVelocity_, arm, H ? &(*H)[0] : nullptr, H ? &(*H)[1] : nullptr,
      estimateMount ? &angles : nullptr,
      H && estimateMount ? &(*H)[mountIndex] : nullptr,
      H && variableArm_ ? &(*H)[2] : nullptr);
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
  return other != nullptr && variableArm_ == other->variableArm_ &&
         Base::equals(*other, tol) &&
         traits<Vector3>::Equals(angularVelocity_, other->angularVelocity_,
                                 tol) &&
         traits<Vector3>::Equals(leverArm_, other->leverArm_, tol) &&
         mountRotation_.equals(other->mountRotation_, tol);
}

Vector NhcFactor::evaluateError(const Pose3& pose, const Vector3& velocity,
                                OptionalMatrixType H_pose,
                                OptionalMatrixType H_velocity) const {
  if (size() != 2)
    throw std::logic_error("Use unwhitenedError(Values) for keyed mounting");
  return lateralVerticalVelocity(pose, velocity, mountRotation_,
                                 angularVelocity_, leverArm_, H_pose,
                                 H_velocity);
}

/* ************************************************************************* */
NhcFactorCalib::NhcFactorCalib(Key poseKey, Key velocityKey,
                               Key mountPitchYawCorrectionKey,
                               const Vector3& angularVelocity,
                               const Vector3& leverArm,
                               const SharedNoiseModel& model,
                               const Rot3& mountRotation)
    : Base(model, poseKey, velocityKey, mountPitchYawCorrectionKey),
      angularVelocity_(angularVelocity),
      leverArm_(leverArm),
      mountRotation_(mountRotation) {}

void NhcFactorCalib::print(const std::string& s,
                           const KeyFormatter& keyFormatter) const {
  std::cout << (s.empty() ? "" : s + " ") << "NhcFactorCalib("
            << keyFormatter(key<1>()) << "," << keyFormatter(key<2>()) << ","
            << keyFormatter(key<3>()) << ")\n";
  std::cout << "  angularVelocity: " << angularVelocity_.transpose() << "\n";
  std::cout << "  leverArm:        " << leverArm_.transpose() << "\n";
  mountRotation_.print("  mountRotation: ");
  if (noiseModel_) noiseModel_->print("  noise model: ");
}

bool NhcFactorCalib::equals(const NonlinearFactor& expected, double tol) const {
  const This* other = dynamic_cast<const This*>(&expected);
  return other != nullptr && Base::equals(*other, tol) &&
         traits<Vector3>::Equals(angularVelocity_, other->angularVelocity_,
                                 tol) &&
         traits<Vector3>::Equals(leverArm_, other->leverArm_, tol) &&
         mountRotation_.equals(other->mountRotation_, tol);
}

Vector NhcFactorCalib::evaluateError(
    const Pose3& pose, const Vector3& velocity,
    const Vector2& mountPitchYawCorrection, OptionalMatrixType H_pose,
    OptionalMatrixType H_velocity,
    OptionalMatrixType H_mountPitchYawCorrection) const {
  return lateralVerticalVelocity(pose, velocity, mountRotation_, angularVelocity_,
                                 leverArm_, H_pose, H_velocity,
                                 &mountPitchYawCorrection,
                                 H_mountPitchYawCorrection);
}

}  // namespace gtsam
