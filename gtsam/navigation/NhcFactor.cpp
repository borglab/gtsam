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
#include <gtsam/nonlinear/ExpressionFactor.h>
#include <gtsam/slam/expressions.h>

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
                                OptionalMatrixType H_mountRotation) {
  const Matrix3 bRw = pose.rotation().matrix().transpose();
  const Vector3 bodyVelocity = bRw * velocity;
  const Vector3 pointVelocity = bodyVelocity + angularVelocity.cross(leverArm);

  Matrix3 H_unrotate;
  const Vector3 vehicleVelocity =
      mountRotation.unrotate(pointVelocity, H_unrotate);
  const Matrix3 vRb = mountRotation.matrix().transpose();

  if (H_pose) {
    Matrix26 H;
    H << (vRb * skewSymmetric(bodyVelocity)).bottomRows<2>(), Matrix23::Zero();
    *H_pose = H;
  }
  if (H_velocity) *H_velocity = Matrix23((vRb * bRw).bottomRows<2>());
  if (H_mountRotation) *H_mountRotation = Matrix23(H_unrotate.bottomRows<2>());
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
  expression_ = makeExpression();
}

NhcFactor::NhcFactor(Key poseKey, Key velocityKey,
                     const Vector3& angularVelocity, const Vector3& leverArm,
                     Key pitchYawKey, const Rot3& reference,
                     const SharedNoiseModel& model)
    : NhcFactor(poseKey, velocityKey, angularVelocity, leverArm, model,
                reference) {
  keys_.push_back(pitchYawKey);
  expression_ = makeExpression();
}

NhcFactor::NhcFactor(Key poseKey, Key velocityKey,
                     const Vector3& angularVelocity, Key leverArmKey,
                     Key pitchYawKey, const Rot3& reference,
                     const SharedNoiseModel& model)
    : NhcFactor(poseKey, velocityKey, angularVelocity, Vector3::Zero(), model,
                reference) {
  variableArm_ = true;
  keys_.push_back(leverArmKey);
  keys_.push_back(pitchYawKey);
  expression_ = makeExpression();
}

namespace {
// Preserve constructor order for the Jacobian blocks, even after rekeying.
class NhcExpression final : public ExpressionFactor<Vector2> {
 public:
  NhcExpression(const KeyVector& keys, const SharedNoiseModel& noise,
                const Expression<Vector2>& prediction)
      : ExpressionFactor<Vector2>(noise, Vector2::Zero()) {
    keys_ = keys;
    initialize(prediction);
  }
};

Rot3 pitchYaw(const Vector2& angles, OptionalJacobian<3, 2> H) {
  if (!H) return Rot3::Ypr(angles.y(), angles.x(), 0.);
  Vector3 yaw, pitch;
  const Rot3 rotation = Rot3::Ypr(angles.y(), angles.x(), 0., yaw, pitch);
  *H << pitch, yaw;
  return rotation;
}
}  // namespace

std::shared_ptr<const NoiseModelFactor> NhcFactor::makeExpression() const {
  const Vector3_ arm = variableArm_ ? Vector3_(keys_[2]) : Vector3_(leverArm_);
  Rot3_ mount(mountRotation_);
  if (size() > 2u + variableArm_) {
    mount = compose(mount, Rot3_(pitchYaw, Expression<Vector2>(keys_.back())));
  }
  const auto body = unrotate(rotation(Pose3_(keys_[0])), Vector3_(keys_[1]));
  const auto speed =
      unrotate(mount, body + cross(Vector3_(angularVelocity_), arm));
  return std::make_shared<NhcExpression>(keys_, noiseModel_,
                                         segment<1, 2>(speed));
}

Vector NhcFactor::unwhitenedError(const Values& values,
                                  OptionalMatrixVecType H) const {
  if (!expression_) return Base::unwhitenedError(values, H);
  if (expression_->keys() != keys_)
    return makeExpression()->unwhitenedError(values, H);
  return expression_->unwhitenedError(values, H);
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
                                 H_velocity, nullptr);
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
  const Rot3 bRv = MountRotation(mountPitchYawCorrection, mountRotation_);
  Matrix H_mount;
  const Vector2 error = lateralVerticalVelocity(
      pose, velocity, bRv, angularVelocity_, leverArm_, H_pose, H_velocity,
      H_mountPitchYawCorrection ? &H_mount : nullptr);
  if (H_mountPitchYawCorrection) {
    // Right-perturbation Jacobian of mountRotation * Rz(yaw) * Ry(pitch)
    // w.r.t. [pitch, yaw]: [e_y, Ry(pitch)^T * e_z].
    const double pitch = mountPitchYawCorrection[0];
    Matrix32 J_mount;
    J_mount << 0.0, -std::sin(pitch),
               1.0,  0.0,
               0.0,  std::cos(pitch);
    *H_mountPitchYawCorrection = H_mount * J_mount;
  }
  return error;
}

}  // namespace gtsam
