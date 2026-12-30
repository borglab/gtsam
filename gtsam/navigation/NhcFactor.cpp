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
#include <iostream>

namespace gtsam {

namespace {
Vector2 lateralVerticalVelocity(const Pose3& pose, const Vector3& velocity,
                                const Vector3& angularVelocity,
                                const Pose3& frame, OptionalMatrixType H_pose,
                                OptionalMatrixType H_velocity,
                                OptionalJacobian<2, 6> H_frame = {}) {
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
                     const Pose3Calibration& calibration,
                     const SharedNoiseModel& model)
    : NhcFactor(poseKey, velocityKey, calibration.keys(), angularVelocity,
                calibration, model) {}

NhcFactor::NhcFactor(Key poseKey, Key velocityKey,
                     const KeyVector& calibrationKeys,
                     const Vector3& angularVelocity,
                     const Pose3Calibration& calibration,
                     const SharedNoiseModel& model)
    : Base(model, KeyVector{poseKey, velocityKey}),
      angularVelocity_(angularVelocity),
      calibration_(calibration) {
  if (calibrationKeys.size() != calibration.widths().size() ||
      (!calibration.keys().empty() && calibrationKeys != calibration.keys()))
    throw std::invalid_argument("Calibration keys do not match configuration");
  for (Key key : calibrationKeys) {
    if (std::find(keys_.begin(), keys_.end(), key) != keys_.end())
      throw std::invalid_argument("Duplicate factor input");
    keys_.push_back(key);
  }
}

/* ************************************************************************* */
NhcFactor::NhcFactor(Key poseKey, Key velocityKey,
                     const Vector3& angularVelocity, const Vector3& leverArm,
                     const SharedNoiseModel& model, const Rot3& mountRotation)
    : NhcFactor(poseKey, velocityKey, angularVelocity,
                Pose3(mountRotation, leverArm), model) {}

const Vector3& NhcFactor::leverArm() const {
  for (const auto axis : calibration_.axes()) {
    if (axis >= Pose3Calibration::Tx)
      throw std::logic_error("Translation is estimated");
  }
  return calibration_.reference().translation();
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
  Pose3Calibration::Jacobian D_calibration;
  const Pose3 frame =
      calibration_.resolve(values, keys_, 2, H ? &D_calibration : nullptr);
  Matrix26 D_frame;
  const Vector2 error = lateralVerticalVelocity(
      pose, velocity, angularVelocity_, frame, H_pose, H_velocity,
      H ? &D_frame : nullptr);
  if (H) {
    size_t column = 0, slot = 2;
    for (size_t width : calibration_.widths()) {
      (*H)[slot].noalias() = D_frame * D_calibration.middleCols(column, width);
      column += width;
      ++slot;
    }
  }
  return error;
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
  std::cout << "  leverArm:        " << leverArm().transpose() << "\n";
  mountRotation().print("  mountRotation: ");
  if (noiseModel_) noiseModel_->print("  noise model: ");
}

bool NhcFactor::equals(const NonlinearFactor& expected, double tol) const {
  const This* other = dynamic_cast<const This*>(&expected);
  return other != nullptr && Base::equals(*other, tol) &&
         calibration_.equals(other->calibration_, tol) &&
         traits<Vector3>::Equals(angularVelocity_, other->angularVelocity_, tol);
}

Vector NhcFactor::evaluateError(const Pose3& pose, const Vector3& velocity,
                                OptionalMatrixType H_pose,
                                OptionalMatrixType H_velocity) const {
  if (size() != 2) {
    throw std::logic_error("Use unwhitenedError(Values) for keyed mounting");
  }
  return lateralVerticalVelocity(pose, velocity, angularVelocity_,
                                 Pose3(mountRotation(), leverArm()), H_pose,
                                 H_velocity);
}

}  // namespace gtsam
