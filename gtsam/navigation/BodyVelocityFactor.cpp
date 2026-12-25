/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/*
 *  BodyVelocityFactor.cpp
 *  Implementation of the factors for the velocity of a body-fixed sensor
 *  Author: DLuminary, December 2026
 */

#include <gtsam/navigation/BodyVelocityFactor.h>

#include <iostream>

namespace gtsam {

/* ************************************************************************* */
BodyVelocityFactor::BodyVelocityFactor(Key poseKey, Key velocityKey,
                                       const Vector3& measured,
                                       const SharedNoiseModel& model)
    : BodyVelocityFactor(poseKey, velocityKey, measured, model, Vector3::Zero(),
                         Pose3()) {}

BodyVelocityFactor::BodyVelocityFactor(Key poseKey, Key velocityKey,
                                       const Vector3& measured,
                                       const SharedNoiseModel& model,
                                       const Vector3& angularVelocity,
                                       const Pose3& body_P_sensor)
    : Base(model, poseKey, velocityKey),
      measured_(measured),
      angularVelocity_(angularVelocity),
      body_P_sensor_(body_P_sensor) {}

Vector3 BodyVelocityFactor::SensorVelocity(
    const Pose3& pose, const Vector3& velocity, const Vector3& angularVelocity,
    const Pose3& body_P_sensor, OptionalJacobian<3, 6> H_pose,
    OptionalJacobian<3, 3> H_velocity, OptionalJacobian<3, 6> H_body_P_sensor) {
  const Matrix3 bRn = pose.rotation().transpose();
  const Matrix3 sRb = body_P_sensor.rotation().transpose();
  const Vector3 bodyVelocity = bRn * velocity;
  const Vector3 sensorVelocity =
      sRb * (bodyVelocity + angularVelocity.cross(body_P_sensor.translation()));

  // For nRb * Exp(phi), nRb^T * velocity changes by [nRb^T * velocity]x phi.
  // The translation of the body does not enter.
  if (H_pose) *H_pose << sRb * skewSymmetric(bodyVelocity), Z_3x3;
  if (H_velocity) *H_velocity = sRb * bRn;
  // Both blocks perturb the sensor pose along the axes of the sensor.
  if (H_body_P_sensor) {
    *H_body_P_sensor << skewSymmetric(sensorVelocity),
        skewSymmetric(sRb * angularVelocity);
  }
  return sensorVelocity;
}

void BodyVelocityFactor::print(const std::string& s,
                               const KeyFormatter& keyFormatter) const {
  std::cout << (s.empty() ? "" : s + " ") << "BodyVelocityFactor("
            << keyFormatter(key<1>()) << "," << keyFormatter(key<2>()) << ")\n";
  std::cout << "  measured:        " << measured_.transpose() << "\n";
  std::cout << "  angularVelocity: " << angularVelocity_.transpose() << "\n";
  body_P_sensor_.print("  body_P_sensor: ");
  if (noiseModel_) noiseModel_->print("  noise model: ");
}

bool BodyVelocityFactor::equals(const NonlinearFactor& expected,
                                double tol) const {
  const This* other = dynamic_cast<const This*>(&expected);
  return other != nullptr && Base::equals(*other, tol) &&
         traits<Vector3>::Equals(measured_, other->measured_, tol) &&
         traits<Vector3>::Equals(angularVelocity_, other->angularVelocity_,
                                 tol) &&
         body_P_sensor_.equals(other->body_P_sensor_, tol);
}

Vector3 BodyVelocityFactor::evaluateError(const Pose3& pose,
                                          const Vector3& velocity,
                                          OptionalMatrixType H_pose,
                                          OptionalMatrixType H_velocity) const {
  return SensorVelocity(pose, velocity, angularVelocity_, body_P_sensor_,
                        H_pose, H_velocity) -
         measured_;
}

/* ************************************************************************* */
BodyVelocityFactorCalib::BodyVelocityFactorCalib(Key poseKey, Key velocityKey,
                                                 Key sensorPoseKey,
                                                 Key scaleKey,
                                                 const Vector3& measured,
                                                 const SharedNoiseModel& model,
                                                 const Vector3& angularVelocity)
    : Base(model, poseKey, velocityKey, sensorPoseKey, scaleKey),
      measured_(measured),
      angularVelocity_(angularVelocity) {}

void BodyVelocityFactorCalib::print(const std::string& s,
                                    const KeyFormatter& keyFormatter) const {
  std::cout << (s.empty() ? "" : s + " ") << "BodyVelocityFactorCalib("
            << keyFormatter(key<1>()) << "," << keyFormatter(key<2>()) << ","
            << keyFormatter(key<3>()) << "," << keyFormatter(key<4>()) << ")\n";
  std::cout << "  measured:        " << measured_.transpose() << "\n";
  std::cout << "  angularVelocity: " << angularVelocity_.transpose() << "\n";
  if (noiseModel_) noiseModel_->print("  noise model: ");
}

bool BodyVelocityFactorCalib::equals(const NonlinearFactor& expected,
                                     double tol) const {
  const This* other = dynamic_cast<const This*>(&expected);
  return other != nullptr && Base::equals(*other, tol) &&
         traits<Vector3>::Equals(measured_, other->measured_, tol) &&
         traits<Vector3>::Equals(angularVelocity_, other->angularVelocity_,
                                 tol);
}

Vector3 BodyVelocityFactorCalib::evaluateError(
    const Pose3& pose, const Vector3& velocity, const Pose3& body_P_sensor,
    const double& scale, OptionalMatrixType H_pose,
    OptionalMatrixType H_velocity, OptionalMatrixType H_body_P_sensor,
    OptionalMatrixType H_scale) const {
  const Vector3 predicted = BodyVelocityFactor::SensorVelocity(
      pose, velocity, angularVelocity_, body_P_sensor, H_pose, H_velocity,
      H_body_P_sensor);
  if (H_pose) *H_pose *= scale;
  if (H_velocity) *H_velocity *= scale;
  if (H_body_P_sensor) *H_body_P_sensor *= scale;
  if (H_scale) *H_scale = predicted;
  return scale * predicted - measured_;
}

}  // namespace gtsam
