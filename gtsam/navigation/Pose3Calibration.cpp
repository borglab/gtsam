/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

// Pose3Calibration.cpp implements rigid frame parameterizations.
// Authors: GTSAM contributors.

#include <gtsam/navigation/Pose3Calibration.h>

#include <cmath>

namespace gtsam {

size_t Pose3Calibration::dim() const {
  switch (mode_) {
    case Mode::Fixed: return 0;
    case Mode::Yaw: return 1;
    case Mode::PitchYaw: return 2;
    case Mode::Translation:
    case Mode::Rotation: return 3;
    case Mode::TranslationPitchYaw: return 5;
    case Mode::Full: return 6;
  }
  throw std::logic_error("Unknown calibration mode");
}

const Point3& Pose3Calibration::translation() const {
  if (mode_ == Mode::Full || mode_ == Mode::Translation ||
      mode_ == Mode::TranslationPitchYaw)
    throw std::logic_error("Translation is estimated");
  return reference_.translation();
}

const Rot3& Pose3Calibration::referenceRotation() const {
  if (mode_ == Mode::Full || mode_ == Mode::Rotation)
    throw std::logic_error("Rotation is estimated");
  return reference_.rotation();
}

Pose3 Pose3Calibration::resolve(const Values& values,
                               std::vector<Matrix>* H) const {
  if (H) H->resize(keys_.size());
  if (mode_ == Mode::Fixed) return reference_;
  if (mode_ == Mode::Full) {
    if (H) (*H)[0] = Matrix6::Identity();
    return values.at<Pose3>(keys_[0]);
  }

  Rot3 rotation = reference_.rotation();
  Point3 translation = reference_.translation();
  if (mode_ == Mode::Rotation) {
    rotation = values.at<Rot3>(keys_[0]);
    if (H) (*H)[0] = Matrix6::Identity().leftCols<3>();
  } else if (mode_ == Mode::Yaw) {
    rotation = rotation * Rot3::Rz(values.at<double>(keys_[0]));
    if (H) (*H)[0] = Vector6::Unit(2);
  } else if (mode_ == Mode::PitchYaw || mode_ == Mode::TranslationPitchYaw) {
    const auto angles = values.at<Vector2>(keys_.back());
    rotation = rotation * Rot3::Ypr(angles.y(), angles.x(), 0.0);
    if (H) {
      // Right perturbations about y and Ry(pitch)^T * z, respectively.
      Matrix62 J = Matrix62::Zero();
      J(1, 0) = 1.0;
      J(0, 1) = -std::sin(angles.x());
      J(2, 1) = std::cos(angles.x());
      H->back() = J;
    }
  }
  if (mode_ == Mode::Translation || mode_ == Mode::TranslationPitchYaw) {
    translation = values.at<Vector3>(keys_[0]);
    if (H) {
      // Body-frame increments become local increments in the resolved frame.
      Matrix63 J = Matrix63::Zero();
      J.bottomRows<3>() = rotation.transpose();
      (*H)[0] = J;
    }
  }
  return Pose3(rotation, translation);
}

}  // namespace gtsam
