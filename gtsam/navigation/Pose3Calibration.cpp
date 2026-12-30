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
  const Pose3 frame = resolvePose(values);
  if (H) {
    H->resize(keys_.size());
    applyJacobian(frame, Matrix6::Identity(), *H);
  }
  return frame;
}

Pose3 Pose3Calibration::resolvePose(const Values& values) const {
  switch (mode_) {
    case Mode::Fixed:
      return reference_;
    case Mode::Full:
      return values.at<Pose3>(keys_[0]);
    case Mode::Translation:
      return Pose3(reference_.rotation(), values.at<Vector3>(keys_[0]));
    case Mode::Rotation:
      return Pose3(values.at<Rot3>(keys_[0]), reference_.translation());
    case Mode::Yaw:
      return Pose3(reference_.rotation() * Rot3::Rz(values.at<double>(keys_[0])),
                   reference_.translation());
    case Mode::PitchYaw:
    case Mode::TranslationPitchYaw: {
      const Vector2 angles = values.at<Vector2>(keys_.back());
      const Rot3 rotation =
          reference_.rotation() * Rot3::Ypr(angles.y(), angles.x(), 0.0);
      const Point3 arm = mode_ == Mode::PitchYaw
                             ? reference_.translation()
                             : values.at<Vector3>(keys_[0]);
      return Pose3(rotation, arm);
    }
  }
  throw std::logic_error("Unknown calibration mode");
}

void Pose3Calibration::applyJacobian(
    const Pose3& frame, const Eigen::Ref<const Matrix>& D_frame,
    std::vector<Matrix>& H, size_t offset) const {
  if (D_frame.cols() != 6 || offset > H.size() ||
      keys_.size() > H.size() - offset)
    throw std::invalid_argument("Invalid calibration Jacobian dimensions");

  switch (mode_) {
    case Mode::Fixed:
      return;
    case Mode::Full:
      H[offset] = D_frame;
      return;
    case Mode::Rotation:
      H[offset] = D_frame.leftCols<3>();
      return;
    case Mode::Yaw:
      H[offset] = D_frame.col(2);
      return;
    case Mode::Translation:
    case Mode::TranslationPitchYaw:
      // Translation variables use body axes, pose increments use frame axes.
      H[offset].noalias() =
          D_frame.rightCols<3>() * frame.rotation().transpose();
      if (mode_ == Mode::Translation) return;
      ++offset;
      [[fallthrough]];
    case Mode::PitchYaw: {
      // Pitch acts about local y. Yaw acts about the reference z-axis,
      // expressed in the resolved frame. No Euler angle extraction is needed.
      const Vector3 yawAxis = frame.rotation().unrotate(
          reference_.rotation().rotate(Vector3::UnitZ()));
      Matrix& angles = H[offset];
      angles.resize(D_frame.rows(), 2);
      angles.col(0) = D_frame.col(1);
      angles.col(1).noalias() = D_frame.leftCols<3>() * yawAxis;
      return;
    }
  }
  throw std::logic_error("Unknown calibration mode");
}

}  // namespace gtsam
