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

#include <stdexcept>

namespace gtsam {

Pose3Calibration::Pose3Calibration(Key key, const Pose3& reference,
                                   const std::vector<Axis>& axes)
    : key_(key), reference_(reference), axes_(axes) {
  if (axes_.empty()) throw std::invalid_argument("Expected at least one axis");
  validateAxes();
}

void Pose3Calibration::validateAxes() const {
  bool seen[6] = {};
  for (const auto axis : axes_) {
    const int i = static_cast<int>(axis);
    if (i < 0 || i >= 6 || seen[i])
      throw std::invalid_argument("Invalid or repeated calibration axis");
    seen[i] = true;
  }
}

Key Pose3Calibration::key() const {
  if (axes_.empty()) throw std::logic_error("Fixed frame has no key");
  return key_;
}

Pose3 Pose3Calibration::resolve(const Values& values, Jacobian* H) const {
  if (H) H->resize(6, dim());
  Vector6 state;
  switch (dim()) {
    case 0: return reference_;
    case 1: state[0] = values.at<double>(key_); break;
    case 2: state.head<2>() = values.at<Vector2>(key_); break;
    case 3: state.head<3>() = values.at<Vector3>(key_); break;
    case 4: state.head<4>() = values.at<Vector4>(key_); break;
    case 5: state.head<5>() = values.at<Vector5>(key_); break;
    case 6: state = values.at<Vector6>(key_); break;
    default: throw std::logic_error("Invalid calibration dimension");
  }

  Vector6 delta = Vector6::Zero();
  for (size_t i = 0; i < dim(); ++i)
    delta[static_cast<int>(axes_[i])] = state[i];

  Vector3 roll, pitch, yaw;
  const Rot3 correction = Rot3::RzRyRx(
      delta[0], delta[1], delta[2], H ? &roll : nullptr,
      H ? &pitch : nullptr, H ? &yaw : nullptr);
  const Rot3 rotation = reference_.rotation() * correction;
  if (H) {
    // A fixed left composition preserves right-local rotation derivatives.
    // Body-frame translation increments must be expressed in frame axes.
    Matrix3 angular;
    angular << roll, pitch, yaw;
    const Matrix3 linear = rotation.transpose();
    H->setZero();
    for (size_t i = 0; i < dim(); ++i) {
      const int axis = static_cast<int>(axes_[i]);
      if (axis < 3) {
        H->col(i).head<3>() = angular.col(axis);
      } else {
        H->col(i).tail<3>() = linear.col(axis - 3);
      }
    }
  }
  return Pose3(rotation, reference_.translation() + delta.tail<3>());
}

}  // namespace gtsam
