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

#include <algorithm>
#include <numeric>
#include <stdexcept>

namespace gtsam {

Pose3Calibration::Pose3Calibration(Key key, const Pose3& reference,
                                   const std::vector<Axis>& axes)
    : reference_(reference) {
  add(key, axes);
}

void Pose3Calibration::add(const std::vector<Axis>& axes) {
  if (!keys_.empty()) throw std::invalid_argument("Missing calibration key");
  appendGroup(axes);
}

void Pose3Calibration::add(Key key, const std::vector<Axis>& axes) {
  if (keys_.size() != widths_.size())
    throw std::invalid_argument("Cannot mix bound and unbound groups");
  if (std::find(keys_.begin(), keys_.end(), key) != keys_.end())
    throw std::invalid_argument("Repeated calibration key");
  appendGroup(axes);
  keys_.push_back(key);
}

void Pose3Calibration::appendGroup(const std::vector<Axis>& axes) {
  if (axes.empty()) throw std::invalid_argument("Expected at least one axis");
  bool seen[6] = {};
  for (Axis axis : axes_) seen[axis] = true;
  for (Axis axis : axes) {
    if (axis < Roll || axis > Tz || seen[axis])
      throw std::invalid_argument("Invalid or repeated calibration axis");
    seen[axis] = true;
  }
  widths_.push_back(axes.size());
  axes_.insert(axes_.end(), axes.begin(), axes.end());
}

void Pose3Calibration::validate() const {
  if ((!keys_.empty() && keys_.size() != widths_.size()) ||
      std::accumulate(widths_.begin(), widths_.end(), size_t{0}) != dim())
    throw std::invalid_argument("Invalid calibration groups");
  Pose3Calibration checked(reference_);
  size_t start = 0;
  for (size_t i = 0; i < widths_.size(); ++i) {
    const size_t width = widths_[i];
    if (width > dim() - start)
      throw std::invalid_argument("Invalid group dimension");
    const auto first = axes_.begin() + start;
    const std::vector<Axis> group(first, first + width);
    if (keys_.empty()) {
      checked.add(group);
    } else {
      checked.add(keys_[i], group);
    }
    start += width;
  }
}

Key Pose3Calibration::key() const {
  if (keys_.size() != 1) throw std::logic_error("Expected one calibration key");
  return keys_.front();
}

Pose3 Pose3Calibration::resolve(const Values& values, Jacobian* H) const {
  return resolve(values, keys_, 0, H);
}

Pose3 Pose3Calibration::resolve(const Values& values, const KeyVector& keys,
                               size_t offset, Jacobian* H) const {
  if (offset > keys.size() || keys.size() - offset != widths_.size())
    throw std::invalid_argument("Expected one key per calibration group");
  if (H) H->resize(6, dim());
  if (!dim()) return reference_;

  Vector6 state;
  size_t column = 0;
  for (size_t i = 0; i < widths_.size(); ++i) {
    const Key key = keys[offset + i];
    switch (widths_[i]) {
      case 1: state[column] = values.at<double>(key); break;
      case 2: state.segment<2>(column) = values.at<Vector2>(key); break;
      case 3: state.segment<3>(column) = values.at<Vector3>(key); break;
      case 4: state.segment<4>(column) = values.at<Vector4>(key); break;
      case 5: state.segment<5>(column) = values.at<Vector5>(key); break;
      case 6: state = values.at<Vector6>(key); break;
      default: throw std::logic_error("Invalid calibration dimension");
    }
    column += widths_[i];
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
