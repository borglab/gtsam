/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file Pose3Calibration.h
 * @brief Fixed and estimated rigid frame transforms.
 * @author GTSAM contributors
 */
#pragma once

#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/Values.h>

#include <vector>

namespace gtsam {

/// Independent angular corrections [rad] and body-frame offsets [m].
enum class CalibrationAxis { Roll, Pitch, Yaw, X, Y, Z };

/**
 * A rigid frame with an ordered subset of its coordinates estimated at one key.
 * R = R_ref * Rz(yaw) * Ry(pitch) * Rx(roll), t = t_ref + [x, y, z].
 * Omitted corrections stay exactly zero. The state is a double for one axis
 * or a vector in the specified order for two to six axes.
 * @ingroup navigation
 */
class GTSAM_EXPORT Pose3Calibration {
 public:
  /// A right-local pose derivative with one column per axis, stored inline.
  using Jacobian = Eigen::Matrix<double, 6, Eigen::Dynamic, 0, 6, 6>;

  /**
   * Keep the whole transform fixed.
   * @param reference Frame in body coordinates [m].
   */
  explicit Pose3Calibration(const Pose3& reference) : reference_(reference) {}

  /**
   * Estimate exactly the selected corrections, starting at zero for reference.
   * @param key State key for the ordered corrections.
   * @param reference Frame in body coordinates [m].
   * @param axes Distinct axes in state order.
   * @throws std::invalid_argument for empty, repeated or invalid axes.
   */
  Pose3Calibration(Key key, const Pose3& reference,
                   const std::vector<CalibrationAxis>& axes);

  /// Number of estimated coordinates.
  size_t dim() const { return axes_.size(); }

  /// State key. Throws if the entire frame is fixed.
  Key key() const;

  /// Reference frame before applying any corrections.
  const Pose3& reference() const { return reference_; }

  /// Coordinates in the same order as the state and Jacobian columns.
  const std::vector<CalibrationAxis>& axes() const { return axes_; }

  /// Reconstruct the frame from the selected corrections.
  Pose3 resolve(const Values& values) const { return resolve(values, nullptr); }

  /// Optionally differentiate the frame in right-local coordinates.
  Pose3 resolve(const Values& values, Jacobian* H) const;

  /// Compare the ordered coordinates, state key and reference frame.
  bool equals(const Pose3Calibration& other, double tol = 1e-9) const {
    return axes_ == other.axes_ && key_ == other.key_ &&
           reference_.equals(other.reference_, tol);
  }

 private:
  Key key_ = 0;
  Pose3 reference_;
  std::vector<CalibrationAxis> axes_;

  void validateAxes() const;

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int) {
    ar& BOOST_SERIALIZATION_NVP(key_);
    ar& BOOST_SERIALIZATION_NVP(reference_);
    ar& BOOST_SERIALIZATION_NVP(axes_);
    if constexpr (ARCHIVE::is_loading::value) validateAxes();
  }
#endif
};

}  // namespace gtsam
