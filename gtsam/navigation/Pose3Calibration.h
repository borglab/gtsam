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

/**
 * A rigid frame with one state key per ordered group of free coordinates.
 * R = R_ref * Rz(yaw) * Ry(pitch) * Rx(roll), t = t_ref + [Tx, Ty, Tz].
 * Omitted corrections stay exactly zero. Each group uses a double for one axis
 * or a vector in the specified order for two to six axes.
 * @ingroup navigation
 */
class GTSAM_EXPORT Pose3Calibration {
 public:
  /// Angular corrections [rad] and offsets along the body axes [m].
  enum Axis : int { Roll, Pitch, Yaw, Tx, Ty, Tz };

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
                   const std::vector<Axis>& axes);

  /// Append a group whose state key will be supplied by the factor.
  /// Axes must be nonempty and unique across all groups.
  void add(const std::vector<Axis>& axes);

  /// Append a group with a distinct state key. Supply keys for all groups
  /// or leave all keys to the factor.
  void add(Key key, const std::vector<Axis>& axes);

  /// State keys in group order, empty for a reusable unbound configuration.
  const KeyVector& keys() const { return keys_; }

  /// Number of Jacobian columns for each group in insertion order.
  const std::vector<size_t>& widths() const { return widths_; }

  /// Number of estimated coordinates.
  size_t dim() const { return axes_.size(); }

  /// State key. Throws unless exactly one key is bound.
  Key key() const;

  /// Reference frame before applying any corrections.
  const Pose3& reference() const { return reference_; }

  /// Coordinates in the same order as the state and Jacobian columns.
  const std::vector<Axis>& axes() const { return axes_; }

  /// Reconstruct the frame from the selected corrections.
  Pose3 resolve(const Values& values) const { return resolve(values, nullptr); }

  /// Optionally differentiate the frame in right-local coordinates.
  Pose3 resolve(const Values& values, Jacobian* H) const;

  /// Resolve a reusable configuration with one key per group.
  Pose3 resolve(const Values& values, const KeyVector& keys) const {
    return resolve(values, keys, 0, nullptr);
  }

  /// Read group keys starting at offset in the factor key vector. Jacobian
  /// columns follow group order, then the order of axes within each group.
  Pose3 resolve(const Values& values, const KeyVector& keys, size_t offset,
                Jacobian* H) const;

  /// Compare the ordered groups, keys and reference frame.
  bool equals(const Pose3Calibration& other, double tol = 1e-9) const {
    return axes_ == other.axes_ && widths_ == other.widths_ &&
           keys_ == other.keys_ &&
           reference_.equals(other.reference_, tol);
  }

 private:
  KeyVector keys_;
  std::vector<size_t> widths_;
  Pose3 reference_;
  std::vector<Axis> axes_;

  void appendGroup(const std::vector<Axis>& axes);
  void validate() const;

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int) {
    ar& BOOST_SERIALIZATION_NVP(keys_);
    ar& BOOST_SERIALIZATION_NVP(widths_);
    ar& BOOST_SERIALIZATION_NVP(reference_);
    ar& BOOST_SERIALIZATION_NVP(axes_);
    if constexpr (ARCHIVE::is_loading::value) validate();
  }
#endif
};

}  // namespace gtsam
