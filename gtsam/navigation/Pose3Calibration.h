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

#include <stdexcept>
#include <utility>
#include <vector>

namespace gtsam {

/**
 * Maps calibration variables to a body_P_frame transform. Reduced modes
 * reconstruct the pose from the same reference at every evaluation. Known
 * components have no optimizer columns and require no priors.
 * @ingroup navigation
 */
class GTSAM_EXPORT Pose3Calibration {
 public:
  /// Keep the entire transform fixed.
  static Pose3Calibration Fixed(const Pose3& frame) {
    return {Mode::Fixed, frame, {}};
  }

  /// Estimate a Pose3 directly. Constrain unobservable directions separately.
  static Pose3Calibration Full(Key key) {
    return {Mode::Full, Pose3(), {key}};
  }

  /// Estimate a body-frame Vector3 [m] with fixed orientation.
  static Pose3Calibration Translation(Key key, const Rot3& rotation) {
    return {Mode::Translation, Pose3(rotation, Point3::Zero()), {key}};
  }

  /// Estimate a Rot3 with a fixed body-frame translation [m].
  static Pose3Calibration Rotation(Key key, const Point3& translation) {
    return {Mode::Rotation, Pose3(Rot3(), translation), {key}};
  }

  /// Estimate a scalar yaw [rad] about the reference frame's z-axis.
  static Pose3Calibration Yaw(Key key, const Pose3& reference) {
    return {Mode::Yaw, reference, {key}};
  }

  /// Estimate Vector2 [pitch, yaw] in radians as R_ref * Rz(yaw) * Ry(pitch).
  /// The body-frame translation and the correction's zero roll stay fixed.
  static Pose3Calibration PitchYaw(Key key, const Pose3& reference) {
    return {Mode::PitchYaw, reference, {key}};
  }

  /// Use independent translation and pitch/yaw keys, in that order.
  static Pose3Calibration TranslationPitchYaw(Key translationKey, Key anglesKey,
                                              const Rot3& reference) {
    return {Mode::TranslationPitchYaw, Pose3(reference, Point3::Zero()),
            {translationKey, anglesKey}};
  }

  /// Keys in Jacobian block order.
  const KeyVector& keys() const { return keys_; }

  /// Number of independent scalar parameters.
  size_t dim() const;

  /// Resolve the frame and optionally return one right-local 6 x d Jacobian
  /// per key. The output vector is resized to match keys().
  Pose3 resolve(const Values& values, std::vector<Matrix>* H = nullptr) const;

  /**
   * Project a residual's right-local pose Jacobian onto the free variables.
   * Writes directly into the factor's output blocks in keys() order.
   *
   * @param frame Transform returned by resolve() at the linearization point.
   * @param D_frame Residual derivative with respect to frame [rotation, translation].
   * @param H Pre-sized factor Jacobians. Input and output must not alias.
   * @param offset Index of the first calibration block in H.
   * @throws std::invalid_argument if D_frame has fewer or more than six
   * columns or the output has insufficient slots.
   */
  void applyJacobian(const Pose3& frame, const Eigen::Ref<const Matrix>& D_frame,
                     std::vector<Matrix>& H, size_t offset = 0) const;

  /// Fixed body-frame translation [m]. Throws if translation is estimated.
  const Point3& translation() const;

  /// Fixed or reference rotation. Throws for a free rotation.
  const Rot3& referenceRotation() const;

  /// Compare parameterization, keys and reference frame.
  bool equals(const Pose3Calibration& other, double tol = 1e-9) const {
    return mode_ == other.mode_ && keys_ == other.keys_ &&
           reference_.equals(other.reference_, tol);
  }

 private:
  enum class Mode { Fixed, Full, Translation, Rotation, Yaw, PitchYaw,
                    TranslationPitchYaw };
  Pose3 resolvePose(const Values& values) const;

  Mode mode_;
  Pose3 reference_;
  KeyVector keys_;

  Pose3Calibration(Mode mode, const Pose3& reference, KeyVector keys)
      : mode_(mode), reference_(reference), keys_(std::move(keys)) {
    if (keys_.size() == 2 && keys_[0] == keys_[1])
      throw std::invalid_argument("Duplicate calibration key");
  }

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int) {
    ar& BOOST_SERIALIZATION_NVP(mode_);
    ar& BOOST_SERIALIZATION_NVP(reference_);
    ar& BOOST_SERIALIZATION_NVP(keys_);
  }
#endif
};

}  // namespace gtsam
