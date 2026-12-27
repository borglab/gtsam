/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   NhcFactor.h
 *  @author inuex35
 *  @brief  Non-holonomic constraint (NHC) factors for cars and other
 *          non-holonomic robots
 *  @date   July 4, 2026
 **/
#pragma once

#include <gtsam/geometry/Pose3.h>
#include <gtsam/geometry/Rot3.h>
#include <gtsam/nonlinear/NonlinearFactor.h>
#include <gtsam/nonlinear/internal/OptionalKey.h>

#include <string>

namespace gtsam {

/**
 * Non-holonomic constraint (NHC) factor for a car or other non-holonomic robot.
 *
 * A wheeled vehicle that does not slip has no lateral or vertical velocity at
 * its reference point (typically the center of the rear axle). This factor
 * expresses the velocity of that point in the vehicle frame and constrains its
 * lateral and vertical components to zero:
 *
 *   v_point   = wRb^T * v_world + omega x leverArm     (body frame)
 *   v_vehicle = bRv^T * v_point                         (vehicle frame)
 *   error     = [v_vehicle.y, v_vehicle.z]              (2-vector)
 *
 * Frames and inputs:
 *   - The pose is the body (e.g. IMU) frame in the world, wTb; only its
 *     rotation wRb enters the error.
 *   - The velocity is the world-frame velocity of the body-frame origin.
 *   - omega is the bias-corrected body-frame angular velocity.
 *   - leverArm is the vector from the body-frame origin to the vehicle
 *     reference point, expressed in the body frame.
 *   - bRv is the mounting rotation: the orientation of the vehicle frame
 *     (x forward, y lateral, z vertical) relative to the body frame.
 *
 * The forward speed is not constrained; combine this factor with a
 * wheel-odometry or other velocity measurement, see BodyVelocityFactor, to
 * observe it. The 2-D noise model is expressed in the vehicle frame (lateral,
 * vertical).
 *
 * Pass a Vector3 key for the lever arm and/or a Vector2 [pitch, yaw] key
 * for the correction to a fixed mounting rotation. The effective rotation
 * is mountRotation * Rz(yaw) * Ry(pitch). Use unwhitenedError(values)
 * to evaluate factors with calibration keys.
 *
 * Roll about the vehicle's forward axis is unobservable from NHC alone. Keeping
 * any large/coarse mounting orientation (e.g. 90/180-deg mounting) in
 * mountRotation and estimating only a local [pitch, yaw] correction initialized
 * near [0, 0] removes that gauge freedom while preserving lateral/vertical axes
 * (supporting anisotropic noise) and standard PriorFactor<Vector2> /
 * BetweenFactor<Vector2>. At a solution with nonzero forward speed, yaw
 * sensitivity is proportional to cos(pitch) and vanishes at a +/-90-deg
 * correction pitch. Mounting pitch and yaw also remain correlated with errors
 * in the body attitude, so other measurements must still constrain the body
 * attitude.
 *
 * Under the forward/backward flip [-pitch, yaw + pi], the forward axis
 * reverses and the lateral residual changes sign while the vertical residual is
 * unchanged: both orientations give zero residual for ideal forward motion and
 * identical squared cost for diagonal lateral/vertical noise (including unequal
 * sigmas), though not in general for correlated (non-diagonal) noise.
 * Initialize within 90 degrees of the true forward axis.
 *
 * @ingroup navigation
 */
class GTSAM_EXPORT NhcFactor : public NoiseModelFactor {
 private:
  typedef NoiseModelFactor Base;

  Vector3 angularVelocity_;  ///< body-frame angular velocity [rad/s]
  Vector3 leverArm_;         ///< body origin -> vehicle reference point [m]
  internal::OptionalKey<Vector3> armKey_;
  internal::OptionalKey<Vector2> pitchYawKey_;
  Rot3 mountRotation_;       ///< fixed vehicle-to-body rotation bRv

 public:
  typedef std::shared_ptr<NhcFactor> shared_ptr;
  typedef NhcFactor This;

  /// Default constructor, for serialization only.
  NhcFactor()
      : angularVelocity_(Vector3::Zero()), leverArm_(Vector3::Zero()) {}

  ~NhcFactor() override = default;

  /**
   * Construct an NhcFactor with a fixed mounting rotation.
   *
   * @param poseKey         key of the body pose wTb.
   * @param velocityKey     key of the world-frame velocity.
   * @param angularVelocity bias-corrected body-frame angular velocity [rad/s].
   * @param leverArm        body origin to vehicle reference point [m], body
   *                        frame.
   * @param model           2-D noise model (lateral, vertical) in the vehicle
   *                        frame.
   * @param mountRotation   fixed vehicle-to-body rotation bRv.
   */
  NhcFactor(Key poseKey, Key velocityKey, const Vector3& angularVelocity,
            const Vector3& leverArm, const SharedNoiseModel& model,
            const Rot3& mountRotation = Rot3());

  NhcFactor(Key poseKey, Key velocityKey, const Vector3& angularVelocity,
            const Vector3& leverArm, const Rot3& rotation,
            const SharedNoiseModel& model)
      : NhcFactor(poseKey, velocityKey, angularVelocity, leverArm, model,
                  rotation) {}
  NhcFactor(Key poseKey, Key velocityKey, const Vector3& angularVelocity,
            Key leverArmKey, const SharedNoiseModel& model)
      : NhcFactor(poseKey, velocityKey, angularVelocity, leverArmKey, Rot3(),
                  model) {}
  NhcFactor(Key poseKey, Key velocityKey, const Vector3& angularVelocity,
            Key leverArmKey, const Rot3& rotation,
            const SharedNoiseModel& model);

  /// Estimate a pitch/yaw correction with a fixed body-frame lever arm.
  NhcFactor(Key poseKey, Key velocityKey, const Vector3& angularVelocity,
            const Vector3& leverArm, Key pitchYawKey,
            const SharedNoiseModel& model)
      : NhcFactor(poseKey, velocityKey, angularVelocity, leverArm, pitchYawKey,
                  Rot3(), model) {}
  NhcFactor(Key poseKey, Key velocityKey, const Vector3& angularVelocity,
            const Vector3& leverArm, Key pitchYawKey, const Rot3& reference,
            const SharedNoiseModel& model)
      : NhcFactor(poseKey, velocityKey, angularVelocity, leverArm, reference,
                  model) {
    pitchYawKey_.bind(keys_, pitchYawKey);
  }

  /// Estimate both the body-frame lever arm and the pitch/yaw correction.
  NhcFactor(Key poseKey, Key velocityKey, const Vector3& angularVelocity,
            Key leverArmKey, Key pitchYawKey, const SharedNoiseModel& model)
      : NhcFactor(poseKey, velocityKey, angularVelocity, leverArmKey,
                  pitchYawKey, Rot3(), model) {}
  NhcFactor(Key poseKey, Key velocityKey, const Vector3& angularVelocity,
            Key leverArmKey, Key pitchYawKey, const Rot3& reference,
            const SharedNoiseModel& model)
      : NhcFactor(poseKey, velocityKey, angularVelocity, leverArmKey, reference,
                  model) {
    pitchYawKey_.bind(keys_, pitchYawKey);
  }

  using NoiseModelFactor::unwhitenedError;
  Vector unwhitenedError(const Values& values,
                         OptionalMatrixVecType H = nullptr) const override;

  /// Compose mountRotation with [pitch, yaw] [rad] correction:
  ///   mountRotation * Rz(yaw) * Ry(pitch).
  static Rot3 MountRotation(const Vector2& mountPitchYawCorrection,
                            const Rot3& mountRotation) {
    return mountRotation.compose(MountRotation(mountPitchYawCorrection));
  }
  static Rot3 MountRotation(const Vector2& mountPitchYawCorrection) {
    return Rot3::Ypr(mountPitchYawCorrection.y(), mountPitchYawCorrection.x(),
                     0.0);
  }

  /// @return a deep copy of this factor
  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<This>(*this);
  }

  /// Print the factor.
  void print(const std::string& s = "", const KeyFormatter& keyFormatter =
                                            DefaultKeyFormatter) const override;

  /// Check equality up to a tolerance.
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override;

  /// Return the lateral and vertical velocity of the vehicle reference point.
  /// For keyed calibration, use unwhitenedError(Values) instead.
  Vector evaluateError(const Pose3& pose, const Vector3& velocity,
                       OptionalMatrixType H_pose,
                       OptionalMatrixType H_velocity = nullptr) const;
  Vector evaluateError(const Pose3& pose, const Vector3& velocity) const {
    return evaluateError(pose, velocity, nullptr);
  }
  Vector evaluateError(const Pose3& pose, const Vector3& velocity,
                       Matrix& H_pose, Matrix& H_velocity) const {
    return evaluateError(pose, velocity, &H_pose, &H_velocity);
  }
  Vector evaluateError(const Pose3& pose, const Vector3& velocity,
                       Matrix& H_pose) const {
    return evaluateError(pose, velocity, &H_pose);
  }

  /// One-based key accessor, including optional calibration keys.
  template <int I = 1>
  Key key() const {
    static_assert(I >= 1, "Key indices are one-based");
    return keys_.at(I - 1);
  }
  Key key1() const { return key<1>(); }
  Key key2() const { return key<2>(); }

  /// Body-frame angular velocity [rad/s].
  const Vector3& angularVelocity() const { return angularVelocity_; }
  /// Body origin to vehicle reference point [m].
  const Vector3& leverArm() const {
    if (armKey_) throw std::logic_error("lever arm is a key");
    return leverArm_;
  }
  /// Fixed vehicle-to-body rotation bRv.
  const Rot3& mountRotation() const { return mountRotation_; }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
    ar& BOOST_SERIALIZATION_NVP(angularVelocity_);
    ar& BOOST_SERIALIZATION_NVP(leverArm_);
    ar& BOOST_SERIALIZATION_NVP(mountRotation_);
    ar& BOOST_SERIALIZATION_NVP(armKey_);
    ar& BOOST_SERIALIZATION_NVP(pitchYawKey_);
  }
#endif
};

/// traits
template <>
struct traits<NhcFactor> : public Testable<NhcFactor> {};

/**
 * Compatibility wrapper for the original mounting-only calibration factor.
 *
 * @deprecated Use NhcFactor with a pitch/yaw key after the lever arm.
 * This wrapper is intended for removal in a future release.
 *
 * @ingroup navigation
 */
class GTSAM_EXPORT NhcFactorCalib : public NhcFactor {
 public:
  using shared_ptr = std::shared_ptr<NhcFactorCalib>;
  using This = NhcFactorCalib;

  NhcFactorCalib() = default;
  NhcFactorCalib(Key poseKey, Key velocityKey, Key mountPitchYawCorrectionKey,
                 const Vector3& angularVelocity, const Vector3& leverArm,
                 const SharedNoiseModel& model,
                 const Rot3& mountRotation = Rot3());

  Key key3() const { return key<3>(); }
  NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<NhcFactorCalib>(*this);
  }

  Vector evaluateError(const Pose3& pose, const Vector3& velocity,
                       const Vector2& mountPitchYawCorrection,
                       OptionalMatrixType H_pose,
                       OptionalMatrixType H_velocity = nullptr,
                       OptionalMatrixType H_angles = nullptr) const;
  Vector evaluateError(const Pose3& pose, const Vector3& velocity,
                       const Vector2& angles) const {
    return evaluateError(pose, velocity, angles, nullptr);
  }
  Vector evaluateError(const Pose3& pose, const Vector3& velocity,
                       const Vector2& angles, Matrix& H_pose) const {
    return evaluateError(pose, velocity, angles, &H_pose);
  }
  Vector evaluateError(const Pose3& pose, const Vector3& velocity,
                       const Vector2& angles, Matrix& H_pose,
                       Matrix& H_velocity) const {
    return evaluateError(pose, velocity, angles, &H_pose, &H_velocity);
  }
  Vector evaluateError(const Pose3& pose, const Vector3& velocity,
                       const Vector2& angles, Matrix& H_pose,
                       Matrix& H_velocity, Matrix& H_angles) const {
    return evaluateError(pose, velocity, angles, &H_pose, &H_velocity, &H_angles);
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(NhcFactor);
  }
#endif
};

template <>
struct traits<NhcFactorCalib> : public Testable<NhcFactorCalib> {};

}  // namespace gtsam
