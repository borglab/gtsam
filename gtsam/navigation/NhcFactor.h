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
#include <gtsam/nonlinear/NoiseModelFactorN.h>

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
 * wheel-odometry or other velocity measurement to observe it. The 2-D noise
 * model is expressed in the vehicle frame (lateral, vertical).
 *
 * Pass a Vector3 key for the lever arm and/or a Vector2 [pitch, yaw] key
 * for the correction to a fixed mounting rotation. Roll about the forward
 * axis is unobservable from NHC alone.
 *
 * @ingroup navigation
 */
class GTSAM_EXPORT NhcFactor : public NoiseModelFactorN<Pose3, Vector3> {
 private:
  typedef NoiseModelFactorN<Pose3, Vector3> Base;

  Vector3 angularVelocity_;  ///< body-frame angular velocity [rad/s]
  Vector3 leverArm_;         ///< body origin -> vehicle reference point [m]
  std::shared_ptr<const NoiseModelFactor> expression_;
  std::shared_ptr<const NoiseModelFactor> makeExpression() const;
  bool variableArm_ = false;  ///< The first extra key is the lever arm.
  Rot3 mountRotation_;       ///< fixed vehicle-to-body rotation bRv

 public:
  using Base::evaluateError;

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
  /// Estimate a Vector2 [pitch, yaw] correction to the reference mount.
  NhcFactor(Key poseKey, Key velocityKey, const Vector3& angularVelocity,
            const Vector3& leverArm, Key pitchYawKey,
            const SharedNoiseModel& model)
      : NhcFactor(poseKey, velocityKey, angularVelocity, leverArm, pitchYawKey,
                  Rot3(), model) {}
  NhcFactor(Key poseKey, Key velocityKey, const Vector3& angularVelocity,
            const Vector3& leverArm, Key pitchYawKey, const Rot3& reference,
            const SharedNoiseModel& model);
  NhcFactor(Key poseKey, Key velocityKey, const Vector3& angularVelocity,
            Key leverArmKey, const SharedNoiseModel& model)
      : NhcFactor(poseKey, velocityKey, angularVelocity, leverArmKey, Rot3(),
                  model) {}
  NhcFactor(Key poseKey, Key velocityKey, const Vector3& angularVelocity,
            Key leverArmKey, const Rot3& rotation,
            const SharedNoiseModel& model);
  NhcFactor(Key poseKey, Key velocityKey, const Vector3& angularVelocity,
            Key leverArmKey, Key pitchYawKey, const SharedNoiseModel& model)
      : NhcFactor(poseKey, velocityKey, angularVelocity, leverArmKey,
                  pitchYawKey, Rot3(), model) {}
  NhcFactor(Key poseKey, Key velocityKey, const Vector3& angularVelocity,
            Key leverArmKey, Key pitchYawKey, const Rot3& reference,
            const SharedNoiseModel& model);

  using NoiseModelFactor::unwhitenedError;
  Vector unwhitenedError(const Values& values,
                         OptionalMatrixVecType H = nullptr) const override;

  /// @return a deep copy of this factor
  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        gtsam::NonlinearFactor::shared_ptr(new This(*this)));
  }

  /// Print the factor.
  void print(const std::string& s = "", const KeyFormatter& keyFormatter =
                                            DefaultKeyFormatter) const override;

  /// Check equality up to a tolerance.
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override;

  /// Return the lateral and vertical velocity of the vehicle reference point.
  Vector evaluateError(const Pose3& pose, const Vector3& velocity,
                       OptionalMatrixType H_pose,
                       OptionalMatrixType H_velocity) const override;

  /// Body-frame angular velocity [rad/s].
  const Vector3& angularVelocity() const { return angularVelocity_; }
  /// Body origin to vehicle reference point [m].
  const Vector3& leverArm() const {
    if (variableArm_) throw std::logic_error("lever arm is a key");
    return leverArm_;
  }
  /// Fixed vehicle-to-body rotation bRv.
  const Rot3& mountRotation() const { return mountRotation_; }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int version) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
    ar& BOOST_SERIALIZATION_NVP(angularVelocity_);
    ar& BOOST_SERIALIZATION_NVP(leverArm_);
    ar& BOOST_SERIALIZATION_NVP(mountRotation_);
    if (version > 0) {
      ar& BOOST_SERIALIZATION_NVP(variableArm_);
    }
    if constexpr (ARCHIVE::is_loading::value) {
      if (size() > 2) expression_ = makeExpression();
    }
  }
#endif
};

/// traits
template <>
struct traits<NhcFactor> : public Testable<NhcFactor> {};

/**
 * Non-holonomic constraint factor that also estimates a 2-DoF mounting
 * correction.
 *
 * Uses the same error model as NhcFactor, with the vehicle-to-body rotation
 * parameterized as a fixed reference rotation mountRotation (default identity)
 * composed with a local 2-vector correction m = [pitch, yaw]^T [rad] (roll
 * fixed to zero):
 *   bRv(m) = mountRotation * Rz(yaw) * Ry(pitch)
 *          = mountRotation * Rot3::Ypr(yaw, pitch, 0.0).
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
 * Note: This 2-DoF Vector2 parameterization replaces the earlier 3-DoF Rot3
 * calibration variable; the calibration key, its initial value, and any priors
 * or between factors on that key must use Vector2 rather than Rot3, and
 * previously serialized Rot3 archives are not compatible.
 *
 * @ingroup navigation
 */
class GTSAM_EXPORT NhcFactorCalib
    : public NoiseModelFactorN<Pose3, Vector3, Vector2> {
 private:
  typedef NoiseModelFactorN<Pose3, Vector3, Vector2> Base;

  Vector3 angularVelocity_;  ///< body-frame angular velocity [rad/s]
  Vector3 leverArm_;         ///< body origin -> vehicle reference point [m]
  Rot3 mountRotation_;       ///< fixed reference vehicle-to-body rotation

 public:
  using Base::evaluateError;

  typedef std::shared_ptr<NhcFactorCalib> shared_ptr;
  typedef NhcFactorCalib This;

  /// Default constructor, for serialization only.
  NhcFactorCalib()
      : angularVelocity_(Vector3::Zero()), leverArm_(Vector3::Zero()) {}

  ~NhcFactorCalib() override = default;

  /**
   * Construct an NhcFactorCalib with an estimated [pitch, yaw] correction.
   *
   * @param poseKey                    key of the body pose wTb.
   * @param velocityKey                key of the world-frame velocity.
   * @param mountPitchYawCorrectionKey key of the Vector2 mounting correction
   *                                   [pitch, yaw] [rad].
   * @param angularVelocity            bias-corrected body-frame angular
   *                                   velocity [rad/s].
   * @param leverArm                   body origin to vehicle reference point
   *                                   [m], body frame.
   * @param model                      2-D noise model (lateral, vertical) in
   *                                   the vehicle frame.
   * @param mountRotation              fixed reference vehicle-to-body rotation;
   *                                   total rotation is
   *                                   mountRotation * Rz(yaw) * Ry(pitch).
   */
  NhcFactorCalib(Key poseKey, Key velocityKey, Key mountPitchYawCorrectionKey,
                 const Vector3& angularVelocity, const Vector3& leverArm,
                 const SharedNoiseModel& model,
                 const Rot3& mountRotation = Rot3());

  /// Compose mountRotation with [pitch, yaw] [rad] correction:
  ///   mountRotation * Rz(yaw) * Ry(pitch).
  static Rot3 MountRotation(const Vector2& mountPitchYawCorrection,
                            const Rot3& mountRotation) {
    return mountRotation.compose(
        Rot3::Ypr(mountPitchYawCorrection.y(), mountPitchYawCorrection.x(),
                  0.0));
  }
  static Rot3 MountRotation(const Vector2& mountPitchYawCorrection) {
    return Rot3::Ypr(mountPitchYawCorrection.y(), mountPitchYawCorrection.x(),
                     0.0);
  }

  /// @return a deep copy of this factor
  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        gtsam::NonlinearFactor::shared_ptr(new This(*this)));
  }

  /// Print the factor.
  void print(const std::string& s = "", const KeyFormatter& keyFormatter =
                                            DefaultKeyFormatter) const override;

  /// Check equality up to a tolerance.
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override;

  /// Return the lateral and vertical velocity of the vehicle reference point.
  Vector evaluateError(const Pose3& pose, const Vector3& velocity,
                       const Vector2& mountPitchYawCorrection,
                       OptionalMatrixType H_pose,
                       OptionalMatrixType H_velocity,
                       OptionalMatrixType H_mountPitchYawCorrection) const override;

  /// Body-frame angular velocity [rad/s].
  const Vector3& angularVelocity() const { return angularVelocity_; }
  /// Body origin to vehicle reference point [m].
  const Vector3& leverArm() const { return leverArm_; }
  /// Fixed reference vehicle-to-body rotation.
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
  }
#endif
};

/// traits
template <>
struct traits<NhcFactorCalib> : public Testable<NhcFactorCalib> {};

}  // namespace gtsam

#if GTSAM_ENABLE_BOOST_SERIALIZATION
BOOST_CLASS_VERSION(gtsam::NhcFactor, 1)
#endif
