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
#include <gtsam/navigation/Pose3Calibration.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#if GTSAM_ENABLE_BOOST_SERIALIZATION
#include <boost/serialization/version.hpp>
#endif

#include <string>

namespace gtsam {

/**
 * Non-holonomic constraint (NHC) factor for a car or other non-holonomic robot.
 *
 * The vehicle constraint frame is rigidly attached to the body, typically at
 * the midpoint of the rear axle, with its x-axis pointing forward. A wheeled
 * vehicle that does not slip has zero lateral and vertical velocity in this
 * frame. This factor constrains those two components to zero, independently
 * of how the body velocity and angular velocity were obtained:
 *
 *   v_point   = wRb^T * v_world + omega x leverArm     (body frame)
 *   v_vehicle = bRv^T * v_point                         (vehicle constraint frame)
 *   error     = [v_vehicle.y, v_vehicle.z]              (2-vector)
 *
 * Frames and inputs:
 *   - The pose is the body frame in the world, wTb; only its
 *     rotation wRb enters the error.
 *   - The velocity is the world-frame velocity of the body-frame origin.
 *   - omega is the body-frame angular velocity.
 *   - leverArm is the vector from the body-frame origin to the vehicle constraint
 *     frame origin, expressed in the body frame.
 *   - bRv is the orientation of the vehicle constraint frame
 *     (x forward, y lateral, z vertical) relative to the body frame.
 *
 * The forward speed is not constrained; combine this factor with a
 * wheel-odometry or other velocity measurement, see BodyVelocityFactor, to
 * observe it. The 2-D noise model is expressed in the vehicle constraint frame
 * (lateral, vertical).
 *
 * Pose3Calibration selects the estimated degrees of freedom. For Full(key),
 * supply additional constraints on unobservable components such as roll.
 * The single raw key overload retains its Vector3 lever-arm semantics.
 *
 * Pass a Vector3 key for the lever arm and/or a Vector2 [pitch, yaw] key
 * for the correction to a fixed reference orientation. The effective rotation
 * is mountRotation * Rz(yaw) * Ry(pitch). Use unwhitenedError(values)
 * to evaluate factors with calibration keys.
 *
 * Roll about the vehicle's forward axis is unobservable from NHC alone. Keeping
 * any coarse reference orientation (e.g. 90/180 degrees) in mountRotation and
 * estimating only a local [pitch, yaw] correction initialized
 * near [0, 0] removes that gauge freedom while preserving lateral/vertical axes
 * (supporting anisotropic noise) and standard PriorFactor<Vector2> /
 * BetweenFactor<Vector2>. At a solution with nonzero forward speed, yaw
 * sensitivity is proportional to cos(pitch) and vanishes at a +/-90-deg
 * correction pitch. Pitch and yaw of the constraint frame remain correlated
 * with errors in the body attitude, so other measurements must still constrain
 * the body attitude.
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
  Pose3Calibration calibration_ = Pose3Calibration::Fixed(Pose3());

 public:
  typedef std::shared_ptr<NhcFactor> shared_ptr;
  typedef NhcFactor This;

  /// Default constructor, for serialization only.
  NhcFactor()
      : angularVelocity_(Vector3::Zero()) {}

  ~NhcFactor() override = default;

  /**
   * Construct a constraint with fixed or estimated frame components.
   * @param poseKey Body pose in world coordinates.
   * @param velocityKey World-frame velocity of the body origin [m/s].
   * @param angularVelocity Body-frame angular velocity [rad/s].
   * @param calibration Vehicle constraint frame relative to the body.
   * @param model Lateral and vertical velocity noise [m/s].
   * @throws std::invalid_argument if a calibration key repeats a state key.
   */
  NhcFactor(Key poseKey, Key velocityKey, const Vector3& angularVelocity,
            const Pose3Calibration& calibration, const SharedNoiseModel& model);

  /**
   * Construct a constraint with a fixed vehicle frame.
   * @param poseKey Body pose in world coordinates.
   * @param velocityKey World-frame velocity of the body origin [m/s].
   * @param angularVelocity Body-frame angular velocity [rad/s].
   * @param body_P_vehicle Fixed vehicle frame in body coordinates [m].
   * @param model Lateral and vertical velocity noise [m/s].
   */
  NhcFactor(Key poseKey, Key velocityKey, const Vector3& angularVelocity,
            const Pose3& body_P_vehicle, const SharedNoiseModel& model)
      : NhcFactor(poseKey, velocityKey, angularVelocity,
                  Pose3Calibration::Fixed(body_P_vehicle), model) {}

  /**
   * Construct an NhcFactor with a fixed constraint-frame orientation.
   *
   * @param poseKey         key of the body pose wTb.
   * @param velocityKey     key of the world-frame velocity.
   * @param angularVelocity body-frame angular velocity [rad/s].
   * @param leverArm        body origin to constraint frame origin [m], body
   *                        frame.
   * @param model           2-D noise model (lateral, vertical) in the vehicle
   *                        constraint frame.
   * @param mountRotation   fixed constraint-frame orientation bRv.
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
      : NhcFactor(poseKey, velocityKey, angularVelocity,
                  Pose3Calibration::PitchYaw(pitchYawKey,
                                             Pose3(reference, leverArm)),
                  model) {}

  /// Estimate both the body-frame lever arm and the pitch/yaw correction.
  NhcFactor(Key poseKey, Key velocityKey, const Vector3& angularVelocity,
            Key leverArmKey, Key pitchYawKey, const SharedNoiseModel& model)
      : NhcFactor(poseKey, velocityKey, angularVelocity, leverArmKey,
                  pitchYawKey, Rot3(), model) {}
  NhcFactor(Key poseKey, Key velocityKey, const Vector3& angularVelocity,
            Key leverArmKey, Key pitchYawKey, const Rot3& reference,
            const SharedNoiseModel& model)
      : NhcFactor(poseKey, velocityKey, angularVelocity,
                  Pose3Calibration::TranslationPitchYaw(
                      leverArmKey, pitchYawKey, reference),
                  model) {}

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

  /// Return lateral and vertical velocity in the vehicle constraint frame.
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
  /// Fixed body-frame lever arm [m]. Throws if estimated.
  const Vector3& leverArm() const { return calibration_.translation(); }
  /// Reference orientation. Throws for a free rotation.
  const Rot3& mountRotation() const { return calibration_.referenceRotation(); }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int version) {
    if (version != 1 && version != 2)
      throw std::invalid_argument("Unsupported NHC archive version");
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
    ar& BOOST_SERIALIZATION_NVP(angularVelocity_);
    if (version == 2) {
      ar& BOOST_SERIALIZATION_NVP(calibration_);
      return;
    }
    if constexpr (ARCHIVE::is_loading::value) {
      loadVersionOne(ar);
    } else {
      throw std::invalid_argument("Cannot write NHC version 1 archives");
    }
  }

  // Version 1 stored separate arm and angle fields.
  template <class ARCHIVE>
  void loadVersionOne(ARCHIVE& ar) {
    Vector3 leverArm_;
    Rot3 mountRotation_;
    bool estimateArm_ = false, estimateAngles_ = false;
    ar& BOOST_SERIALIZATION_NVP(leverArm_);
    ar& BOOST_SERIALIZATION_NVP(mountRotation_);
    ar& BOOST_SERIALIZATION_NVP(estimateArm_);
    ar& BOOST_SERIALIZATION_NVP(estimateAngles_);
    if (estimateArm_ && estimateAngles_) {
      calibration_ = Pose3Calibration::TranslationPitchYaw(
          keys_.at(2), keys_.at(3), mountRotation_);
    } else if (estimateArm_) {
      calibration_ = Pose3Calibration::Translation(keys_.at(2), mountRotation_);
    } else {
      const Pose3 frame(mountRotation_, leverArm_);
      calibration_ = estimateAngles_
                         ? Pose3Calibration::PitchYaw(keys_.at(2), frame)
                         : Pose3Calibration::Fixed(frame);
    }
  }
#endif
};

/// traits
template <>
struct traits<NhcFactor> : public Testable<NhcFactor> {};

}  // namespace gtsam

#if GTSAM_ENABLE_BOOST_SERIALIZATION
BOOST_CLASS_VERSION(gtsam::NhcFactor, 2)
#endif
