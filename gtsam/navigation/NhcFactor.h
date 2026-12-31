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
#include <gtsam/nonlinear/NonlinearFactor.h>

#if GTSAM_ENABLE_BOOST_SERIALIZATION
#include <boost/serialization/version.hpp>
#endif

#include <stdexcept>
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
 *   v_vehicle = bRv^T * v_point                         (vehicle constraint
 * frame) error     = [v_vehicle.y, v_vehicle.z]              (2-vector)
 *
 * Frames and inputs:
 *   - The pose is the body frame in the world, wTb; only its
 *     rotation wRb enters the error.
 *   - The velocity is the world-frame velocity of the body-frame origin.
 *   - omega is the body-frame angular velocity.
 *   - leverArm is the vector from the body-frame origin to the vehicle
 * constraint frame origin, expressed in the body frame.
 *   - bRv is the orientation of the vehicle constraint frame
 *     (x forward, y lateral, z vertical) relative to the body frame.
 *
 * The forward speed is not constrained; combine this factor with a
 * wheel-odometry or other velocity measurement, see BodyVelocityFactor, to
 * observe it. The 2-D noise model is expressed in the vehicle constraint frame
 * (lateral, vertical).
 *
 * Pass the vehicle constraint frame as a fixed Pose3 or as the key of a
 * Pose3 variable. Roll about the forward axis is unobservable from ideal
 * non-holonomic motion alone. Use priors or independent measurements for
 * unobservable components. With unequal lateral and vertical noise, a free
 * roll can also rotate the residual into the less penalized direction.
 * Initialize the frame with its forward axis near the expected direction.
 *
 * @ingroup navigation
 */
class GTSAM_EXPORT NhcFactor : public NoiseModelFactor {
 private:
  typedef NoiseModelFactor Base;

  Vector3 angularVelocity_;  ///< body-frame angular velocity [rad/s]
  Pose3 body_P_vehicle_;     ///< Fixed vehicle frame in body coordinates.

 public:
  typedef std::shared_ptr<NhcFactor> shared_ptr;
  typedef NhcFactor This;

  /// Default constructor, for serialization only.
  NhcFactor() : angularVelocity_(Vector3::Zero()) {}

  ~NhcFactor() override = default;

  /**
   * Construct a constraint with a fixed vehicle frame.
   * @param poseKey Body pose in world coordinates.
   * @param velocityKey World-frame velocity of the body origin [m/s].
   * @param angularVelocity Body-frame angular velocity [rad/s].
   * @param body_P_vehicle Fixed vehicle frame in body coordinates [m].
   * @param model Lateral and vertical velocity noise [m/s].
   * @throws std::invalid_argument if the state keys coincide.
   */
  NhcFactor(Key poseKey, Key velocityKey, const Vector3& angularVelocity,
            const Pose3& body_P_vehicle, const SharedNoiseModel& model);

  /**
   * Construct a constraint with an estimated vehicle frame.
   * @param poseKey Body pose in world coordinates.
   * @param velocityKey World-frame velocity of the body origin [m/s].
   * @param angularVelocity Body-frame angular velocity [rad/s].
   * @param vehicleFrameKey Key of the vehicle frame Pose3 in body coordinates.
   * @param model Lateral and vertical velocity noise [m/s].
   * @throws std::invalid_argument if any input keys coincide.
   */
  NhcFactor(Key poseKey, Key velocityKey, const Vector3& angularVelocity,
            Key vehicleFrameKey, const SharedNoiseModel& model);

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
   * @throws std::invalid_argument if the state keys coincide.
   */
  NhcFactor(Key poseKey, Key velocityKey, const Vector3& angularVelocity,
            const Vector3& leverArm, const SharedNoiseModel& model,
            const Rot3& mountRotation = Rot3());

  using NoiseModelFactor::unwhitenedError;
  Vector unwhitenedError(const Values& values,
                         OptionalMatrixVecType H = nullptr) const override;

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
  /// For a keyed frame, use the overload taking a Pose3 or unwhitenedError.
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

  /// Evaluate the keyed constraint-frame model and its right-local Jacobians.
  Vector evaluateError(const Pose3& pose, const Vector3& velocity,
                       const Pose3& body_P_vehicle, OptionalMatrixType H_pose,
                       OptionalMatrixType H_velocity = nullptr,
                       OptionalMatrixType H_frame = nullptr) const;
  Vector evaluateError(const Pose3& pose, const Vector3& velocity,
                       const Pose3& body_P_vehicle) const {
    return evaluateError(pose, velocity, body_P_vehicle, nullptr);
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
  /// Vehicle constraint frame, available only when it is fixed.
  const Pose3& body_P_vehicle() const;
  /// Fixed body-frame lever arm.
  const Vector3& leverArm() const { return body_P_vehicle().translation(); }
  /// Fixed vehicle-constraint-frame orientation.
  const Rot3& mountRotation() const { return body_P_vehicle().rotation(); }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int version) {
    if (version != 5)
      throw std::invalid_argument("Unsupported NHC archive version");
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
    ar& BOOST_SERIALIZATION_NVP(angularVelocity_);
    ar& BOOST_SERIALIZATION_NVP(body_P_vehicle_);
  }
#endif
};

/// traits
template <>
struct traits<NhcFactor> : public Testable<NhcFactor> {};

}  // namespace gtsam

#if GTSAM_ENABLE_BOOST_SERIALIZATION
BOOST_CLASS_VERSION(gtsam::NhcFactor, 5)
#endif
