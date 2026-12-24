/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   BodyVelocityFactor.h
 *  @brief  Factors for the measured velocity of a body-fixed sensor, with an
 *          optional estimated sensor pose and scale
 *  @author DLuminary
 *  @date   December 2026
 **/
#pragma once

#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>

#include <string>

namespace gtsam {

/**
 * Factor for the measured velocity of a sensor that is fixed to the body, such
 * as a Doppler radar, a Doppler velocity log (DVL), or wheel odometry:
 *
 *   v_sensor = nRb^T * v + omega x b_t_s      (body frame)
 *   error    = bRs^T * v_sensor - measured    (sensor frame)
 *
 * Frames and inputs:
 *   - The pose is the body (e.g. IMU) frame in the navigation frame, nTb; only
 *     its rotation nRb enters the error.
 *   - The velocity v is the navigation-frame velocity of the body origin. These
 *     are the variables of ImuFactor and CombinedImuFactor.
 *   - omega is the bias-corrected body-frame angular velocity.
 *   - body_P_sensor = (bRs, b_t_s) is the pose of the sensor in the body frame:
 *     its axes and its lever arm.
 *   - The measurement and its noise model are in the sensor frame. The velocity
 *     is relative to the navigation frame: a DVL must track the bottom, and a
 *     radar must use returns from static objects.
 *
 * The noise model says which components were measured: a component with zero
 * precision, as in noiseModel::Diagonal::Precisions, adds no information, but
 * its value must be finite. If the noise of the other components is correlated,
 * use noiseModel::Gaussian::SqrtInformation(R), where R^T * R is their
 * information, with zeros in the row and the column of the component to leave
 * out. Typical measurements are:
 *   - all three: a radar or DVL that reports its velocity, or a zero-velocity
 *     update;
 *   - forward only: a wheel speed;
 *   - lateral and vertical, both measured as zero: the non-holonomic constraint
 *     of NhcFactor, which should be preferred for that purpose.
 *
 * An unmeasured component still counts in dim(), e.g., for the inlier
 * thresholds of GncOptimizer. Its sigma is infinite, which Boost cannot read
 * back from text and XML archives, or from a Python pickle. A tiny precision
 * such as 1e-12 avoids that.
 *
 * Velocities b along k other directions, e.g., the beams of a DVL, reduce to
 * the same form, without loss for Gaussian noise, if three of the directions
 * are independent. Let D hold the directions in sensor axes as rows, and L be
 * the information matrix of b. The information is then D^T * L * D, and the
 * measurement is the weighted least-squares velocity
 * (D^T * L * D)^-1 * D^T * L * b. For fewer directions with independent noise,
 * or for a robust loss on each of them, use one BodyVelocityFactor per
 * direction: a sensor pose whose x-axis points along it, and a noise model that
 * measures only x.
 *
 * The sensor pose is a fixed constant here. Use BodyVelocityFactorCalib to
 * estimate it together with a scale.
 *
 * @ingroup navigation
 */
class GTSAM_EXPORT BodyVelocityFactor
    : public NoiseModelFactorT<Vector3, Pose3, Vector3> {
 private:
  typedef NoiseModelFactorT<Vector3, Pose3, Vector3> Base;

  /// Measured velocity of the sensor, sensor frame [m/s].
  Vector3 measured_ = Vector3::Zero();
  /// Body-frame angular velocity [rad/s].
  Vector3 angularVelocity_ = Vector3::Zero();
  /// Pose of the sensor in the body frame.
  Pose3 body_P_sensor_;

 public:
  using Base::evaluateError;

  typedef std::shared_ptr<BodyVelocityFactor> shared_ptr;
  typedef BodyVelocityFactor This;

  /// Default constructor, for serialization only.
  BodyVelocityFactor() = default;

  ~BodyVelocityFactor() override = default;

  /**
   * Construct a factor for the velocity of the body itself, i.e., for a sensor
   * at the body origin with the axes of the body.
   *
   * @param poseKey     key of the body pose nTb.
   * @param velocityKey key of the navigation-frame velocity of the body origin.
   * @param measured    velocity of the body in the body frame [m/s].
   * @param model       3-D noise model in the body frame.
   */
  BodyVelocityFactor(Key poseKey, Key velocityKey, const Vector3& measured,
                     const SharedNoiseModel& model);

  /**
   * Construct a factor for a sensor with a known pose in the body frame.
   *
   * @param poseKey         key of the body pose nTb.
   * @param velocityKey     key of the navigation-frame velocity of the body
   *                        origin.
   * @param measured        velocity of the sensor in the sensor frame [m/s].
   * @param model           3-D noise model in the sensor frame.
   * @param angularVelocity bias-corrected body-frame angular velocity [rad/s].
   * @param body_P_sensor   pose of the sensor in the body frame.
   */
  BodyVelocityFactor(Key poseKey, Key velocityKey, const Vector3& measured,
                     const SharedNoiseModel& model,
                     const Vector3& angularVelocity,
                     const Pose3& body_P_sensor);

  /**
   * Velocity of a body-fixed point in a frame fixed to the body,
   *   bRs^T * (nRb^T * velocity + angularVelocity x b_t_s),
   * the measurement model shared by the factors on body-frame velocities. The
   * Jacobians with respect to the poses are for right perturbations.
   *
   * @param pose            body pose nTb.
   * @param velocity        navigation-frame velocity of the body origin.
   * @param angularVelocity body-frame angular velocity.
   * @param body_P_sensor   pose (bRs, b_t_s) of the frame at the point.
   */
  static Vector3 SensorVelocity(const Pose3& pose, const Vector3& velocity,
                                const Vector3& angularVelocity,
                                const Pose3& body_P_sensor,
                                OptionalJacobian<3, 6> H_pose = {},
                                OptionalJacobian<3, 3> H_velocity = {},
                                OptionalJacobian<3, 6> H_body_P_sensor = {});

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

  /// Predicted minus measured velocity of the sensor, sensor frame.
  Vector3 evaluateError(const Pose3& pose, const Vector3& velocity,
                        OptionalMatrixType H_pose,
                        OptionalMatrixType H_velocity) const override;

  /// Measured velocity of the sensor, sensor frame [m/s].
  const Vector3& measured() const { return measured_; }
  /// Body-frame angular velocity [rad/s].
  const Vector3& angularVelocity() const { return angularVelocity_; }
  /// Pose of the sensor in the body frame.
  const Pose3& body_P_sensor() const { return body_P_sensor_; }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
    ar& BOOST_SERIALIZATION_NVP(measured_);
    ar& BOOST_SERIALIZATION_NVP(angularVelocity_);
    ar& BOOST_SERIALIZATION_NVP(body_P_sensor_);
  }
#endif
};

/// traits
template <>
struct traits<BodyVelocityFactor> : public Testable<BodyVelocityFactor> {};

/**
 * Body-velocity factor that also estimates how the sensor is mounted and how it
 * scales:
 *
 *   error = scale * bRs^T * (nRb^T * v + omega x b_t_s) - measured
 *
 * The two calibration variables are usually shared by all measurements of one
 * sensor:
 *   - body_P_sensor (Pose3), the pose of the sensor in the body frame;
 *   - scale (double), the ratio of the reported to the true velocity, one when
 *     the sensor is accurate.
 * They are separate because they behave differently: the mounting is constant,
 * whereas a scale can drift, e.g., with the speed of sound for a DVL or with
 * the surface for a radar. A drifting scale can be split into several variables
 * linked by BetweenFactor<double>.
 *
 * Give both variables a prior that states what is known about them, e.g., a
 * lever arm to a centimeter and the angles to a degree. The measurements alone
 * cannot tell them apart from the motion: a scale trades off against the speed,
 * and the mounting against the attitude. If the velocity of the sensor in body
 * axes is known, e.g., from GNSS and an IMU, a measurement of all three
 * components gives the scale and two mounting angles. The angle about the
 * direction of motion needs motion in a second direction of the body, e.g.,
 * sideways, and the lever arm needs rotation about at least two axes. With an
 * IMU alone, the acceleration has to vary, because a constant one looks like a
 * tilt.
 *
 * A forward speed alone, such as a wheel speed, says less. While the sensor
 * moves in one direction of the body, it only determines
 * scale * speed * cos(angle), with the angle between that direction and the
 * sensor axis. So it gives the scale only if speed * cos(angle) is known
 * independently and not zero. Otherwise the scale depends on the priors. A
 * planar radar has the same ambiguity with the angle between the motion and its
 * plane.
 *
 * Do not use this factor if all measured velocities are zero by assumption,
 * because they pull the scale toward zero. For the non-holonomic constraint,
 * use NhcFactorCalib.
 *
 * To leave a part out of the estimation, such as the scale or the lever arm,
 * hold it at its prior value with a small sigma, e.g., 1e-6.
 *
 * With a known body pose and velocity, and a unit scale, this factor is a
 * calibration of the sensor pose from known motion.
 *
 * @ingroup navigation
 */
class GTSAM_EXPORT BodyVelocityFactorCalib
    : public NoiseModelFactorT<Vector3, Pose3, Vector3, Pose3, double> {
 private:
  typedef NoiseModelFactorT<Vector3, Pose3, Vector3, Pose3, double> Base;

  /// Measured velocity of the sensor, sensor frame [m/s].
  Vector3 measured_ = Vector3::Zero();
  /// Body-frame angular velocity [rad/s].
  Vector3 angularVelocity_ = Vector3::Zero();

 public:
  using Base::evaluateError;

  typedef std::shared_ptr<BodyVelocityFactorCalib> shared_ptr;
  typedef BodyVelocityFactorCalib This;

  /// Default constructor, for serialization only.
  BodyVelocityFactorCalib() = default;

  ~BodyVelocityFactorCalib() override = default;

  /**
   * Construct a factor that estimates the sensor pose and the scale.
   *
   * @param poseKey         key of the body pose nTb.
   * @param velocityKey     key of the navigation-frame velocity of the body
   *                        origin.
   * @param sensorPoseKey   key of the sensor pose body_P_sensor (Pose3).
   * @param scaleKey        key of the scale (double).
   * @param measured        velocity of the sensor in the sensor frame [m/s].
   * @param model           3-D noise model in the sensor frame.
   * @param angularVelocity bias-corrected body-frame angular velocity [rad/s].
   *                        Without it, the effect of the lever arm would bias
   *                        the calibration.
   */
  BodyVelocityFactorCalib(Key poseKey, Key velocityKey, Key sensorPoseKey,
                          Key scaleKey, const Vector3& measured,
                          const SharedNoiseModel& model,
                          const Vector3& angularVelocity);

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

  /// Scaled predicted minus measured velocity of the sensor, sensor frame.
  Vector3 evaluateError(const Pose3& pose, const Vector3& velocity,
                        const Pose3& body_P_sensor, const double& scale,
                        OptionalMatrixType H_pose,
                        OptionalMatrixType H_velocity,
                        OptionalMatrixType H_body_P_sensor,
                        OptionalMatrixType H_scale) const override;

  /// Measured velocity of the sensor, sensor frame [m/s].
  const Vector3& measured() const { return measured_; }
  /// Body-frame angular velocity [rad/s].
  const Vector3& angularVelocity() const { return angularVelocity_; }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
    ar& BOOST_SERIALIZATION_NVP(measured_);
    ar& BOOST_SERIALIZATION_NVP(angularVelocity_);
  }
#endif
};

/// traits
template <>
struct traits<BodyVelocityFactorCalib>
    : public Testable<BodyVelocityFactorCalib> {};

}  // namespace gtsam
