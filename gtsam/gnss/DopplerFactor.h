/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   DopplerFactor.h
 *  @brief  Header file for the GNSS Doppler (range-rate) factor
 *  @date   July 2026
 **/
#pragma once

#include <gtsam/geometry/Point3.h>
#include <gtsam/gnss/GnssCommon.h>
#include <gtsam/gnss/GnssMeasurementFactor.h>
#include <gtsam/linear/LossFunctions.h>
#include <gtsam/navigation/ImuBias.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#include <array>
#include <cmath>
#include <stdexcept>
#include <tuple>
#include <utility>

namespace gtsam {

namespace gnss {

/**
 * Difference two clock biases once per batch to estimate drift in s/s.
 *
 * The satellite state and nominal line of sight are fixed in each range-rate
 * model. Only the antenna velocity and the clock rate vary during optimization.
 */
template <>
struct EpochPolicy<RangeRate> : EpochPolicyBase<RangeRate> {
  using SharedScalars = std::tuple<double, double>;
  double dt;           ///< Time between the two clock epochs in seconds.
  double coefficient;  ///< Range-rate derivative with respect to current bias.

  /// Cache the common clock derivative once for this epoch.
  EpochPolicy(double interval = 1.0) : dt(interval) {
    if (!(dt > 0.0) || !std::isfinite(dt))
      throw std::invalid_argument("Doppler dt must be finite and positive");
    coefficient = C_LIGHT / dt;
  }

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  /// Archives store only the interval, not the derived coefficient.
  template <class Archive>
  void serializeInterval(Archive& ar) {
    double interval = dt;
    ar& boost::serialization::make_nvp("dt_", interval);
    if constexpr (Archive::is_loading::value) *this = EpochPolicy(interval);
  }
#endif

  /// Print the clock interval.
  void print() const { gtsam::print(dt, "epoch interval dt (s): "); }

  /// Compare the time intervals used to estimate clock drift.
  bool equals(const EpochPolicy& other, double tol) const {
    return traits<double>::Equals(dt, other.dt, tol);
  }

  /// Return drift in s/s and the range-rate derivatives w.r.t. both biases.
  auto sharedValues(double previous, double current) const {
    return std::make_pair((current - previous) / dt,
                          std::array{-coefficient, coefficient});
  }

  /// Evaluate a single range-rate prediction with respect to antenna velocity.
  static double predict(const RangeRate& model, const Vector3& antenna,
                        double drift, const std::array<double, 0>&, Matrix13* H,
                        std::array<Matrix1, 0>*) {
    return model(antenna, drift, H);
  }
};

/// Share the receiver clock drift itself and evaluate each range rate with
/// respect to the antenna position and velocity.
template <>
struct EpochPolicy<TransmitterRangeRate>
    : EpochPolicyBase<TransmitterRangeRate> {
  using SharedScalars = std::tuple<double>;
  static constexpr int antennaDimension = 6;

  /// Evaluate a range rate and its derivatives by position, then velocity.
  static double predict(const TransmitterRangeRate& model,
                        const Vector6& antenna, double drift,
                        const std::array<double, 0>&, Matrix16* H,
                        std::array<Matrix1, 0>*) {
    OptionalJacobian<1, 6> D(H);
    return model(antenna.head<3>(), antenna.tail<3>(), drift, D.cols<3>(0),
                 D.cols<3>(3));
  }
};

}  // namespace gnss

/**
 * GNSS Doppler (range-rate) factor batching all satellites observed at one
 * epoch.
 *
 * Constrains receiver velocity in ECEF or local navigation coordinates.
 * The clock drift comes from the two adjacent clock bias keys.
 *
 *   error_i = e_i . (v_{s,i} - v_r)
 *           + c * ((dt_r(k) - dt_r(k-1)) / dt - ddt_{s,i})
 *           + sagnac_rate_i
 *           - (-lambda_i * Doppler_i)
 *
 * Construct an empty batch with the receiver keys and time interval.
 * Call add(model, measured, sigma) for each satellite. Convert Doppler in Hz
 * to measured range rate in m/s as -wavelength * Doppler. Supply sigma in m/s.
 * The epoch retains the original ECEF models for reuse in other frames.
 * When an optional M-estimator is provided, per-satellite IRLS weights
 * are applied independently to each satellite residual so a single outlier
 * does not downweight clean satellites in the same epoch.
 *
 * Keys: [velocity (Vector3, m/s),
 *        receiver clock bias at epoch k-1 (double, s),
 *        receiver clock bias at epoch k   (double, s)].
 *
 * @ingroup gnss
 */
class GTSAM_EXPORT DopplerFactor
    : public gnss::VelocityMeasurementFactor<gnss::RangeRate> {
  using Base = VelocityMeasurementFactor;

 public:
  typedef std::shared_ptr<DopplerFactor> shared_ptr;
  typedef DopplerFactor This;

  /// Default constructor for serialization only.
  DopplerFactor() = default;
  ~DopplerFactor() override = default;

  /// Construct a batched DopplerFactor.
  DopplerFactor(
      Key velocityKey, Key clockBiasPrevKey, Key clockBiasCurrKey, double dt,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /**
   * Construct a batch for receiver states in a local navigation frame.
   * @param velocityKey Receiver velocity in navigation coordinates [m/s].
   * @param clockBiasPrevKey Previous receiver clock bias [s].
   * @param clockBiasCurrKey Current receiver clock bias [s].
   * @param dt Positive interval between clock epochs [s].
   * @param ecef_T_nav Fixed navigation-to-ECEF pose. Only rotation is used.
   * @param robust Optional robust estimator.
   * @throws std::invalid_argument if dt is nonpositive or nonfinite.
   */
  DopplerFactor(
      Key velocityKey, Key clockBiasPrevKey, Key clockBiasCurrKey, double dt,
      const Pose3& ecef_T_nav,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base({velocityKey, clockBiasPrevKey, clockBiasCurrKey}, ecef_T_nav,
             robust, {dt}) {}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use the batched constructor and add().
  DopplerFactor(Key velocityKey, Key clockBiasPrevKey, Key clockBiasCurrKey,
                double measuredDoppler, double wavelength,
                const Point3& satellitePosition,
                const Point3& satelliteVelocity, const Point3& receiverPosition,
                double dt, double satelliteClockDrift = 0.0,
                const SharedNoiseModel& model = noiseModel::Unit::Create(1));
#endif

  NonlinearFactor::shared_ptr clone() const override {
    return cloneBatch(*this);
  }

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Inspect epoch() instead.
  double measuredRangeRate() const;
  /// @deprecated Inspect epoch() instead.
  const Point3& lineOfSight() const;
#endif
  /// Epoch interval t_k - t_{k-1} [s].
  inline double dt() const { return policy_.dt; }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int version) {
    this->serializeBatch(ar, *this, version);
    policy_.serializeInterval(ar);
  }
#endif
};

/// traits
template <>
struct traits<DopplerFactor> : public Testable<DopplerFactor> {};

/**
 * Batched DopplerFactor with a kinematic lever-arm correction, keyed on a body
 * Pose3.
 *
 * When the body rotates at angular rate omega, the antenna moves relative to
 * the body origin, so the range-rate error uses
 *
 *   v_antenna = v_origin + R * (omega x leverArm)
 *
 * in place of v_r, computed once per epoch for all satellites.
 *
 * R maps body vectors into the frame of the body-origin velocity. For local
 * states, the factor rotates the resulting antenna velocity into ECEF once
 * before evaluating the observations. The translation in ecef_T_nav has no
 * effect on the velocity.
 *
 * Keys: [pose (Pose3), velocity (Vector3, ECEF m/s; nav-frame with ecef_T_nav),
 *        clock bias k-1 (double, s), clock bias k (double, s)].
 *
 * @ingroup gnss
 */
class GTSAM_EXPORT DopplerFactorArm
    : public gnss::PoseVelocityMeasurementFactor<gnss::RangeRate> {
  using Base = PoseVelocityMeasurementFactor;

 public:
  typedef std::shared_ptr<DopplerFactorArm> shared_ptr;
  typedef DopplerFactorArm This;

  /// Default constructor for serialization only.
  DopplerFactorArm() = default;
  ~DopplerFactorArm() override = default;

  /// Construct a range-rate batch with a fixed antenna velocity correction.
  DopplerFactorArm(
      Key poseKey, Key velocityKey, Key clockBiasPrevKey, Key clockBiasCurrKey,
      const gnss::LeverArm& arm, double dt,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /**
   * Construct a batch for receiver states in a local navigation frame.
   * @param poseKey Body pose in the navigation frame [m].
   * @param velocityKey Receiver velocity in navigation coordinates [m/s].
   * @param clockBiasPrevKey Previous receiver clock bias [s].
   * @param clockBiasCurrKey Current receiver clock bias [s].
   * @param arm Body-frame antenna geometry for this epoch.
   * @param dt Positive interval between clock epochs [s].
   * @param ecef_T_nav Fixed navigation-to-ECEF pose. Only rotation is used.
   * @param robust Optional robust estimator.
   * @throws std::invalid_argument if dt is nonpositive or nonfinite.
   */
  DopplerFactorArm(
      Key poseKey, Key velocityKey, Key clockBiasPrevKey, Key clockBiasCurrKey,
      const gnss::LeverArm& arm, double dt, const Pose3& ecef_T_nav,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base({poseKey, velocityKey, clockBiasPrevKey, clockBiasCurrKey},
             ecef_T_nav, robust, arm, {dt}) {}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use the batched constructor and add().
  DopplerFactorArm(Key poseKey, Key velocityKey, Key clockBiasPrevKey,
                   Key clockBiasCurrKey, double measuredDoppler,
                   double wavelength, const Point3& satellitePosition,
                   const Point3& satelliteVelocity,
                   const Point3& receiverPosition, const gnss::LeverArm& arm,
                   double dt, double satelliteClockDrift = 0.0,
                   const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// @deprecated Use the batched constructor and add().
  DopplerFactorArm(Key poseKey, Key velocityKey, Key clockBiasPrevKey,
                   Key clockBiasCurrKey, double measuredDoppler,
                   double wavelength, const Point3& satellitePosition,
                   const Point3& satelliteVelocity,
                   const Point3& receiverPosition, const Point3& leverArm,
                   const Point3& angularVelocity, double dt,
                   double satelliteClockDrift = 0.0,
                   const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// @deprecated Use the batched constructor and add().
  DopplerFactorArm(Key poseKey, Key velocityKey, Key clockBiasPrevKey,
                   Key clockBiasCurrKey, double measuredDoppler,
                   double wavelength, const Point3& satellitePosition,
                   const Point3& satelliteVelocity,
                   const Point3& receiverPosition, const Point3& leverArm,
                   const Pose3& ecef_T_nav, const Point3& angularVelocity,
                   double dt, double satelliteClockDrift = 0.0,
                   const SharedNoiseModel& model = noiseModel::Unit::Create(1));
#endif

  NonlinearFactor::shared_ptr clone() const override {
    return cloneBatch(*this);
  }

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Inspect epoch() instead.
  double measuredRangeRate() const;
  /// @deprecated Inspect epoch() instead.
  const Point3& lineOfSight() const;
#endif
  /// Epoch interval t_k - t_{k-1} [s].
  inline double dt() const { return policy_.dt; }

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use arm().b.
  const Point3& leverArm() const { return arm_.b; }
#endif

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int version) {
    this->serializeBatch(ar, *this, version);
    policy_.serializeInterval(ar);
  }
#endif
};

/// traits
template <>
struct traits<DopplerFactorArm> : public Testable<DopplerFactorArm> {};

/**
 * Single-difference Doppler factor for one epoch of satellite range rates.
 * The first satellite is the reference. The n - 1 differences share its noise.
 *
 * Keys: [velocity (Vector3, m/s in ECEF or the navigation frame)].
 *
 * @ingroup gnss
 */
class GTSAM_EXPORT SingleDifferenceDopplerFactor
    : public gnss::VelocityMeasurementFactor<
          gnss::RangeRate, std::tuple<>,
          gnss::RangePolicy<gnss::RangeRate, 0, true>,
          gnss::ReferenceDifferences> {
  using Base = VelocityMeasurementFactor;

 public:
  typedef std::shared_ptr<SingleDifferenceDopplerFactor> shared_ptr;
  typedef SingleDifferenceDopplerFactor This;

  /// Default constructor - only use for serialization.
  SingleDifferenceDopplerFactor() = default;
  ~SingleDifferenceDopplerFactor() override = default;

  /**
   * Construct an empty batch. The first satellite supplies the reference.
   *
   * @param velocityKey Receiver velocity in m/s.
   * @param robust Optional estimator. Block weights the batch and Scalar
   *     weights individual satellites with positive observation sigmas.
   */
  SingleDifferenceDopplerFactor(
      Key velocityKey,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base({velocityKey}, robust) {}

  /**
   * Construct a batch for receiver states in a local navigation frame.
   * @param velocityKey Receiver velocity in navigation coordinates [m/s].
   * @param ecef_T_nav Fixed navigation-to-ECEF transform [m].
   * @param robust Optional robust estimator.
   */
  SingleDifferenceDopplerFactor(
      Key velocityKey, const Pose3& ecef_T_nav,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base({velocityKey}, ecef_T_nav, robust) {}

  NonlinearFactor::shared_ptr clone() const override {
    return cloneBatch(*this);
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int version) {
    this->serializeBatch(ar, *this, version);
  }
#endif
};

/// traits
template <>
struct traits<SingleDifferenceDopplerFactor>
    : public Testable<SingleDifferenceDopplerFactor> {};

/**
 * Batched SingleDifferenceDopplerFactor with a kinematic lever-arm correction.
 *
 * The antenna velocity is
 *
 *   v_antenna = v_body + R * (omega x leverArm)
 *
 * where `R` rotates from body coordinates into the velocity key frame
 * (ECEF or local navigation coordinates). The pose
 * enters only through its rotation. With omega = 0 the factor reduces to
 * SingleDifferenceDopplerFactor.
 *
 * Keys: [pose (Pose3), velocity (Vector3, ECEF m/s; nav-frame with
 * ecef_T_nav)].
 *
 * @ingroup gnss
 */
class GTSAM_EXPORT SingleDifferenceDopplerFactorArm
    : public gnss::PoseVelocityMeasurementFactor<
          gnss::RangeRate, std::tuple<>,
          gnss::RangePolicy<gnss::RangeRate, 0, true>,
          gnss::ReferenceDifferences> {
  using Base = PoseVelocityMeasurementFactor;

 public:
  typedef std::shared_ptr<SingleDifferenceDopplerFactorArm> shared_ptr;
  typedef SingleDifferenceDopplerFactorArm This;

  /// Default constructor - only use for serialization.
  SingleDifferenceDopplerFactorArm() = default;
  ~SingleDifferenceDopplerFactorArm() override = default;

  /**
   * Construct an empty batch. The first satellite supplies the reference.
   *
   * @param poseKey Body pose in ECEF.
   * @param velocityKey Receiver velocity in m/s.
   * @param arm Body-frame antenna geometry for this epoch.
   * @param robust Optional estimator. Block weights the batch and Scalar
   *     weights individual satellites with positive observation sigmas.
   */
  SingleDifferenceDopplerFactorArm(
      Key poseKey, Key velocityKey, const gnss::LeverArm& arm,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base({poseKey, velocityKey}, robust, arm) {}

  /**
   * Construct a batch for receiver states in a local navigation frame.
   * @param poseKey Body pose in the navigation frame [m].
   * @param velocityKey Receiver velocity in navigation coordinates [m/s].
   * @param arm Body-frame antenna geometry for this epoch.
   * @param ecef_T_nav Fixed navigation-to-ECEF transform [m].
   * @param robust Optional robust estimator.
   */
  SingleDifferenceDopplerFactorArm(
      Key poseKey, Key velocityKey, const gnss::LeverArm& arm,
      const Pose3& ecef_T_nav,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base({poseKey, velocityKey}, ecef_T_nav, robust, arm) {}

  NonlinearFactor::shared_ptr clone() const override {
    return cloneBatch(*this);
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int version) {
    this->serializeBatch(ar, *this, version);
  }
#endif
};

/// traits
template <>
struct traits<SingleDifferenceDopplerFactorArm>
    : public Testable<SingleDifferenceDopplerFactorArm> {};

/**
 * Position and velocity of a receiver from Doppler shifts (range rates).
 *
 * DopplerFactor fixes a nominal receiver position and estimates the velocity,
 * which suits GNSS. This factor also depends on the position, so the Doppler
 * shifts of satellites in low Earth orbit or of transmitters on the ground can
 * locate the receiver. The state of each transmitter is known. The receiver
 * clock drift is a variable of its own, which matches the drift key of
 * TwoStateClockFactorScalar.
 *
 * Construct an empty batch and call add(model, measured, sigma) for each
 * transmitter, with measured range rates of -wavelength * Doppler in m/s.
 *
 * Keys: [position (Point3, m), velocity (Vector3, m/s),
 *        receiver clock drift (double, s/s)].
 *
 * @ingroup gnss
 */
class GTSAM_EXPORT DopplerPositionFactor
    : public gnss::PositionVelocityMeasurementFactor<
          gnss::TransmitterRangeRate> {
  using Base = PositionVelocityMeasurementFactor;

 public:
  typedef std::shared_ptr<DopplerPositionFactor> shared_ptr;
  typedef DopplerPositionFactor This;

  /// Default constructor for serialization only.
  DopplerPositionFactor() = default;

  /**
   * Construct an empty batch for receiver states in ECEF.
   * @param positionKey Receiver position [m].
   * @param velocityKey Receiver velocity [m/s].
   * @param clockDriftKey Receiver clock drift [s/s].
   * @param robust Optional robust estimator.
   */
  DopplerPositionFactor(
      Key positionKey, Key velocityKey, Key clockDriftKey,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base({positionKey, velocityKey, clockDriftKey}, robust) {}

  /**
   * Construct an empty batch for states in a local navigation frame.
   * @param positionKey Receiver position [m].
   * @param velocityKey Receiver velocity [m/s].
   * @param clockDriftKey Receiver clock drift [s/s].
   * @param ecef_T_nav Fixed navigation-to-ECEF transform.
   * @param robust Optional robust estimator.
   */
  DopplerPositionFactor(
      Key positionKey, Key velocityKey, Key clockDriftKey,
      const Pose3& ecef_T_nav,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base({positionKey, velocityKey, clockDriftKey}, ecef_T_nav, robust) {}

  NonlinearFactor::shared_ptr clone() const override {
    return cloneBatch(*this);
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int version) {
    this->serializeBatch(ar, *this, version);
  }
#endif
};

/// traits
template <>
struct traits<DopplerPositionFactor> : public Testable<DopplerPositionFactor> {
};

/**
 * DopplerPositionFactor for an antenna on a rigid body.
 *
 * The lever arm adds the velocity from the rotation of the body.
 *
 * Keys: [body pose (Pose3), body velocity (Vector3, m/s),
 *        receiver clock drift (double, s/s)].
 *
 * @ingroup gnss
 */
class GTSAM_EXPORT DopplerPositionFactorArm
    : public gnss::PoseVelocityMeasurementFactor<gnss::TransmitterRangeRate> {
  using Base = PoseVelocityMeasurementFactor;

 public:
  typedef std::shared_ptr<DopplerPositionFactorArm> shared_ptr;
  typedef DopplerPositionFactorArm This;

  /// Default constructor for serialization only.
  DopplerPositionFactorArm() = default;

  /**
   * Construct an empty batch for body states in ECEF.
   * @param poseKey Body pose [m].
   * @param velocityKey Body velocity [m/s].
   * @param clockDriftKey Receiver clock drift [s/s].
   * @param arm Body-frame antenna geometry for this epoch.
   * @param robust Optional robust estimator.
   */
  DopplerPositionFactorArm(
      Key poseKey, Key velocityKey, Key clockDriftKey,
      const gnss::LeverArm& arm,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base({poseKey, velocityKey, clockDriftKey}, robust, arm) {}

  /**
   * Construct an empty batch for body states in a local navigation frame.
   * @param poseKey Body pose [m].
   * @param velocityKey Body velocity [m/s].
   * @param clockDriftKey Receiver clock drift [s/s].
   * @param arm Body-frame antenna geometry for this epoch.
   * @param ecef_T_nav Fixed navigation-to-ECEF transform.
   * @param robust Optional robust estimator.
   */
  DopplerPositionFactorArm(
      Key poseKey, Key velocityKey, Key clockDriftKey,
      const gnss::LeverArm& arm, const Pose3& ecef_T_nav,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base({poseKey, velocityKey, clockDriftKey}, ecef_T_nav, robust, arm) {}

  NonlinearFactor::shared_ptr clone() const override {
    return cloneBatch(*this);
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int version) {
    this->serializeBatch(ar, *this, version);
  }
#endif
};

/// traits
template <>
struct traits<DopplerPositionFactorArm>
    : public Testable<DopplerPositionFactorArm> {};

/**
 * Range rates at a displaced antenna using the current IMU gyroscope bias.
 *
 * Construct the lever arm with the raw inertial gyro measurement at the
 * observation epoch. The factor subtracts gyro bias and Earth rotation before
 * predicting antenna velocity. The accelerometer bias has no direct effect.
 * Include gyro measurement uncertainty in the observation noise as needed.
 *
 * @ingroup gnss
 */
class GTSAM_EXPORT DopplerPositionFactorArmBias
    : public gnss::MeasurementFactor<
          gnss::TransmitterRangeRate,
          std::tuple<Pose3, Vector3, imuBias::ConstantBias>, std::tuple<double>,
          gnss::EpochPolicy<gnss::TransmitterRangeRate>> {
  using Base = MeasurementFactor;
  gnss::LeverArm arm_;

  Vector6 antennaState(const Pose3& pose, const Vector3& velocity,
                       const imuBias::ConstantBias& bias,
                       ReceiverJacobians* H) const override;

 public:
  /// Default constructor for serialization only.
  DopplerPositionFactorArmBias() = default;

  /**
   * Construct an empty batch for body states in ECEF.
   * @param poseKey Body pose in ECEF [m].
   * @param velocityKey Body origin velocity in ECEF [m/s].
   * @param biasKey IMU bias in body axes [m/s^2, rad/s].
   * @param clockDriftKey Receiver clock drift [s/s].
   * @param arm Body offset [m] with raw body angular rate [rad/s].
   * @param robust Optional robust estimator.
   * @throws std::invalid_argument if any keys coincide.
   */
  DopplerPositionFactorArmBias(
      Key poseKey, Key velocityKey, Key biasKey, Key clockDriftKey,
      const gnss::LeverArm& arm,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base({poseKey, velocityKey, biasKey, clockDriftKey}, robust),
        arm_(arm) {}

  /**
   * Construct an empty batch for body states in a fixed navigation frame.
   * @param poseKey Body pose in the navigation frame [m].
   * @param velocityKey Body origin velocity in the navigation frame [m/s].
   * @param biasKey IMU bias in body axes [m/s^2, rad/s].
   * @param clockDriftKey Receiver clock drift [s/s].
   * @param arm Body offset [m] with raw body angular rate [rad/s].
   * @param ecef_T_nav Fixed navigation-to-ECEF transform.
   * @param robust Optional robust estimator.
   * @throws std::invalid_argument if any keys coincide.
   */
  DopplerPositionFactorArmBias(
      Key poseKey, Key velocityKey, Key biasKey, Key clockDriftKey,
      const gnss::LeverArm& arm, const Pose3& ecef_T_nav,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base({poseKey, velocityKey, biasKey, clockDriftKey}, ecef_T_nav,
             robust),
        arm_(arm) {}

  /// Return the input arm before bias and Earth-rate correction.
  const gnss::LeverArm& arm() const { return arm_; }

  /// Return a completed copy of the batch.
  NonlinearFactor::shared_ptr clone() const override {
    return cloneBatch(*this);
  }

  /// Compare the receiver, observations and raw lever-arm data.
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override;

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int version) {
    serializeBatch(ar, *this, version, &arm_);
  }
#endif
};

/// Testable traits for bias-aware Doppler batches.
template <>
struct traits<DopplerPositionFactorArmBias>
    : public Testable<DopplerPositionFactorArmBias> {};

/**
 * DopplerPositionFactor without the receiver clock drift (FDOA).
 *
 * As in SingleDifferenceDopplerFactor, the first transmitter is the reference.
 * Subtracting each other one from it eliminates the receiver clock drift.
 *
 * Keys: [position (Point3, m), velocity (Vector3, m/s)].
 *
 * @ingroup gnss
 */
class GTSAM_EXPORT SingleDifferenceDopplerPositionFactor
    : public gnss::PositionVelocityMeasurementFactor<
          gnss::TransmitterRangeRate, std::tuple<>,
          gnss::EpochPolicy<gnss::TransmitterRangeRate>,
          gnss::ReferenceDifferences> {
  using Base = PositionVelocityMeasurementFactor;

 public:
  typedef std::shared_ptr<SingleDifferenceDopplerPositionFactor> shared_ptr;
  typedef SingleDifferenceDopplerPositionFactor This;

  /// Default constructor for serialization only.
  SingleDifferenceDopplerPositionFactor() = default;

  /**
   * Construct an empty batch for receiver states in ECEF.
   * @param positionKey Receiver position [m].
   * @param velocityKey Receiver velocity [m/s].
   * @param robust Optional robust estimator.
   */
  SingleDifferenceDopplerPositionFactor(
      Key positionKey, Key velocityKey,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base({positionKey, velocityKey}, robust) {}

  /**
   * Construct an empty batch for states in a local navigation frame.
   * @param positionKey Receiver position [m].
   * @param velocityKey Receiver velocity [m/s].
   * @param ecef_T_nav Fixed navigation-to-ECEF transform.
   * @param robust Optional robust estimator.
   */
  SingleDifferenceDopplerPositionFactor(
      Key positionKey, Key velocityKey, const Pose3& ecef_T_nav,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base({positionKey, velocityKey}, ecef_T_nav, robust) {}

  NonlinearFactor::shared_ptr clone() const override {
    return cloneBatch(*this);
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int version) {
    this->serializeBatch(ar, *this, version);
  }
#endif
};

/// traits
template <>
struct traits<SingleDifferenceDopplerPositionFactor>
    : public Testable<SingleDifferenceDopplerPositionFactor> {};

/**
 * SingleDifferenceDopplerPositionFactor for an antenna on a rigid body.
 *
 * The lever arm adds the velocity from the rotation of the body.
 *
 * Keys: [body pose (Pose3), body velocity (Vector3, m/s)].
 *
 * @ingroup gnss
 */
class GTSAM_EXPORT SingleDifferenceDopplerPositionFactorArm
    : public gnss::PoseVelocityMeasurementFactor<
          gnss::TransmitterRangeRate, std::tuple<>,
          gnss::EpochPolicy<gnss::TransmitterRangeRate>,
          gnss::ReferenceDifferences> {
  using Base = PoseVelocityMeasurementFactor;

 public:
  typedef std::shared_ptr<SingleDifferenceDopplerPositionFactorArm> shared_ptr;
  typedef SingleDifferenceDopplerPositionFactorArm This;

  /// Default constructor for serialization only.
  SingleDifferenceDopplerPositionFactorArm() = default;

  /**
   * Construct an empty batch for body states in ECEF.
   * @param poseKey Body pose [m].
   * @param velocityKey Body velocity [m/s].
   * @param arm Body-frame antenna geometry for this epoch.
   * @param robust Optional robust estimator.
   */
  SingleDifferenceDopplerPositionFactorArm(
      Key poseKey, Key velocityKey, const gnss::LeverArm& arm,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base({poseKey, velocityKey}, robust, arm) {}

  /**
   * Construct an empty batch for body states in a local navigation frame.
   * @param poseKey Body pose [m].
   * @param velocityKey Body velocity [m/s].
   * @param arm Body-frame antenna geometry for this epoch.
   * @param ecef_T_nav Fixed navigation-to-ECEF transform.
   * @param robust Optional robust estimator.
   */
  SingleDifferenceDopplerPositionFactorArm(
      Key poseKey, Key velocityKey, const gnss::LeverArm& arm,
      const Pose3& ecef_T_nav,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base({poseKey, velocityKey}, ecef_T_nav, robust, arm) {}

  NonlinearFactor::shared_ptr clone() const override {
    return cloneBatch(*this);
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int version) {
    this->serializeBatch(ar, *this, version);
  }
#endif
};

/// traits
template <>
struct traits<SingleDifferenceDopplerPositionFactorArm>
    : public Testable<SingleDifferenceDopplerPositionFactorArm> {};

}  // namespace gtsam

#if GTSAM_ENABLE_BOOST_SERIALIZATION
BOOST_CLASS_VERSION(gtsam::DopplerFactor, 5)
BOOST_CLASS_VERSION(gtsam::DopplerFactorArm, 4)
BOOST_CLASS_VERSION(gtsam::SingleDifferenceDopplerFactor, 7)
BOOST_CLASS_VERSION(gtsam::SingleDifferenceDopplerFactorArm, 7)
BOOST_CLASS_VERSION(gtsam::DopplerPositionFactor, 1)
BOOST_CLASS_VERSION(gtsam::DopplerPositionFactorArm, 1)
BOOST_CLASS_VERSION(gtsam::SingleDifferenceDopplerPositionFactor, 1)
BOOST_CLASS_VERSION(gtsam::SingleDifferenceDopplerPositionFactorArm, 1)
#endif
