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

#include <gtsam/base/std_optional_serialization.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/linear/LossFunctions.h>
#include <gtsam/navigation/GnssBatchedMeasurementFactor.h>
#include <gtsam/navigation/GnssCommon.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#include <cmath>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace gtsam {

namespace gnss {

/**
 * Difference two clock biases once per batch to estimate drift in s/s.
 *
 * The satellite state and nominal line of sight are fixed in each range-rate
 * model. Only the antenna velocity and the clock rate vary during optimization.
 */
template <>
struct Epoch<ClockDifference<RangeRate>> {
  using Input = Observation<RangeRate>;
  using ArmStates = std::tuple<Pose3, Vector3>;
  using Clocks = std::tuple<double, double>;
  double dt;           ///< Time between the two clock epochs in seconds.
  double coefficient;  ///< Range-rate derivative with respect to current bias.

  /// Cache the common clock derivative once for this epoch.
  Epoch(double interval = 1.0) : dt(interval) {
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
    if constexpr (Archive::is_loading::value) *this = Epoch(interval);
  }
#endif

  /// Print the clock interval.
  void print() const { gtsam::print(dt, "epoch interval dt (s): "); }

  /// Compare the time intervals used to estimate clock drift.
  bool equals(const Epoch& other, double tol) const {
    return traits<double>::Equals(dt, other.dt, tol);
  }

  /// Return drift in s/s and the range-rate derivatives w.r.t. both biases.
  auto clock(double previous, double current) const {
    return std::make_pair(
        ClockDifference<RangeRate>::Drift{(current - previous) / dt},
        std::array{-coefficient, coefficient});
  }

  /// Express the cached velocity coefficient in the velocity key's frame.
  static void prepare(Observation<ClockDifference<RangeRate>>& row,
                      const LeverArm& arm) {
    auto& g = row.model.rangeRate.velocityGradient;
    g = arm.velocityGradient(g);
  }

  /// Add the time interval shared by the epoch.
  Observation<ClockDifference<RangeRate>> observation(const Input& row) const {
    // Reuse the affine coefficients already computed from the satellite state.
    Observation<ClockDifference<RangeRate>> result;
    result.model.rangeRate = row.model;
    result.model.dt = dt;
    result.measured = row.measured;
    result.sigma = row.sigma;
    return result;
  }
};

}  // namespace gnss

/**
 * GNSS Doppler (range-rate) factor batching all satellites observed at one
 * epoch.
 *
 * Constrains the receiver ECEF velocity and the receiver clock drift, where
 * the drift is not a separate state but the time difference of the clock-bias
 * states at adjacent epochs:
 *
 *   error_i = e_i . (v_{s,i} - v_r)
 *           + c * ((dt_r(k) - dt_r(k-1)) / dt - ddt_{s,i})
 *           + sagnac_rate_i
 *           - (-lambda_i * Doppler_i)
 *
 * Construct with a vector of range-rate observations or incrementally via
 * add(). When an optional M-estimator is provided, per-satellite IRLS weights
 * are applied independently to each satellite residual so a single outlier
 * does not downweight clean satellites in the same epoch.
 *
 * Keys: [velocity (Vector3, m/s),
 *        receiver clock bias at epoch k-1 (double, s),
 *        receiver clock bias at epoch k   (double, s)].
 *
 * @ingroup navigation
 */
class GTSAM_EXPORT DopplerFactor : public gnss::BatchedMeasurementFactor<
                                       gnss::ClockDifference<gnss::RangeRate>> {
 private:
  using Base = BatchedMeasurementFactor;

 public:
  typedef std::shared_ptr<DopplerFactor> shared_ptr;
  typedef DopplerFactor This;

  /** default constructor - only use for serialization */
  DopplerFactor() = default;
  ~DopplerFactor() override = default;

  /// Construct a batched DopplerFactor from a vector of measurements.
  DopplerFactor(
      Key velocityKey, Key clockBiasPrevKey, Key clockBiasCurrKey, double dt,
      std::vector<gnss::Observation<gnss::RangeRate>> measurements = {},
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /**
   * Construct a single-satellite DopplerFactor (scalar convenience
   * constructor; prefer the batched constructor or add() for multi-satellite
   * epochs).
   */
  DopplerFactor(Key velocityKey, Key clockBiasPrevKey, Key clockBiasCurrKey,
                double measuredDoppler, double wavelength,
                const Point3& satellitePosition,
                const Point3& satelliteVelocity, const Point3& receiverPosition,
                double dt, double satelliteClockDrift = 0.0,
                const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        std::make_shared<This>(*this));
  }

  /// Unwhitened residual vector of size observations().size().
  Vector evaluateError(const Vector3& velocity, const double& clockBiasPrev,
                       const double& clockBiasCurr,
                       OptionalMatrixType Hvelocity = nullptr,
                       OptionalMatrixType HclockBiasPrev = nullptr,
                       OptionalMatrixType HclockBiasCurr = nullptr) const;

  /// Measured range rate (= -lambda * Doppler) [m/s] of the first measurement.
  double measuredRangeRate() const;
  /// Unit line-of-sight vector (receiver -> satellite) of the first measurement.
  const Point3& lineOfSight() const;
  /// Epoch interval t_k - t_{k-1} [s].
  inline double dt() const { return epoch_.dt; }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    Base::serializeBase(ar, *this);
    epoch_.serializeInterval(ar);
    Base::serializeObservations(ar);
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
 *   v_antenna = v_body + ecef_R_body * (omega x leverArm)
 *
 * in place of v_r, computed once per epoch for all satellites.
 *
 * With the optional ecef_T_nav transform the pose key is a local nav-frame
 * pose (e.g. ENU); `velocity` is then also nav-frame and rotated to ECEF by
 * ecef_R_nav, like the other lever-arm factors. Without it, both are ECEF.
 *
 * Keys: [pose (Pose3), velocity (Vector3, ECEF m/s; nav-frame with ecef_T_nav),
 *        clock bias k-1 (double, s), clock bias k (double, s)].
 *
 * @ingroup navigation
 */
class GTSAM_EXPORT DopplerFactorArm
    : public gnss::BatchedMeasurementFactor<
          gnss::ClockDifference<gnss::RangeRate>, true> {
 private:
  using Base = BatchedMeasurementFactor;

 public:
  typedef std::shared_ptr<DopplerFactorArm> shared_ptr;
  typedef DopplerFactorArm This;

  /** default constructor - only use for serialization */
  DopplerFactorArm() = default;
  ~DopplerFactorArm() override = default;

  /// Construct a batched DopplerFactorArm from measurements (ECEF pose key).
  DopplerFactorArm(
      Key poseKey, Key velocityKey, Key clockBiasPrevKey, Key clockBiasCurrKey,
      const Point3& leverArm, const Point3& angularVelocity, double dt,
      std::vector<gnss::Observation<gnss::RangeRate>> measurements = {},
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /// Construct a batched DopplerFactorArm from measurements (nav pose key).
  DopplerFactorArm(
      Key poseKey, Key velocityKey, Key clockBiasPrevKey, Key clockBiasCurrKey,
      const Point3& leverArm, const Pose3& ecef_T_nav,
      const Point3& angularVelocity, double dt,
      std::vector<gnss::Observation<gnss::RangeRate>> measurements = {},
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /**
   * Construct a single-satellite DopplerFactorArm with an ECEF pose key
   * (scalar convenience constructor).
   */
  DopplerFactorArm(Key poseKey, Key velocityKey, Key clockBiasPrevKey,
                   Key clockBiasCurrKey, double measuredDoppler,
                   double wavelength, const Point3& satellitePosition,
                   const Point3& satelliteVelocity,
                   const Point3& receiverPosition, const Point3& leverArm,
                   const Point3& angularVelocity, double dt,
                   double satelliteClockDrift = 0.0,
                   const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /**
   * Construct a single-satellite DopplerFactorArm with a local nav-frame pose
   * key + ecef_T_nav (scalar convenience constructor).
   */
  DopplerFactorArm(Key poseKey, Key velocityKey, Key clockBiasPrevKey,
                   Key clockBiasCurrKey, double measuredDoppler,
                   double wavelength, const Point3& satellitePosition,
                   const Point3& satelliteVelocity,
                   const Point3& receiverPosition, const Point3& leverArm,
                   const Pose3& ecef_T_nav, const Point3& angularVelocity,
                   double dt, double satelliteClockDrift = 0.0,
                   const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        std::make_shared<This>(*this));
  }

  /// Unwhitened residual vector of size observations().size().
  Vector evaluateError(const Pose3& pose, const Vector3& velocity,
                       const double& clockBiasPrev, const double& clockBiasCurr,
                       OptionalMatrixType Hpose = nullptr,
                       OptionalMatrixType Hvelocity = nullptr,
                       OptionalMatrixType HclockBiasPrev = nullptr,
                       OptionalMatrixType HclockBiasCurr = nullptr) const;

  /// Measured range rate (= -lambda * Doppler) [m/s] of the first measurement.
  double measuredRangeRate() const;
  /// Unit line-of-sight vector (receiver -> satellite) of the first measurement.
  const Point3& lineOfSight() const;
  /// Epoch interval t_k - t_{k-1} [s].
  inline double dt() const { return epoch_.dt; }
  /// Lever arm in the body frame [m].
  inline const Point3& leverArm() const { return arm_.b; }
  /// Optional ECEF-from-nav transform.
  inline const std::optional<Pose3>& ecefTnav() const {
    return arm_.ecef_T_nav;
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    Base::serializeBase(ar, *this);
    epoch_.serializeInterval(ar);
    ar& boost::serialization::make_nvp("bL_", arm_.b);
    ar& boost::serialization::make_nvp("ecef_T_nav_", arm_.ecef_T_nav);
    ar& boost::serialization::make_nvp("leverVel_", arm_.leverVelocity);
    Base::serializeObservations(ar);
  }
#endif
};

/// traits
template <>
struct traits<DopplerFactorArm> : public Testable<DopplerFactorArm> {};

namespace gnss {

/// Differencing satellites cancels the clock term.
template <>
struct Epoch<InterSat<RangeRate>> {
  using Input = Observation<InterSat<RangeRate>>;
  using ArmStates = std::tuple<Pose3, Vector3>;
  using Clocks = std::tuple<>;

  /// Rotate the differenced coefficient once for a local velocity key.
  static void prepare(Input& row, const LeverArm& arm) {
    auto& g = row.model.difference.velocityGradient;
    g = arm.velocityGradient(g);
  }

  /// The two rates have already been differenced.
  static Input observation(const Input& row) { return row; }

  /// No shared clock term or clock derivatives.
  static auto clock() { return std::make_pair(0.0, std::array<double, 0>{}); }
};

}  // namespace gnss

/**
 * Single-difference GNSS Doppler (range-rate) factor batching all satellite
 * pairs observed at one epoch.
 *
 * Each measurement forms the difference between two satellite range-rate
 * observations (reference - target), which cancels the receiver clock drift
 * and leaves the receiver ECEF velocity:
 *
 *   error_i = offset_i + velocityGradient_i . v_r
 *
 * Construct with a vector of satellite-pair observations or
 * incrementally via add(). Each pair is weighted independently by its own
 * sigma (a diagonal approximation that neglects off-diagonal covariance when
 * pairs share a reference satellite). When an optional M-estimator is provided,
 * per-measurement IRLS weights are applied independently to each residual so a
 * single outlier does not downweight clean pairs in the same epoch.
 *
 * Keys: [velocity (Vector3, ECEF m/s)].
 *
 * @ingroup navigation
 */
class GTSAM_EXPORT SingleDifferenceDopplerFactor
    : public gnss::BatchedMeasurementFactor<gnss::InterSat<gnss::RangeRate>> {
 private:
  using Base = BatchedMeasurementFactor;

 public:
  typedef std::shared_ptr<SingleDifferenceDopplerFactor> shared_ptr;
  typedef SingleDifferenceDopplerFactor This;

  /// Default constructor - only use for serialization.
  SingleDifferenceDopplerFactor() = default;
  ~SingleDifferenceDopplerFactor() override = default;

  /// Construct a batched SingleDifferenceDopplerFactor from measurements.
  SingleDifferenceDopplerFactor(
      Key velocityKey,
      std::vector<gnss::Observation<gnss::InterSat<gnss::RangeRate>>>
          measurements = {},
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /**
   * Construct a single-pair SingleDifferenceDopplerFactor (scalar convenience
   * constructor; prefer the batched constructor or add() for multi-pair
   * epochs).
   */
  SingleDifferenceDopplerFactor(
      Key velocityKey, double measuredDopplerRef, double measuredDopplerTarget,
      double wavelengthRef, double wavelengthTarget,
      const Point3& satellitePosRef, const Point3& satelliteVelRef,
      const Point3& satellitePosTarget, const Point3& satelliteVelTarget,
      const Point3& receiverPosition, double satelliteClkDriftRef = 0.0,
      double satelliteClkDriftTarget = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        std::make_shared<This>(*this));
  }

  /// Unwhitened residual vector of size observations().size().
  Vector evaluateError(const Vector3& velocity,
                       OptionalMatrixType Hvelocity = nullptr) const;

  /// v_r-independent range-rate term [m/s] of the first measurement.
  double offset() const;
  /// Coefficient of the receiver velocity of the first measurement.
  const Point3& velocityCoefficient() const;

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    Base::serializeBase(ar, *this);
    Base::serializeObservations(ar);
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
 * where `R` is the body attitude in ECEF (or ecef_R_nav when a local nav-frame
 * pose is supplied), computed once per epoch for all satellite pairs. The pose
 * enters only through its rotation. With omega = 0 the factor reduces to
 * SingleDifferenceDopplerFactor.
 *
 * Keys: [pose (Pose3), velocity (Vector3, ECEF m/s; nav-frame with
 * ecef_T_nav)].
 *
 * @ingroup navigation
 */
class GTSAM_EXPORT SingleDifferenceDopplerFactorArm
    : public gnss::BatchedMeasurementFactor<gnss::InterSat<gnss::RangeRate>,
                                            true> {
 private:
  using Base = BatchedMeasurementFactor;

 public:
  typedef std::shared_ptr<SingleDifferenceDopplerFactorArm> shared_ptr;
  typedef SingleDifferenceDopplerFactorArm This;

  /// Default constructor - only use for serialization.
  SingleDifferenceDopplerFactorArm() = default;
  ~SingleDifferenceDopplerFactorArm() override = default;

  /// Construct a batched SingleDifferenceDopplerFactorArm (ECEF pose key).
  SingleDifferenceDopplerFactorArm(
      Key poseKey, Key velocityKey, const Point3& leverArm,
      const Point3& angularVelocity,
      std::vector<gnss::Observation<gnss::InterSat<gnss::RangeRate>>>
          measurements = {},
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /// Construct a batched SingleDifferenceDopplerFactorArm (nav pose key).
  SingleDifferenceDopplerFactorArm(
      Key poseKey, Key velocityKey, const Point3& leverArm,
      const Pose3& ecef_T_nav, const Point3& angularVelocity,
      std::vector<gnss::Observation<gnss::InterSat<gnss::RangeRate>>>
          measurements = {},
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /// Construct a single-pair SingleDifferenceDopplerFactorArm with an ECEF
  /// body pose key (scalar convenience constructor).
  SingleDifferenceDopplerFactorArm(
      Key poseKey, Key velocityKey, double measuredDopplerRef,
      double measuredDopplerTarget, double wavelengthRef, double wavelengthTarget,
      const Point3& satellitePosRef, const Point3& satelliteVelRef,
      const Point3& satellitePosTarget, const Point3& satelliteVelTarget,
      const Point3& receiverPosition, const Point3& leverArm,
      const Point3& angularVelocity, double satelliteClkDriftRef = 0.0,
      double satelliteClkDriftTarget = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// Construct a single-pair SingleDifferenceDopplerFactorArm with a local
  /// nav-frame pose key and ecef_T_nav (scalar convenience constructor).
  SingleDifferenceDopplerFactorArm(
      Key poseKey, Key velocityKey, double measuredDopplerRef,
      double measuredDopplerTarget, double wavelengthRef, double wavelengthTarget,
      const Point3& satellitePosRef, const Point3& satelliteVelRef,
      const Point3& satellitePosTarget, const Point3& satelliteVelTarget,
      const Point3& receiverPosition, const Point3& leverArm,
      const Pose3& ecef_T_nav, const Point3& angularVelocity,
      double satelliteClkDriftRef = 0.0, double satelliteClkDriftTarget = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        std::make_shared<This>(*this));
  }

  /// Unwhitened residual vector of size observations().size().
  Vector evaluateError(const Pose3& pose, const Vector3& velocity,
                       OptionalMatrixType Hpose = nullptr,
                       OptionalMatrixType Hvelocity = nullptr) const;

  /// v-independent range-rate term [m/s] of the first measurement.
  double offset() const;
  /// Coefficient of the antenna velocity of the first measurement.
  const Point3& velocityCoefficient() const;
  /// Antenna lever arm in the body frame [m].
  inline const Point3& leverArm() const { return arm_.b; }
  /// Optional ECEF-from-nav transform.
  inline const std::optional<Pose3>& ecefTnav() const {
    return arm_.ecef_T_nav;
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    Base::serializeBase(ar, *this);
    ar& boost::serialization::make_nvp("arm_", arm_);
    Base::serializeObservations(ar);
  }
#endif
};

/// traits
template <>
struct traits<SingleDifferenceDopplerFactorArm>
    : public Testable<SingleDifferenceDopplerFactorArm> {};

}  // namespace gtsam
