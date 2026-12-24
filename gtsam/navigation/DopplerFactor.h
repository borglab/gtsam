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
#include <gtsam/navigation/GnssCommon.h>
#include <gtsam/navigation/GnssMeasurementFactor.h>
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
struct EpochPolicy<RangeRate> : EpochPolicyBase<RangeRate> {
  using ArmStates = std::tuple<Pose3, Vector3>;
  using Clocks = std::tuple<double, double>;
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
  auto clock(double previous, double current) const {
    return std::make_pair((current - previous) / dt,
                          std::array{-coefficient, coefficient});
  }

  /// Express the cached velocity coefficient in the velocity key's frame.
  static void prepare(RangeRate& model, const LeverArm& arm) {
    model.velocityGradient = arm.velocityGradient(model.velocityGradient);
  }

  /// Evaluate a single range-rate prediction with respect to antenna velocity.
  static double predict(const RangeRate& model, const Vector3& antenna,
                        double drift, const std::array<double, 0>&, Matrix13* H,
                        std::array<Matrix1, 0>*) {
    return model(antenna, drift, H);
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
class GTSAM_EXPORT DopplerFactor
    : public gnss::MeasurementFactor<gnss::RangeRate> {
 private:
  using Base = MeasurementFactor;

 public:
  typedef std::shared_ptr<DopplerFactor> shared_ptr;
  typedef DopplerFactor This;

  /** default constructor - only use for serialization */
  DopplerFactor() = default;
  ~DopplerFactor() override = default;

  /// Construct a batched DopplerFactor.
  DopplerFactor(
      Key velocityKey, Key clockBiasPrevKey, Key clockBiasCurrKey, double dt,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use the batched constructor and add().
  DopplerFactor(Key velocityKey, Key clockBiasPrevKey, Key clockBiasCurrKey,
                double measuredDoppler, double wavelength,
                const Point3& satellitePosition,
                const Point3& satelliteVelocity, const Point3& receiverPosition,
                double dt, double satelliteClockDrift = 0.0,
                const SharedNoiseModel& model = noiseModel::Unit::Create(1));
#endif

  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        std::make_shared<This>(*this));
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
    if (version != 1)
      throw std::invalid_argument("Unsupported GNSS archive version");
    Base::serializeBase(ar, *this);
    policy_.serializeInterval(ar);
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
    : public gnss::MeasurementFactor<gnss::RangeRate, true> {
 private:
  using Base = MeasurementFactor;

 public:
  typedef std::shared_ptr<DopplerFactorArm> shared_ptr;
  typedef DopplerFactorArm This;

  /** default constructor - only use for serialization */
  DopplerFactorArm() = default;
  ~DopplerFactorArm() override = default;

  /// Construct a range-rate batch with a fixed antenna velocity correction.
  DopplerFactorArm(
      Key poseKey, Key velocityKey, Key clockBiasPrevKey, Key clockBiasCurrKey,
      const gnss::LeverArm& arm, double dt,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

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

  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        std::make_shared<This>(*this));
  }

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Inspect epoch() instead.
  double measuredRangeRate() const;
  /// @deprecated Inspect epoch() instead.
  const Point3& lineOfSight() const;
#endif
  /// Epoch interval t_k - t_{k-1} [s].
  inline double dt() const { return policy_.dt; }
  /// Antenna configuration shared by all observations in this factor.
  const gnss::LeverArm& arm() const { return arm_; }

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use arm().b.
  const Point3& leverArm() const { return arm_.b; }
  /// @deprecated Use arm().ecef_T_nav.
  const std::optional<Pose3>& ecefTnav() const { return arm_.ecef_T_nav; }
#endif

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int version) {
    if (version != 1)
      throw std::invalid_argument("Unsupported GNSS archive version");
    Base::serializeBase(ar, *this);
    policy_.serializeInterval(ar);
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
struct EpochPolicy<InterSatRangeRate> : EpochPolicyBase<InterSatRangeRate> {
  using ArmStates = std::tuple<Pose3, Vector3>;
  using Clocks = std::tuple<>;

  /// Rotate the differenced coefficient once for a local velocity key.
  static void prepare(InterSatRangeRate& model, const LeverArm& arm) {
    model.velocityGradient = arm.velocityGradient(model.velocityGradient);
  }

  /// No shared clock term or clock derivatives.
  static auto clock() { return std::make_pair(0.0, std::array<double, 0>{}); }

  /// Evaluate a single differenced range-rate prediction.
  static double predict(const InterSatRangeRate& model, const Vector3& antenna,
                        double, const std::array<double, 0>&, Matrix13* H,
                        std::array<Matrix1, 0>*) {
    return model(antenna, H);
  }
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
    : public gnss::MeasurementFactor<gnss::InterSatRangeRate> {
 private:
  using Base = MeasurementFactor;

 public:
  typedef std::shared_ptr<SingleDifferenceDopplerFactor> shared_ptr;
  typedef SingleDifferenceDopplerFactor This;

  /// Default constructor - only use for serialization.
  SingleDifferenceDopplerFactor() = default;
  ~SingleDifferenceDopplerFactor() override = default;

  /// Construct a batched SingleDifferenceDopplerFactor.
  SingleDifferenceDopplerFactor(
      Key velocityKey,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use the batched constructor and add().
  SingleDifferenceDopplerFactor(
      Key velocityKey, double measuredDopplerRef, double measuredDopplerTarget,
      double wavelengthRef, double wavelengthTarget,
      const Point3& satellitePosRef, const Point3& satelliteVelRef,
      const Point3& satellitePosTarget, const Point3& satelliteVelTarget,
      const Point3& receiverPosition, double satelliteClkDriftRef = 0.0,
      double satelliteClkDriftTarget = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));
#endif

  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        std::make_shared<This>(*this));
  }

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Inspect epoch() instead.
  double offset() const;
  /// @deprecated Inspect epoch() instead.
  const Point3& velocityCoefficient() const;
#endif

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int version) {
    if (version != 1)
      throw std::invalid_argument("Unsupported GNSS archive version");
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
    : public gnss::MeasurementFactor<gnss::InterSatRangeRate, true> {
 private:
  using Base = MeasurementFactor;

 public:
  typedef std::shared_ptr<SingleDifferenceDopplerFactorArm> shared_ptr;
  typedef SingleDifferenceDopplerFactorArm This;

  /// Default constructor - only use for serialization.
  SingleDifferenceDopplerFactorArm() = default;
  ~SingleDifferenceDopplerFactorArm() override = default;

  /// Construct a range-rate batch with a fixed antenna velocity correction.
  SingleDifferenceDopplerFactorArm(
      Key poseKey, Key velocityKey, const gnss::LeverArm& arm,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use the batched constructor and add().
  SingleDifferenceDopplerFactorArm(
      Key poseKey, Key velocityKey, double measuredDopplerRef,
      double measuredDopplerTarget, double wavelengthRef,
      double wavelengthTarget, const Point3& satellitePosRef,
      const Point3& satelliteVelRef, const Point3& satellitePosTarget,
      const Point3& satelliteVelTarget, const Point3& receiverPosition,
      const gnss::LeverArm& arm, double satelliteClkDriftRef = 0.0,
      double satelliteClkDriftTarget = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));
#endif

  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        std::make_shared<This>(*this));
  }

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Inspect epoch() instead.
  double offset() const;
  /// @deprecated Inspect epoch() instead.
  const Point3& velocityCoefficient() const;
#endif
  /// Antenna configuration shared by all observations in this factor.
  const gnss::LeverArm& arm() const { return arm_; }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int version) {
    if (version != 1)
      throw std::invalid_argument("Unsupported GNSS archive version");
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

namespace gnss {

/// Evaluate range rates at zero receiver drift before eliminating the common term.
struct SatelliteDifferenceDopplerPolicy : RangePolicy<RangeRate, 0, true> {
  static void prepare(RangeRate& model, const LeverArm& arm) {
    EpochPolicy<RangeRate>::prepare(model, arm);
  }
};

template <bool Arm>
using SatelliteDifferenceDopplerBatch = ClockEliminatingMeasurementFactor<
    RangeRate, Arm, 0, SatelliteDifferenceDopplerPolicy,
    std::conditional_t<Arm, EpochPolicy<RangeRate>::ArmStates,
                       std::tuple<Vector3>>>;

}  // namespace gnss

/**
 * Estimate ECEF velocity from one epoch of satellite range rates.
 * Projection removes one common receiver drift after whitening. DoubleDifference
 * uses the first satellite as reference with shared-reference covariance.
 * Satellite clock drifts remain part of each RangeRate prediction.
 */
class GTSAM_EXPORT SatelliteDifferenceDopplerFactor
    : public gnss::SatelliteDifferenceDopplerBatch<false> {
  using Base = gnss::SatelliteDifferenceDopplerBatch<false>;

 public:
  using This = SatelliteDifferenceDopplerFactor;
  using shared_ptr = std::shared_ptr<This>;

  SatelliteDifferenceDopplerFactor() = default;

  /**
   * Construct an empty batch that eliminates the receiver clock drift.
   * In either mode, a Block estimator gives the whole batch one weight, and a
   * Scalar estimator gives each satellite its own.
   */
  explicit SatelliteDifferenceDopplerFactor(
      Key velocityKey,
      gnss::ClockElimination mode = gnss::ClockElimination::Projection,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base(velocityKey, mode, robust) {}

  /// Append one satellite's measured range rate and standard deviation (m/s).
  void add(const gnss::RangeRate& model, double measured, double sigma = 1.0) {
    this->addClockEliminated({}, model, measured, sigma);
  }

  NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<This>(*this);
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class Archive>
  void serialize(Archive& ar, unsigned int version) {
    if (version != 1)
      throw std::invalid_argument("Unsupported GNSS archive version");
    this->serializeClockBatch(ar, *this);
  }
#endif
};

template <>
struct traits<SatelliteDifferenceDopplerFactor>
    : public Testable<SatelliteDifferenceDopplerFactor> {};

/// Eliminate common drift using body pose, velocity and antenna lever arm.
class GTSAM_EXPORT SatelliteDifferenceDopplerFactorArm
    : public gnss::SatelliteDifferenceDopplerBatch<true> {
  using Base = gnss::SatelliteDifferenceDopplerBatch<true>;

 public:
  using This = SatelliteDifferenceDopplerFactorArm;
  using shared_ptr = std::shared_ptr<This>;

  SatelliteDifferenceDopplerFactorArm() = default;

  /**
   * Construct an empty batch that eliminates the receiver clock drift.
   * In either mode, a Block estimator gives the whole batch one weight, and a
   * Scalar estimator gives each satellite its own.
   */
  SatelliteDifferenceDopplerFactorArm(
      Key poseKey, Key velocityKey, const gnss::LeverArm& arm,
      gnss::ClockElimination mode = gnss::ClockElimination::Projection,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base({poseKey, velocityKey}, mode, robust, {arm}) {}

  /// Append one satellite's measured range rate and standard deviation (m/s).
  void add(const gnss::RangeRate& model, double measured, double sigma = 1.0) {
    this->addClockEliminated({}, model, measured, sigma);
  }

  NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<This>(*this);
  }

  /// Antenna configuration shared by all rows.
  const gnss::LeverArm& arm() const { return this->arm_; }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class Archive>
  void serialize(Archive& ar, unsigned int version) {
    if (version != 1)
      throw std::invalid_argument("Unsupported GNSS archive version");
    this->serializeClockBatch(ar, *this);
  }
#endif
};

template <>
struct traits<SatelliteDifferenceDopplerFactorArm>
    : public Testable<SatelliteDifferenceDopplerFactorArm> {};

}  // namespace gtsam

#if GTSAM_ENABLE_BOOST_SERIALIZATION
BOOST_CLASS_VERSION(gtsam::DopplerFactor, 1)
BOOST_CLASS_VERSION(gtsam::DopplerFactorArm, 1)
BOOST_CLASS_VERSION(gtsam::SingleDifferenceDopplerFactor, 1)
BOOST_CLASS_VERSION(gtsam::SingleDifferenceDopplerFactorArm, 1)
BOOST_CLASS_VERSION(gtsam::SatelliteDifferenceDopplerFactor, 1)
BOOST_CLASS_VERSION(gtsam::SatelliteDifferenceDopplerFactorArm, 1)
#endif
