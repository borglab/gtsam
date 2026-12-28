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
#include <gtsam/gnss/GnssCommon.h>
#include <gtsam/gnss/GnssMeasurementFactor.h>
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

  /// Evaluate a single range-rate prediction with respect to antenna velocity.
  static double predict(const RangeRate& model, const Vector3& antenna,
                        double drift, const std::array<double, 0>&, Matrix13* H,
                        std::array<Matrix1, 0>*) {
    return model(antenna, drift, H);
  }
};

#if GTSAM_ENABLE_BOOST_SERIALIZATION
namespace internal {

// Local Doppler archives previously stored gradients in the receiver frame.
// Recover the ECEF observation after both the epoch and the frame have loaded.
inline void restoreEcefRates(Epoch<RangeRate>& epoch,
                             const std::optional<Pose3>& ecef_T_nav) {
  if (!ecef_T_nav) return;
  Epoch<RangeRate> restored(epoch.robust());
  for (size_t i = 0; i < epoch.size(); ++i) {
    RangeRate model = epoch.model(i);
    model.velocityGradient =
        ecef_T_nav->rotation().rotate(model.velocityGradient);
    restored.push(model, epoch.measured(i), epoch.sigma(i), i == 0);
  }
  epoch = std::move(restored);
}

}  // namespace internal
#endif

}  // namespace gnss

/**
 * GNSS Doppler (range-rate) factor batching all satellites observed at one
 * epoch.
 *
 * Constrains receiver velocity in ECEF or local navigation coordinates and
 * the receiver clock drift, where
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
    if (version != 2 && version != 3)
      throw std::invalid_argument("Unsupported GNSS archive version");
    Base::serializeBase(ar, *this);
    policy_.serializeInterval(ar);
    ar& BOOST_SERIALIZATION_NVP(ecef_T_nav_);
    Base::serializeObservations(ar);
    if constexpr (ARCHIVE::is_loading::value) {
      if (version == 2) gnss::internal::restoreEcefRates(epoch_, ecef_T_nav_);
    }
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
#endif

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int version) {
    if (version != 1 && version != 2)
      throw std::invalid_argument("Unsupported GNSS archive version");
    Base::serializeBase(ar, *this);
    policy_.serializeInterval(ar);
    ar& boost::serialization::make_nvp("bL_", arm_.b);
    ar& boost::serialization::make_nvp("ecef_T_nav_", ecef_T_nav_);
    ar& boost::serialization::make_nvp("leverVel_", arm_.leverVelocity);
    Base::serializeObservations(ar);
    if constexpr (ARCHIVE::is_loading::value) {
      if (version == 1) gnss::internal::restoreEcefRates(epoch_, ecef_T_nav_);
    }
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

  /// Append a satellite rate and standard deviation (m/s).
  void add(const gnss::RangeRate& model, double measured, double sigma = 1.0) {
    this->addObservation({}, model, measured, sigma);
  }

  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        std::make_shared<This>(*this));
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int version) {
    if (version != 4 && version != 5)
      throw std::invalid_argument("Unsupported GNSS archive version");
    this->serializeBatch(ar, *this);
    if constexpr (ARCHIVE::is_loading::value) {
      if (version == 4) gnss::internal::restoreEcefRates(epoch_, ecef_T_nav_);
    }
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

  /// Append a satellite rate and standard deviation (m/s).
  void add(const gnss::RangeRate& model, double measured, double sigma = 1.0) {
    this->addObservation({}, model, measured, sigma);
  }

  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        std::make_shared<This>(*this));
  }

  /// Antenna configuration shared by all observations in this factor.
  const gnss::LeverArm& arm() const { return arm_; }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int version) {
    if (version != 4 && version != 5)
      throw std::invalid_argument("Unsupported GNSS archive version");
    this->serializeBatch(ar, *this);
    if constexpr (ARCHIVE::is_loading::value) {
      if (version == 4) gnss::internal::restoreEcefRates(epoch_, ecef_T_nav_);
    }
  }
#endif
};

/// traits
template <>
struct traits<SingleDifferenceDopplerFactorArm>
    : public Testable<SingleDifferenceDopplerFactorArm> {};

}  // namespace gtsam

#if GTSAM_ENABLE_BOOST_SERIALIZATION
BOOST_CLASS_VERSION(gtsam::DopplerFactor, 3)
BOOST_CLASS_VERSION(gtsam::DopplerFactorArm, 2)
BOOST_CLASS_VERSION(gtsam::SingleDifferenceDopplerFactor, 5)
BOOST_CLASS_VERSION(gtsam::SingleDifferenceDopplerFactorArm, 5)
#endif
