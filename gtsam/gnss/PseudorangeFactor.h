/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   PseudorangeFactor.h
 *  @author Sammy Guo
 *  @brief  Header file for GNSS Pseudorange factor
 *  @date   January 18, 2026
 **/
#pragma once

#include <gtsam/base/std_optional_serialization.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/linear/LossFunctions.h>
#include <gtsam/gnss/GnssCommon.h>
#include <gtsam/gnss/GnssMeasurementFactor.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#if GTSAM_ENABLE_BOOST_SERIALIZATION
#include <boost/serialization/version.hpp>
#endif

#include <algorithm>
#include <optional>
#include <string>
#include <vector>

namespace gtsam {

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
/// @deprecated Use gnss::Pseudorange with add().
using PseudorangeBase = GnssMeasurementBase;
#endif

namespace gnss {

/// Code observations share a single clock bias in seconds.
template <>
struct EpochPolicy<Pseudorange> : RangePolicy<Pseudorange, 0, true> {
  using ArmStates = std::tuple<Pose3>;
  using Clocks = std::tuple<double>;
};

}  // namespace gnss

/**
 * GNSS pseudorange factor batching all satellites observed at a single epoch.
 *
 * Implements equation 5.6 [1] for each satellite in the epoch:
 * @f[
 * \rho = r + c[\delta t_u - \delta t^s] + I_{\rho} + T_{\rho} + \epsilon_{\rho}
 * @f]
 * where `\rho` is measured pseudorange (m), `r` is the Sagnac-corrected
 * geometric range (m), `c` is the speed of light (m/s), `\delta t_u` is the
 * receiver clock bias (s), and `\delta t^s` is the satellite clock bias (s).
 * Ionospheric and tropospheric terms are omitted in this simplified factor.
 *
 * Construct with a vector of pseudorange observations or incrementally via
 * add(). When an optional M-estimator is provided, per-satellite IRLS
 * weights are applied independently to each satellite residual so a single
 * multipath outlier does not downweight clean satellites in the same epoch.
 *
 * The keys hold an antenna position [m] and a clock bias [s]. The position
 * is in ECEF unless ecef_T_nav maps it from a local navigation frame.
 * Use UndifferencedPseudorangeFactor to estimate atmospheric delays or
 * PseudorangeFactorArm when a body pose determines the antenna position.
 *
 * @ingroup gnss
 *
 * REFERENCES:
 * [1] P. Misra et. al., "Global Positioning Systems: Signals, Measurements, and
 * Performance", Second Edition, 2012.
 */
class GTSAM_EXPORT PseudorangeFactor
    : public gnss::MeasurementFactor<gnss::Pseudorange> {
 private:
  using Base = MeasurementFactor;

 public:
  /// shorthand for a smart pointer to a factor
  typedef std::shared_ptr<PseudorangeFactor> shared_ptr;

  /// Typedef to this class
  typedef PseudorangeFactor This;

  /// Default constructor for serialization only.
  PseudorangeFactor() = default;

  ~PseudorangeFactor() override = default;

  /**
   * Construct a batched PseudorangeFactor.
   *
   * @param receiverPositionKey Receiver gtsam::Point3 ECEF position node.
   * @param receiverClockBiasKey Receiver clock bias node [s].
   * @param robust Optional per-satellite robust M-estimator (nullptr = L2).
   */
  PseudorangeFactor(
      Key receiverPositionKey, Key receiverClockBiasKey,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /**
   * Construct a batch for receiver states in a local navigation frame.
   * @param receiverPositionKey Antenna position in navigation coordinates [m].
   * @param receiverClockBiasKey Receiver clock bias [s].
   * @param ecef_T_nav Fixed navigation-to-ECEF transform [m].
   * @param robust Optional robust estimator.
   */
  PseudorangeFactor(
      Key receiverPositionKey, Key receiverClockBiasKey,
      const Pose3& ecef_T_nav,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : PseudorangeFactor(receiverPositionKey, receiverClockBiasKey, robust) {
    this->ecef_T_nav_ = ecef_T_nav;
  }

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /**
   * @deprecated Use the batched constructor and add().
   *
   * @param receiverPositionKey Receiver gtsam::Point3 ECEF position node.
   * @param receiverClockBiasKey Receiver clock bias node [s].
   * @param measuredPseudorange Receiver-measured pseudorange in meters.
   * @param satellitePosition Satellite ECEF position in meters.
   * @param satelliteClockBias Satellite clock bias in seconds.
   * @param model 1-D pseudorange noise model.
   */
  PseudorangeFactor(
      Key receiverPositionKey, Key receiverClockBiasKey,
      double measuredPseudorange, const Point3& satellitePosition,
      double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));
#endif

  /// @return a deep copy of this factor
  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        std::make_shared<This>(*this));
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION  ///
  /// Serialization function
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int version) {
    if (version != 1)
      throw std::invalid_argument("Unsupported GNSS archive version");
    Base::serializeBatch(ar, *this);
  }
#endif
};

/// traits
template <>
struct traits<PseudorangeFactor> : public Testable<PseudorangeFactor> {};

/**
 * Undifferenced (raw) PPP pseudorange factor.
 *
 * Models a single raw pseudorange whose satellite-side SSR corrections (orbit,
 * clock, code bias) have already been folded into `measuredPseudorange`.  In
 * PPP the receiver clock, tropospheric zenith wet delay and slant ionospheric
 * delay do not cancel by differencing, so they are carried as state variables:
 *
 * @verbatim
 *   error = geometricRange(sat, rcv) + c*(dt_u - dt_s)
 *         + m_w * ZTD_wet + mu_f * I_slant - measuredPseudorange
 * @endverbatim
 *
 * where
 *   - gnss::geometricRange applies the Sagnac correction,
 *   - m_w is the tropospheric wet mapping function evaluated at the predicted
 *     elevation,
 *   - mu_f = (f_1 / f_freq)^2 is the first-order ionospheric coefficient for
 *     the signal frequency (+1 on L1).  Code is delayed by the ionosphere, so
 *     the sign is positive.
 *
 * The mapping function and ionospheric coefficient are held constant per
 * factor. The wet mapping is evaluated at a fixed elevation and the
 * ionospheric coefficient depends only on frequency.
 *
 * Share position, clock and wet delay across satellites at one epoch. For
 * the same satellite, UndifferencedCarrierPhaseFactor can also share the
 * ionospheric delay key. Its ionospheric term has the opposite sign.
 *
 * @see gnss::MeasurementFactor for the receiver and observable models.
 *
 * @ingroup gnss
 */
class GTSAM_EXPORT UndifferencedPseudorangeFactor
    : public gnss::PppBatch<gnss::AtmosphericPseudorange, false> {
 private:
  using Base = gnss::PppBatch<gnss::AtmosphericPseudorange, false>;

 public:
  /// Construct a batch with shared receiver keys.
  UndifferencedPseudorangeFactor(
      Key receiverPositionKey, Key receiverClockBiasKey, Key tropoZenithWetKey,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base({receiverPositionKey, receiverClockBiasKey, tropoZenithWetKey},
             robust) {}

  /**
   * Construct a batch for receiver states in a local navigation frame.
   * @param receiverPositionKey Antenna position in navigation coordinates [m].
   * @param receiverClockBiasKey Receiver clock bias [s].
   * @param tropoZenithWetKey Zenith wet delay [m].
   * @param ecef_T_nav Fixed navigation-to-ECEF transform [m].
   * @param robust Optional robust estimator.
   */
  UndifferencedPseudorangeFactor(
      Key receiverPositionKey, Key receiverClockBiasKey, Key tropoZenithWetKey,
      const Pose3& ecef_T_nav,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : UndifferencedPseudorangeFactor(receiverPositionKey,
                                       receiverClockBiasKey, tropoZenithWetKey,
                                       robust) {
    this->ecef_T_nav_ = ecef_T_nav;
  }

  /// Append one observation and its satellite-specific keys.
  void add(Key slantIonoKey, const gnss::AtmosphericPseudorange& model,
           double measured, double sigma = 1.0) {
    this->addIndependent({slantIonoKey}, model, measured, sigma);
  }

  typedef std::shared_ptr<UndifferencedPseudorangeFactor> shared_ptr;
  typedef UndifferencedPseudorangeFactor This;

  UndifferencedPseudorangeFactor() = default;
  virtual ~UndifferencedPseudorangeFactor() = default;

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /**
   * @deprecated Use the batched constructor and add().
   */
  UndifferencedPseudorangeFactor(
      Key receiverPositionKey, Key receiverClockBiasKey,
      Key tropoZenithWetKey, Key slantIonoKey,
      double measuredPseudorange, const Point3& satellitePosition,
      double tropoWetMapping, double ionoCoefficient,
      double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));
#endif

  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        gtsam::NonlinearFactor::shared_ptr(new This(*this)));
  }

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Inspect epoch() instead.
  inline double tropoMapping() const {
    return this->epoch_.model(0).tropoMapping;
  }
  /// @deprecated Inspect epoch() instead.
  inline double ionoCoefficient() const {
    return this->epoch_.model(0).ionoCoefficient;
  }
#endif

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int version) {
    if (version != 3)
      throw std::invalid_argument("Unsupported GNSS archive version");
    this->serializeBatch(ar, *this);
  }
#endif
};

/// traits
template <>
struct traits<UndifferencedPseudorangeFactor>
    : public Testable<UndifferencedPseudorangeFactor> {};

/**
 * Undifferenced (raw) PPP pseudorange factor with lever-arm correction.
 *
 * Like UndifferencedPseudorangeFactor but uses a Pose3 (position + attitude) as the
 * receiver state with a body-frame lever arm to the antenna.  Optional
 * ecef_T_nav lets the pose be expressed in a local navigation frame (shared with
 * ImuFactor).  Keys: [pose, clock, ztd, slant-iono].
 *
 * UndifferencedCarrierPhaseFactorArm can use the same four keys and adds
 * one ambiguity key.
 *
 * @see gnss::MeasurementFactor for the receiver and observable models.
 *
 * @ingroup gnss
 */
class GTSAM_EXPORT UndifferencedPseudorangeFactorArm
    : public gnss::PppBatch<gnss::AtmosphericPseudorange, true> {
 private:
  using Base = gnss::PppBatch<gnss::AtmosphericPseudorange, true>;

 public:
  /// Construct a batch with shared receiver keys.
  UndifferencedPseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key tropoZenithWetKey,
      const gnss::LeverArm& arm,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base({poseKey, receiverClockBiasKey, tropoZenithWetKey}, robust,
             {arm}) {}

  /**
   * Construct a batch for receiver states in a local navigation frame.
   * @param poseKey Body pose in the navigation frame [m].
   * @param receiverClockBiasKey Receiver clock bias [s].
   * @param tropoZenithWetKey Zenith wet delay [m].
   * @param arm Body-frame antenna geometry for this epoch.
   * @param ecef_T_nav Fixed navigation-to-ECEF transform [m].
   * @param robust Optional robust estimator.
   */
  UndifferencedPseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key tropoZenithWetKey,
      const gnss::LeverArm& arm, const Pose3& ecef_T_nav,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : UndifferencedPseudorangeFactorArm(poseKey, receiverClockBiasKey,
                                          tropoZenithWetKey, arm, robust) {
    this->ecef_T_nav_ = ecef_T_nav;
  }

  /// Append one observation and its satellite-specific keys.
  void add(Key slantIonoKey, const gnss::AtmosphericPseudorange& model,
           double measured, double sigma = 1.0) {
    this->addIndependent({slantIonoKey}, model, measured, sigma);
  }

  typedef std::shared_ptr<UndifferencedPseudorangeFactorArm> shared_ptr;
  typedef UndifferencedPseudorangeFactorArm This;

  UndifferencedPseudorangeFactorArm() = default;
  virtual ~UndifferencedPseudorangeFactorArm() = default;

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use the batched constructor and add().
  UndifferencedPseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key tropoZenithWetKey,
      Key slantIonoKey, double measuredPseudorange,
      const Point3& satellitePosition, const gnss::LeverArm& arm,
      double tropoWetMapping, double ionoCoefficient,
      double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// @deprecated Use the batched constructor and add().
  UndifferencedPseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key tropoZenithWetKey,
      Key slantIonoKey, double measuredPseudorange,
      const Point3& satellitePosition, const Point3& leverArm,
      double tropoWetMapping, double ionoCoefficient,
      double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// @deprecated Use the batched constructor and add().
  UndifferencedPseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key tropoZenithWetKey,
      Key slantIonoKey, double measuredPseudorange,
      const Point3& satellitePosition, const Point3& leverArm,
      const Pose3& ecef_T_nav, double tropoWetMapping, double ionoCoefficient,
      double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));
#endif

  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        gtsam::NonlinearFactor::shared_ptr(new This(*this)));
  }

  /// Antenna configuration shared by all observations in this factor.
  const gnss::LeverArm& arm() const { return arm_; }

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use arm().b.
  const Point3& leverArm() const { return arm_.b; }
  /// @deprecated Inspect epoch() instead.
  inline double tropoMapping() const {
    return this->epoch_.model(0).tropoMapping;
  }
  /// @deprecated Inspect epoch() instead.
  inline double ionoCoefficient() const {
    return this->epoch_.model(0).ionoCoefficient;
  }
#endif

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int version) {
    if (version != 4)
      throw std::invalid_argument("Unsupported GNSS archive version");
    this->serializeBatch(ar, *this);
  }
#endif
};

/// traits
template <>
struct traits<UndifferencedPseudorangeFactorArm>
    : public Testable<UndifferencedPseudorangeFactorArm> {};

/**
 * Batched GNSS pseudorange factor with lever arm correction.
 *
 * Like PseudorangeFactor, but uses a Pose3 (position + attitude) as the
 * receiver state variable, computing the antenna ECEF position and 3x6
 * antenna-to-pose Jacobian once per epoch rather than repeating the pose and
 * lever-arm transform for every satellite:
 *
 *   antenna_pos = ecef_T_body.translation() + ecef_R_body * leverArm
 *
 * When the optional ecef_T_nav transform is provided, the pose key is
 * interpreted as a local navigation frame pose (e.g., ENU), and the factor
 * internally converts it to ECEF via ecef_T_body = ecef_T_nav * nav_T_body.
 * This allows the same Pose3 variable to be shared with ImuFactor.
 *
 * The residuals, standard deviations and robust weights follow
 * PseudorangeFactor, with one row per satellite.
 *
 * @ingroup gnss
 */
class GTSAM_EXPORT PseudorangeFactorArm
    : public gnss::MeasurementFactor<gnss::Pseudorange, true> {
 private:
  using Base = MeasurementFactor;

 public:
  /// shorthand for a smart pointer to a factor
  typedef std::shared_ptr<PseudorangeFactorArm> shared_ptr;

  /// Typedef to this class
  typedef PseudorangeFactorArm This;

  /// Default constructor for serialization only.
  PseudorangeFactorArm() = default;

  ~PseudorangeFactorArm() override = default;

  /// Construct a batch using the antenna configuration for this epoch.
  PseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, const gnss::LeverArm& arm,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /**
   * Construct a batch for receiver states in a local navigation frame.
   * @param poseKey Body pose in the navigation frame [m].
   * @param receiverClockBiasKey Receiver clock bias [s].
   * @param arm Body-frame antenna geometry for this epoch.
   * @param ecef_T_nav Fixed navigation-to-ECEF transform [m].
   * @param robust Optional robust estimator.
   */
  PseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, const gnss::LeverArm& arm,
      const Pose3& ecef_T_nav,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : PseudorangeFactorArm(poseKey, receiverClockBiasKey, arm, robust) {
    this->ecef_T_nav_ = ecef_T_nav;
  }

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use the batched constructor and add().
  PseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, double measuredPseudorange,
      const Point3& satellitePosition, const gnss::LeverArm& arm,
      double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// @deprecated Use the batched constructor and add().
  PseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, double measuredPseudorange,
      const Point3& satellitePosition, const Point3& leverArm,
      double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// @deprecated Use the batched constructor and add().
  PseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, double measuredPseudorange,
      const Point3& satellitePosition, const Point3& leverArm,
      const Pose3& ecef_T_nav, double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));
#endif

  /// @return a deep copy of this factor
  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        std::make_shared<This>(*this));
  }

  /// Antenna configuration shared by all observations in this factor.
  const gnss::LeverArm& arm() const { return arm_; }

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use arm().b.
  const Point3& leverArm() const { return arm_.b; }
#endif

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION  ///
  /// Serialization function
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int version) {
    if (version != 1)
      throw std::invalid_argument("Unsupported GNSS archive version");
    Base::serializeBatch(ar, *this);
  }
#endif
};

/// traits
template <>
struct traits<PseudorangeFactorArm>
    : public Testable<PseudorangeFactorArm> {};

/**
 * Double-difference pseudorange factor for one reference and multiple targets.
 *
 * Group observations by epoch, constellation and frequency. For independent
 * single differences, the DD covariance is diag(target variances) plus the
 * reference variance in every entry. To reproduce independent scalar factors,
 * use zero reference sigma and supply each DD sigma on its target.
 *
 * For robust estimation, ReweightScheme::Block gives the whole batch one
 * weight. ReweightScheme::Scalar gives each satellite its own, evaluated at the
 * clock that minimizes the summed loss.
 *
 * Each row uses the same sign and observation times as the scalar constructor.
 * The factor computes geometric distances with Sagnac correction.
 *
 * Satellite positions differ between rover and base times because satellites
 * move ~3 km/s. Using the same positions for both can cause ~100m DD errors
 * when rover and base observation times differ (e.g. rover 5Hz, base 1Hz).
 *
 * @verbatim
 * ref = geometricRange(satRefRov, pos) - geometricRange(satRefBase, basePos)
 * target = geometricRange(satTargetRov, pos)
 *        - geometricRange(satTargetBase, basePos)
 * error = ref - target
 *       - [(prRovRef - prBaseRef) - (prRovTarget - prBaseTarget)]
 * @endverbatim
 *
 * Use this factor when:
 *   - the base station position is known (not being estimated) so that the
 *     two base-side ranges are constants;
 *   - receiver and satellite clock biases can be cancelled analytically via
 *     the DD. No clock keys are needed for this observation.
 *
 * For scenarios where receiver clock biases are also being
 * estimated, prefer composing several PseudorangeFactors instead.
 *
 * The only key is the rover position [m] in ECEF or the navigation frame. Use
 * DifferentialPseudorangeFactor to estimate a correction explicitly.
 *
 * @ingroup gnss
 */
class GTSAM_EXPORT DoubleDifferencePseudorangeFactor
    : public gnss::ClockEliminatingMeasurementFactor<
          gnss::DifferencedPseudorange, false, 0> {
 private:
  using Base =
      gnss::ClockEliminatingMeasurementFactor<gnss::DifferencedPseudorange,
                                              false, 0>;

 public:
  /**
   * Construct an empty epoch. In DD mode the first row is the reference.
   * In either mode, a Block estimator gives the whole batch one weight, and a
   * Scalar estimator gives each satellite its own.
   */
  explicit DoubleDifferencePseudorangeFactor(
      Key positionKey,
      gnss::ClockElimination mode = gnss::ClockElimination::DoubleDifference,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base(positionKey, mode, robust) {}

  /**
   * Construct a batch for receiver states in a local navigation frame.
   * @param positionKey Antenna position in navigation coordinates [m].
   * @param ecef_T_nav Fixed navigation-to-ECEF transform [m].
   * @param mode Receiver clock elimination method.
   * @param robust Optional robust estimator.
   */
  DoubleDifferencePseudorangeFactor(
      Key positionKey, const Pose3& ecef_T_nav,
      gnss::ClockElimination mode = gnss::ClockElimination::DoubleDifference,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : DoubleDifferencePseudorangeFactor(positionKey, mode, robust) {
    this->ecef_T_nav_ = ecef_T_nav;
  }

  /// Append a satellite observation. The first row is the DD reference.
  void add(const gnss::DifferencedPseudorange& model, double measured,
           double sigma = 1.0) {
    this->addClockEliminated({}, model, measured, sigma);
  }

  typedef std::shared_ptr<DoubleDifferencePseudorangeFactor> shared_ptr;
  typedef DoubleDifferencePseudorangeFactor This;

  DoubleDifferencePseudorangeFactor() = default;

  virtual ~DoubleDifferencePseudorangeFactor() = default;

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /**
   * @deprecated Use the batched constructor and add().
   */
  DoubleDifferencePseudorangeFactor(
      Key positionKey,
      double prRovRef, double prBaseRef,
      double prRovTarget, double prBaseTarget,
      const Point3& satRefRov, const Point3& satTargetRov,
      const Point3& satRefBase, const Point3& satTargetBase,
      const Point3& basePos,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));
#endif

  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        gtsam::NonlinearFactor::shared_ptr(new This(*this)));
  }

  void print(const std::string& s = "", const KeyFormatter& keyFormatter =
                                            DefaultKeyFormatter) const override;

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int version) {
    if (version != 5)
      throw std::invalid_argument("Unsupported GNSS archive version");
    Base::serializeClockBatch(ar, *this);
  }
#endif
};

template <>
struct traits<DoubleDifferencePseudorangeFactor>
    : public Testable<DoubleDifferencePseudorangeFactor> {};

/**
 * Double-difference pseudorange factor with lever arm correction.
 *
 * Like DoubleDifferencePseudorangeFactor but uses Pose3 (position + attitude)
 * with lever arm offset. Optional ecef_T_nav for local navigation frame.
 *
 * DoubleDifferencePseudorangeFactor defines the reference-minus-target
 * residual and covariance. All target rows use the same antenna position
 * Jacobian to differentiate with respect to the rover pose.
 *
 * @ingroup gnss
 */
class GTSAM_EXPORT DoubleDifferencePseudorangeFactorArm
    : public gnss::ClockEliminatingMeasurementFactor<
          gnss::DifferencedPseudorange, true, 0> {
 private:
  using Base =
      gnss::ClockEliminatingMeasurementFactor<gnss::DifferencedPseudorange,
                                              true, 0>;

 public:
  /**
   * Construct an empty epoch. In DD mode the first row is the reference.
   * In either mode, a Block estimator gives the whole batch one weight, and a
   * Scalar estimator gives each satellite its own.
   */
  explicit DoubleDifferencePseudorangeFactorArm(
      Key poseKey, const gnss::LeverArm& arm,
      gnss::ClockElimination mode = gnss::ClockElimination::DoubleDifference,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base(poseKey, mode, robust, {arm}) {}

  /**
   * Construct a batch for receiver states in a local navigation frame.
   * @param poseKey Body pose in the navigation frame [m].
   * @param arm Body-frame antenna geometry for this epoch.
   * @param ecef_T_nav Fixed navigation-to-ECEF transform [m].
   * @param mode Receiver clock elimination method.
   * @param robust Optional robust estimator.
   */
  DoubleDifferencePseudorangeFactorArm(
      Key poseKey, const gnss::LeverArm& arm, const Pose3& ecef_T_nav,
      gnss::ClockElimination mode = gnss::ClockElimination::DoubleDifference,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : DoubleDifferencePseudorangeFactorArm(poseKey, arm, mode, robust) {
    this->ecef_T_nav_ = ecef_T_nav;
  }

  /// Append a satellite observation. The first row is the DD reference.
  void add(const gnss::DifferencedPseudorange& model, double measured,
           double sigma = 1.0) {
    this->addClockEliminated({}, model, measured, sigma);
  }

  typedef std::shared_ptr<DoubleDifferencePseudorangeFactorArm> shared_ptr;
  typedef DoubleDifferencePseudorangeFactorArm This;

  DoubleDifferencePseudorangeFactorArm() = default;

  virtual ~DoubleDifferencePseudorangeFactorArm() = default;

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use the batched constructor and add().
  DoubleDifferencePseudorangeFactorArm(
      Key poseKey, double prRovRef, double prBaseRef, double prRovTarget,
      double prBaseTarget, const Point3& satRefRov, const Point3& satTargetRov,
      const Point3& satRefBase, const Point3& satTargetBase,
      const Point3& basePos, const gnss::LeverArm& arm,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// @deprecated Use the batched constructor and add().
  DoubleDifferencePseudorangeFactorArm(
      Key poseKey, double prRovRef, double prBaseRef, double prRovTarget,
      double prBaseTarget, const Point3& satRefRov, const Point3& satTargetRov,
      const Point3& satRefBase, const Point3& satTargetBase,
      const Point3& basePos, const Point3& leverArm,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// @deprecated Use the batched constructor and add().
  DoubleDifferencePseudorangeFactorArm(
      Key poseKey, double prRovRef, double prBaseRef, double prRovTarget,
      double prBaseTarget, const Point3& satRefRov, const Point3& satTargetRov,
      const Point3& satRefBase, const Point3& satTargetBase,
      const Point3& basePos, const Point3& leverArm, const Pose3& ecef_T_nav,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));
#endif

  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        gtsam::NonlinearFactor::shared_ptr(new This(*this)));
  }

  void print(const std::string& s = "", const KeyFormatter& keyFormatter =
                                            DefaultKeyFormatter) const override;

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
    if (version != 5)
      throw std::invalid_argument("Unsupported GNSS archive version");
    Base::serializeClockBatch(ar, *this);
  }
#endif
};

template <>
struct traits<DoubleDifferencePseudorangeFactorArm>
    : public Testable<DoubleDifferencePseudorangeFactorArm> {};

/// Differential code factor with explicit receiver clock and correction keys.
class GTSAM_EXPORT DifferentialPseudorangeFactor
    : public gnss::CorrectedMeasurementBatch<gnss::Pseudorange, false> {
  using Base = gnss::CorrectedMeasurementBatch<gnss::Pseudorange, false>;

 public:
  using This = DifferentialPseudorangeFactor;
  using shared_ptr = std::shared_ptr<This>;

  DifferentialPseudorangeFactor() = default;

  /// Construct an empty batch with the shared receiver keys.
  DifferentialPseudorangeFactor(
      Key receiverPositionKey, Key receiverClockBiasKey,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /**
   * Construct a batch for receiver states in a local navigation frame.
   * @param receiverPositionKey Antenna position in navigation coordinates [m].
   * @param receiverClockBiasKey Receiver clock bias [s].
   * @param ecef_T_nav Fixed navigation-to-ECEF transform [m].
   * @param robust Optional robust estimator.
   */
  DifferentialPseudorangeFactor(
      Key receiverPositionKey, Key receiverClockBiasKey,
      const Pose3& ecef_T_nav,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : DifferentialPseudorangeFactor(receiverPositionKey, receiverClockBiasKey,
                                      robust) {
    this->ecef_T_nav_ = ecef_T_nav;
  }

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use the batched constructor and add().
  DifferentialPseudorangeFactor(
      Key receiverPositionKey, Key receiverClockBiasKey,
      Key differentialCorrectionKey, double measuredPseudorange,
      const Point3& satellitePosition, double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));
#endif

  /// Append a code observation with an explicit satellite correction key.
  void add(Key differentialCorrectionKey, const gnss::Pseudorange& model,
           double measured, double sigma = 1.0) {
    this->addIndependent({differentialCorrectionKey}, model, measured, sigma);
  }

  NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<This>(*this);
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class Archive>
  void serialize(Archive& ar, unsigned int version) {
    if (version != 5)
      throw std::invalid_argument("Unsupported GNSS archive version");
    this->serializeBatch(ar, *this);
  }
#endif
};

template <>
struct traits<DifferentialPseudorangeFactor>
    : public Testable<DifferentialPseudorangeFactor> {};

/// Differential code measured at an antenna driven by a body pose.
class GTSAM_EXPORT DifferentialPseudorangeFactorArm
    : public gnss::CorrectedMeasurementBatch<gnss::Pseudorange, true> {
  using Base = gnss::CorrectedMeasurementBatch<gnss::Pseudorange, true>;

 public:
  using This = DifferentialPseudorangeFactorArm;
  using shared_ptr = std::shared_ptr<This>;

  DifferentialPseudorangeFactorArm() = default;

  /// Construct an empty batch with a fixed antenna configuration.
  DifferentialPseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, const gnss::LeverArm& arm,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /**
   * Construct a batch for receiver states in a local navigation frame.
   * @param poseKey Body pose in the navigation frame [m].
   * @param receiverClockBiasKey Receiver clock bias [s].
   * @param arm Body-frame antenna geometry for this epoch.
   * @param ecef_T_nav Fixed navigation-to-ECEF transform [m].
   * @param robust Optional robust estimator.
   */
  DifferentialPseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, const gnss::LeverArm& arm,
      const Pose3& ecef_T_nav,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : DifferentialPseudorangeFactorArm(poseKey, receiverClockBiasKey, arm,
                                         robust) {
    this->ecef_T_nav_ = ecef_T_nav;
  }

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use the batched constructor and add().
  DifferentialPseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key differentialCorrectionKey,
      double measuredPseudorange, const Point3& satellitePosition,
      const gnss::LeverArm& arm, double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// @deprecated Use the batched constructor and add().
  DifferentialPseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key differentialCorrectionKey,
      double measuredPseudorange, const Point3& satellitePosition,
      const Point3& leverArm, double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// @deprecated Use the batched constructor and add().
  DifferentialPseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key differentialCorrectionKey,
      double measuredPseudorange, const Point3& satellitePosition,
      const Point3& leverArm, const Pose3& ecef_T_nav,
      double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));
#endif

  /// Append a code observation with an explicit satellite correction key.
  void add(Key differentialCorrectionKey, const gnss::Pseudorange& model,
           double measured, double sigma = 1.0) {
    this->addIndependent({differentialCorrectionKey}, model, measured, sigma);
  }

  NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<This>(*this);
  }

  /// Antenna configuration shared by all observations.
  const gnss::LeverArm& arm() const { return this->arm_; }

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use arm().b.
  const Point3& leverArm() const { return arm().b; }
#endif

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class Archive>
  void serialize(Archive& ar, unsigned int version) {
    if (version != 6)
      throw std::invalid_argument("Unsupported GNSS archive version");
    this->serializeBatch(ar, *this);
  }
#endif
};

template <>
struct traits<DifferentialPseudorangeFactorArm>
    : public Testable<DifferentialPseudorangeFactorArm> {};

/// Known-base factor with an explicit differential receiver clock.
class GTSAM_EXPORT ReceiverDifferencePseudorangeFactor
    : public gnss::DifferentialMeasurementBatch<gnss::DifferencedPseudorange,
                                                false, 0> {
  using Base = gnss::DifferentialMeasurementBatch<gnss::DifferencedPseudorange,
                                                  false, 0>;

 public:
  using This = ReceiverDifferencePseudorangeFactor;
  using shared_ptr = std::shared_ptr<This>;

  ReceiverDifferencePseudorangeFactor() = default;

  /// Construct an empty batch with the shared receiver keys.
  ReceiverDifferencePseudorangeFactor(
      Key receiverPositionKey, Key receiverClockBiasKey,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base({receiverPositionKey, receiverClockBiasKey}, robust) {}

  /**
   * Construct a batch for receiver states in a local navigation frame.
   * @param receiverPositionKey Antenna position in navigation coordinates [m].
   * @param receiverClockBiasKey Receiver clock bias [s].
   * @param ecef_T_nav Fixed navigation-to-ECEF transform [m].
   * @param robust Optional robust estimator.
   */
  ReceiverDifferencePseudorangeFactor(
      Key receiverPositionKey, Key receiverClockBiasKey,
      const Pose3& ecef_T_nav,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : ReceiverDifferencePseudorangeFactor(receiverPositionKey,
                                            receiverClockBiasKey, robust) {
    this->ecef_T_nav_ = ecef_T_nav;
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
    this->serializeBatch(ar, *this);
  }
#endif
};

template <>
struct traits<ReceiverDifferencePseudorangeFactor>
    : public Testable<ReceiverDifferencePseudorangeFactor> {};

/// Known-base factor with an explicit differential receiver clock.
class GTSAM_EXPORT ReceiverDifferencePseudorangeFactorArm
    : public gnss::DifferentialMeasurementBatch<gnss::DifferencedPseudorange,
                                                true, 0> {
  using Base = gnss::DifferentialMeasurementBatch<gnss::DifferencedPseudorange,
                                                  true, 0>;

 public:
  using This = ReceiverDifferencePseudorangeFactorArm;
  using shared_ptr = std::shared_ptr<This>;

  ReceiverDifferencePseudorangeFactorArm() = default;

  /// Construct an empty batch with the shared receiver keys.
  ReceiverDifferencePseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, const gnss::LeverArm& arm,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base({poseKey, receiverClockBiasKey}, robust, {arm}) {}

  /**
   * Construct a batch for receiver states in a local navigation frame.
   * @param poseKey Body pose in the navigation frame [m].
   * @param receiverClockBiasKey Receiver clock bias [s].
   * @param arm Body-frame antenna geometry for this epoch.
   * @param ecef_T_nav Fixed navigation-to-ECEF transform [m].
   * @param robust Optional robust estimator.
   */
  ReceiverDifferencePseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, const gnss::LeverArm& arm,
      const Pose3& ecef_T_nav,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : ReceiverDifferencePseudorangeFactorArm(poseKey, receiverClockBiasKey,
                                               arm, robust) {
    this->ecef_T_nav_ = ecef_T_nav;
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
    this->serializeBatch(ar, *this);
  }
#endif
};

template <>
struct traits<ReceiverDifferencePseudorangeFactorArm>
    : public Testable<ReceiverDifferencePseudorangeFactorArm> {};

/// Satellite-corrected code factor with an internally eliminated clock.
class GTSAM_EXPORT SatelliteDifferencePseudorangeFactor
    : public gnss::SatelliteDifferenceBatch<gnss::Pseudorange, false> {
  using Base = gnss::SatelliteDifferenceBatch<gnss::Pseudorange, false>;

 public:
  using This = SatelliteDifferencePseudorangeFactor;
  using shared_ptr = std::shared_ptr<This>;

  SatelliteDifferencePseudorangeFactor() = default;

  /**
   * Construct an empty batch that eliminates the receiver clock internally.
   * In either mode, a Block estimator gives the whole batch one weight, and a
   * Scalar estimator gives each satellite its own.
   */
  explicit SatelliteDifferencePseudorangeFactor(
      Key receiverPositionKey,
      gnss::ClockElimination mode = gnss::ClockElimination::DoubleDifference,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base(receiverPositionKey, mode, robust) {}

  /**
   * Construct a batch for receiver states in a local navigation frame.
   * @param receiverPositionKey Antenna position in navigation coordinates [m].
   * @param ecef_T_nav Fixed navigation-to-ECEF transform [m].
   * @param mode Receiver clock elimination method.
   * @param robust Optional robust estimator.
   */
  SatelliteDifferencePseudorangeFactor(
      Key receiverPositionKey, const Pose3& ecef_T_nav,
      gnss::ClockElimination mode = gnss::ClockElimination::DoubleDifference,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : SatelliteDifferencePseudorangeFactor(receiverPositionKey, mode,
                                             robust) {
    this->ecef_T_nav_ = ecef_T_nav;
  }

  /// Append a code observation with an explicit satellite correction key.
  void add(Key differentialCorrectionKey, const gnss::Pseudorange& model,
           double measured, double sigma = 1.0) {
    this->addClockEliminated({differentialCorrectionKey}, model, measured,
                             sigma);
  }

  NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<This>(*this);
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class Archive>
  void serialize(Archive& ar, unsigned int version) {
    if (version != 2)
      throw std::invalid_argument("Unsupported GNSS archive version");
    this->serializeClockBatch(ar, *this);
  }
#endif
};

template <>
struct traits<SatelliteDifferencePseudorangeFactor>
    : public Testable<SatelliteDifferencePseudorangeFactor> {};

/// Satellite-corrected code factor with lever arm and eliminated clock.
class GTSAM_EXPORT SatelliteDifferencePseudorangeFactorArm
    : public gnss::SatelliteDifferenceBatch<gnss::Pseudorange, true> {
  using Base = gnss::SatelliteDifferenceBatch<gnss::Pseudorange, true>;

 public:
  using This = SatelliteDifferencePseudorangeFactorArm;
  using shared_ptr = std::shared_ptr<This>;

  SatelliteDifferencePseudorangeFactorArm() = default;

  /**
   * Construct an empty batch that eliminates the receiver clock internally.
   * In either mode, a Block estimator gives the whole batch one weight, and a
   * Scalar estimator gives each satellite its own.
   */
  SatelliteDifferencePseudorangeFactorArm(
      Key poseKey, const gnss::LeverArm& arm,
      gnss::ClockElimination mode = gnss::ClockElimination::DoubleDifference,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base(poseKey, mode, robust, {arm}) {}

  /**
   * Construct a batch for receiver states in a local navigation frame.
   * @param poseKey Body pose in the navigation frame [m].
   * @param arm Body-frame antenna geometry for this epoch.
   * @param ecef_T_nav Fixed navigation-to-ECEF transform [m].
   * @param mode Receiver clock elimination method.
   * @param robust Optional robust estimator.
   */
  SatelliteDifferencePseudorangeFactorArm(
      Key poseKey, const gnss::LeverArm& arm, const Pose3& ecef_T_nav,
      gnss::ClockElimination mode = gnss::ClockElimination::DoubleDifference,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : SatelliteDifferencePseudorangeFactorArm(poseKey, arm, mode, robust) {
    this->ecef_T_nav_ = ecef_T_nav;
  }

  /// Append a code observation with an explicit satellite correction key.
  void add(Key differentialCorrectionKey, const gnss::Pseudorange& model,
           double measured, double sigma = 1.0) {
    this->addClockEliminated({differentialCorrectionKey}, model, measured,
                             sigma);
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
    if (version != 2)
      throw std::invalid_argument("Unsupported GNSS archive version");
    this->serializeClockBatch(ar, *this);
  }
#endif
};

template <>
struct traits<SatelliteDifferencePseudorangeFactorArm>
    : public Testable<SatelliteDifferencePseudorangeFactorArm> {};

}  // namespace gtsam

#if GTSAM_ENABLE_BOOST_SERIALIZATION
BOOST_CLASS_VERSION(gtsam::UndifferencedPseudorangeFactor, 3)
BOOST_CLASS_VERSION(gtsam::UndifferencedPseudorangeFactorArm, 4)
BOOST_CLASS_VERSION(gtsam::DoubleDifferencePseudorangeFactor, 5)
BOOST_CLASS_VERSION(gtsam::DoubleDifferencePseudorangeFactorArm, 5)
BOOST_CLASS_VERSION(gtsam::DifferentialPseudorangeFactor, 5)
BOOST_CLASS_VERSION(gtsam::DifferentialPseudorangeFactorArm, 6)
BOOST_CLASS_VERSION(gtsam::SatelliteDifferencePseudorangeFactor, 2)
BOOST_CLASS_VERSION(gtsam::SatelliteDifferencePseudorangeFactorArm, 2)
BOOST_CLASS_VERSION(gtsam::PseudorangeFactor, 1)
BOOST_CLASS_VERSION(gtsam::PseudorangeFactorArm, 1)
BOOST_CLASS_VERSION(gtsam::ReceiverDifferencePseudorangeFactor, 1)
BOOST_CLASS_VERSION(gtsam::ReceiverDifferencePseudorangeFactorArm, 1)
#endif
