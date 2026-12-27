/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   CarrierPhaseFactor.h
 *  @brief  Header file for GNSS Carrier Phase factors
 *  @date   March 23, 2026
 **/
#pragma once

#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/gnss/GnssCommon.h>
#include <gtsam/gnss/GnssMeasurementFactor.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#include <optional>
#include <string>
#include <vector>

namespace gtsam {

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
/// @deprecated Use gnss::CarrierPhase with add().
using CarrierPhaseBase = GnssMeasurementBase;
#endif

/**
 * Undifferenced GNSS carrier phase factor for point positioning.
 *
 * The error model is:
 *   error = geometricRange(satPos, recv_pos) + c*(dt_u - dt_s)
 *         + wavelength * N - phi
 *
 * where dt_u, dt_s are in seconds and N is in cycles.
 *
 * @note The ambiguity is estimated as a *float* (continuous `double`) in the
 * factor graph. Integer ambiguity fixing (e.g. LAMBDA) is a separate step
 * using the float estimate and covariance from the graph.
 *
 * Supply phi in meters. The range includes the Sagnac correction. A receiver
 * tracking the same signal can reuse the ambiguity key until a cycle slip.
 * Use UndifferencedCarrierPhaseFactor for explicit atmospheric delays.
 * CarrierPhaseFactorArm uses a body pose.
 *
 * @ingroup gnss
 */
class GTSAM_EXPORT CarrierPhaseFactor : public gnss::CarrierPhaseBatch<false> {
 private:
  using Base = gnss::CarrierPhaseBatch<false>;

 public:
  /// Construct a batch with shared receiver keys.
  CarrierPhaseFactor(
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
  CarrierPhaseFactor(
      Key receiverPositionKey, Key receiverClockBiasKey,
      const Pose3& ecef_T_nav,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : CarrierPhaseFactor(receiverPositionKey, receiverClockBiasKey, robust) {
    this->ecef_T_nav_ = ecef_T_nav;
  }

  /// Append one observation and its satellite-specific keys.
  void add(Key ambiguityKey, const gnss::CarrierPhase& model, double measured,
           double sigma = 1.0) {
    this->addIndependent({ambiguityKey}, model, measured, sigma);
  }

  typedef std::shared_ptr<CarrierPhaseFactor> shared_ptr;
  typedef CarrierPhaseFactor This;

  /// Default constructor for serialization only.
  CarrierPhaseFactor() = default;

  virtual ~CarrierPhaseFactor() = default;

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use the batched constructor and add().
  CarrierPhaseFactor(
      Key receiverPositionKey, Key receiverClockBiasKey, Key ambiguityKey,
      double measuredCarrierPhaseMeters, const Point3& satellitePosition,
      double satelliteClockBias, double wavelength,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// @deprecated Pass a wavelength and use cycles instead of a meter ambiguity.
  CarrierPhaseFactor(
      Key receiverPositionKey, Key receiverClockBiasKey, Key ambiguityKey,
      double measuredCarrierPhaseMeters, const Point3& satellitePosition,
      double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));
#endif

  /// @return a deep copy of this factor
  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        gtsam::NonlinearFactor::shared_ptr(new This(*this)));
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION  ///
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
struct traits<CarrierPhaseFactor> : public Testable<CarrierPhaseFactor> {};

/**
 * Undifferenced (raw) PPP carrier phase factor.
 *
 * Models a single raw carrier phase (in meters, with the satellite-side SSR
 * corrections including the phase bias already folded into the measurement) and
 * carries the receiver clock, zenith wet tropo, slant ionosphere and the
 * integer ambiguity as state variables:
 *
 * @verbatim
 *   error = geometricRange(sat, rcv) + c*(dt_u - dt_s)
 *         + m_w * ZTD_wet - mu_f * I_slant + lambda * N - measuredPhase
 * @endverbatim
 *
 * Compared with the pseudorange model, the ionospheric term is *advanced*
 * (negative sign).  The ambiguity N is in cycles and lambda is the wavelength
 * [m/cycle], so the integer structure is preserved for ambiguity resolution.
 * The wet mapping function and iono coefficient are held constant per factor.
 *
 * @note The ambiguity N is represented as a continuous `double` (in cycles)
 * and is estimated as a *float* ambiguity in the factor graph.
 * Integer ambiguity fixing is a separate step performed outside
 * the graph, e.g. with the LAMBDA method, using the float estimate and
 * covariance from the graph.
 *
 * Keys: [pos, clock, ztd, slant-iono, ambiguity].
 *
 * For paired code and phase observations, share the first four keys with
 * UndifferencedPseudorangeFactor. Supply the same positive ionospheric
 * coefficient for the same frequency.
 *
 * @see gnss::MeasurementFactor for the receiver and observable models.
 *
 * @ingroup gnss
 */
class GTSAM_EXPORT UndifferencedCarrierPhaseFactor
    : public gnss::PppBatch<gnss::AtmosphericCarrierPhase, false> {
 private:
  using Base = gnss::PppBatch<gnss::AtmosphericCarrierPhase, false>;

 public:
  /// Construct a batch with shared receiver keys.
  UndifferencedCarrierPhaseFactor(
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
  UndifferencedCarrierPhaseFactor(
      Key receiverPositionKey, Key receiverClockBiasKey, Key tropoZenithWetKey,
      const Pose3& ecef_T_nav,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : UndifferencedCarrierPhaseFactor(receiverPositionKey,
                                        receiverClockBiasKey, tropoZenithWetKey,
                                        robust) {
    this->ecef_T_nav_ = ecef_T_nav;
  }

  /// Append one observation and its satellite-specific keys.
  void add(Key slantIonoKey, Key ambiguityKey,
           const gnss::AtmosphericCarrierPhase& model, double measured,
           double sigma = 1.0) {
    this->addIndependent({slantIonoKey, ambiguityKey}, model, measured, sigma);
  }

  typedef std::shared_ptr<UndifferencedCarrierPhaseFactor> shared_ptr;
  typedef UndifferencedCarrierPhaseFactor This;

  UndifferencedCarrierPhaseFactor() = default;
  virtual ~UndifferencedCarrierPhaseFactor() = default;

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use the batched constructor and add().
  UndifferencedCarrierPhaseFactor(
      Key receiverPositionKey, Key receiverClockBiasKey, Key tropoZenithWetKey,
      Key slantIonoKey, Key ambiguityKey, double measuredCarrierPhaseMeters,
      const Point3& satellitePosition, double tropoWetMapping,
      double ionoCoefficient, double lambda_, double satelliteClockBias = 0.0,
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
  /// @deprecated Inspect epoch() instead.
  inline double wavelength() const {
    return this->epoch_.model(0).model.wavelength;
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
struct traits<UndifferencedCarrierPhaseFactor>
    : public Testable<UndifferencedCarrierPhaseFactor> {};

/**
 * Undifferenced (raw) PPP carrier phase factor with lever-arm correction.
 *
 * Like UndifferencedCarrierPhaseFactor but keys on a body Pose3 with a lever arm to
 * the antenna and an optional ecef_T_nav transform.
 * Keys: [pose, clock, ztd, slant-iono, ambiguity].
 *
 * The pose derivative uses the same antenna Jacobian as
 * UndifferencedPseudorangeFactorArm. A one-cycle increase in ambiguity
 * increases the residual by one wavelength.
 *
 * @see gnss::MeasurementFactor for the receiver and observable models.
 *
 * @ingroup gnss
 */
class GTSAM_EXPORT UndifferencedCarrierPhaseFactorArm
    : public gnss::PppBatch<gnss::AtmosphericCarrierPhase, true> {
 private:
  using Base = gnss::PppBatch<gnss::AtmosphericCarrierPhase, true>;

 public:
  /// Construct a batch with shared receiver keys.
  UndifferencedCarrierPhaseFactorArm(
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
  UndifferencedCarrierPhaseFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key tropoZenithWetKey,
      const gnss::LeverArm& arm, const Pose3& ecef_T_nav,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : UndifferencedCarrierPhaseFactorArm(poseKey, receiverClockBiasKey,
                                           tropoZenithWetKey, arm, robust) {
    this->ecef_T_nav_ = ecef_T_nav;
  }

  /// Append one observation and its satellite-specific keys.
  void add(Key slantIonoKey, Key ambiguityKey,
           const gnss::AtmosphericCarrierPhase& model, double measured,
           double sigma = 1.0) {
    this->addIndependent({slantIonoKey, ambiguityKey}, model, measured, sigma);
  }

  typedef std::shared_ptr<UndifferencedCarrierPhaseFactorArm> shared_ptr;
  typedef UndifferencedCarrierPhaseFactorArm This;

  UndifferencedCarrierPhaseFactorArm() = default;
  virtual ~UndifferencedCarrierPhaseFactorArm() = default;

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use the batched constructor and add().
  UndifferencedCarrierPhaseFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key tropoZenithWetKey,
      Key slantIonoKey, Key ambiguityKey, double measuredCarrierPhaseMeters,
      const Point3& satellitePosition, const gnss::LeverArm& arm,
      double tropoWetMapping, double ionoCoefficient, double lambda_,
      double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// @deprecated Use the batched constructor and add().
  UndifferencedCarrierPhaseFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key tropoZenithWetKey,
      Key slantIonoKey, Key ambiguityKey, double measuredCarrierPhaseMeters,
      const Point3& satellitePosition, const Point3& leverArm,
      double tropoWetMapping, double ionoCoefficient, double lambda_,
      double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// @deprecated Use the batched constructor and add().
  UndifferencedCarrierPhaseFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key tropoZenithWetKey,
      Key slantIonoKey, Key ambiguityKey, double measuredCarrierPhaseMeters,
      const Point3& satellitePosition, const Point3& leverArm,
      const Pose3& ecef_T_nav, double tropoWetMapping, double ionoCoefficient,
      double lambda_, double satelliteClockBias = 0.0,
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
  /// @deprecated Inspect epoch() instead.
  inline double wavelength() const {
    return this->epoch_.model(0).model.wavelength;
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
struct traits<UndifferencedCarrierPhaseFactorArm>
    : public Testable<UndifferencedCarrierPhaseFactorArm> {};

/**
 * Carrier phase factor with lever arm correction.
 *
 * Like CarrierPhaseFactor, but uses a Pose3 (position + attitude) as the
 * receiver state variable, allowing compensation for a lever arm offset.
 *
 * The antenna position is computed as:
 *   antenna_pos = ecef_T_body.translation() + ecef_R_body * leverArm
 *
 * The error model is:
 *   error = geometricRange(satPos, antenna_pos) + c*(dt_u - dt_s)
 *         + wavelength * N - phi
 *
 * When the optional ecef_T_nav transform is provided, the pose key is
 * interpreted as a local navigation frame pose (e.g., ENU), and the factor
 * internally converts it to ECEF via ecef_T_body = ecef_T_nav * nav_T_body.
 *
 * Supply the observation in meters, the wavelength in meters per cycle and
 * the ambiguity in cycles. Use UndifferencedCarrierPhaseFactorArm for PPP.
 *
 * @ingroup gnss
 */
class GTSAM_EXPORT CarrierPhaseFactorArm
    : public gnss::CarrierPhaseBatch<true> {
 private:
  using Base = gnss::CarrierPhaseBatch<true>;

 public:
  /// Construct a batch with shared receiver keys.
  CarrierPhaseFactorArm(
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
  CarrierPhaseFactorArm(
      Key poseKey, Key receiverClockBiasKey, const gnss::LeverArm& arm,
      const Pose3& ecef_T_nav,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : CarrierPhaseFactorArm(poseKey, receiverClockBiasKey, arm, robust) {
    this->ecef_T_nav_ = ecef_T_nav;
  }

  /// Append one observation and its satellite-specific keys.
  void add(Key ambiguityKey, const gnss::CarrierPhase& model, double measured,
           double sigma = 1.0) {
    this->addIndependent({ambiguityKey}, model, measured, sigma);
  }

  typedef std::shared_ptr<CarrierPhaseFactorArm> shared_ptr;
  typedef CarrierPhaseFactorArm This;

  /// Default constructor for serialization only.
  CarrierPhaseFactorArm() = default;

  virtual ~CarrierPhaseFactorArm() = default;

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use the batched constructor and add().
  CarrierPhaseFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key ambiguityKey,
      double measuredCarrierPhaseMeters, const Point3& satellitePosition,
      const gnss::LeverArm& arm, double satelliteClockBias, double wavelength,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// @deprecated Use the batched constructor and add().
  CarrierPhaseFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key ambiguityKey,
      double measuredCarrierPhaseMeters, const Point3& satellitePosition,
      const Point3& leverArm, double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// @deprecated Use the batched constructor and add().
  CarrierPhaseFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key ambiguityKey,
      double measuredCarrierPhaseMeters, const Point3& satellitePosition,
      const Point3& leverArm, const Pose3& ecef_T_nav,
      double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));
#endif

  /// @return a deep copy of this factor
  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        gtsam::NonlinearFactor::shared_ptr(new This(*this)));
  }

  /// Antenna configuration shared by all observations in this factor.
  const gnss::LeverArm& arm() const { return arm_; }

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use arm().b.
  const Point3& leverArm() const { return arm_.b; }
#endif

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION  ///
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
struct traits<CarrierPhaseFactorArm>
    : public Testable<CarrierPhaseFactorArm> {};

namespace gnss::detail {
inline void checkDoubleDifferencePhase(
    bool ddMode, const Epoch<DifferencedCarrierPhase>& epoch,
    const KeyVector& keys, Key ambiguityKey) {
  if (ddMode && !epoch.empty()) {
    if (ambiguityKey == keys[1]) {
      throw std::invalid_argument(
          "DD phase reference ambiguity must be distinct");
    }
  }
}
}  // namespace gnss::detail

/**
 * Double-difference carrier phase factor.
 *
 * This factor is a convenience wrapper that takes four raw (undifferenced)
 * carrier phase observations -- rover and base for both reference and target
 * satellites -- along with satellite positions at both rover and base
 * observation times, the base station position, and the wavelength of each
 * satellite's signal.  The factor forms the double-difference internally.
 *
 * @verbatim
 * ref = geometricRange(satRefRov, pos) - geometricRange(satRefBase, basePos)
 * target = geometricRange(satTargetRov, pos)
 *        - geometricRange(satTargetBase, basePos)
 * error = ref - target
 *       + lamRef * ambRef - lamTarget * ambTarget
 *       - [(cpRovRefMeters - cpBaseRefMeters)
 *        - (cpRovTargetMeters - cpBaseTargetMeters)]
 * @endverbatim
 *
 * Use this factor when:
 *   - the base station position is known (not being estimated) so that the
 *     two base-side ranges are constants;
 *   - receiver and satellite clock biases can be cancelled analytically via
 *     the DD. No clock keys are needed for this observation.
 *
 * The result is a small graph (only rover position + two ambiguities) that
 * is well-suited for fixed-baseline RTK post-processing. If all satellites
 * share one wavelength, an integer ambiguity resolver such as AmbiguityGraph
 * (LAMBDA) can also fix the ambiguity differences to integers.
 *
 * For scenarios where receiver clock biases are also being
 * estimated, prefer composing several CarrierPhaseFactors instead.
 *
 * The keys are the rover antenna position and the reference and target
 * ambiguities in cycles. Adding the same distance d to the phase of every
 * satellite leaves all double differences unchanged. In cycles, this adds
 * d / wavelength to the ambiguity of each satellite. If the rest of the graph
 * leaves this direction unconstrained, anchor one reference ambiguity, for
 * example with a prior.
 *
 * With a common wavelength, the shift cancels in ambiguity differences, so
 * they do not depend on the anchor. With distinct wavelengths, as on the
 * frequency channels of GLONASS FDMA, they do. AmbiguityGraph resolves these
 * differences and assumes one wavelength per frequencyIndex, so keep GLONASS
 * ambiguities from different channels float.
 *
 * @ingroup gnss
 */
class GTSAM_EXPORT DoubleDifferenceCarrierPhaseFactor
    : public gnss::ClockEliminatingMeasurementFactor<
          gnss::DifferencedCarrierPhase, false, 1> {
 private:
  using Base =
      gnss::ClockEliminatingMeasurementFactor<gnss::DifferencedCarrierPhase,
                                              false, 1>;

 public:
  /**
   * Construct an empty epoch. In DD mode the first row is the reference.
   * In either mode, a Block estimator gives the whole batch one weight, and a
   * Scalar estimator gives each satellite its own.
   */
  explicit DoubleDifferenceCarrierPhaseFactor(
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
  DoubleDifferenceCarrierPhaseFactor(
      Key positionKey, const Pose3& ecef_T_nav,
      gnss::ClockElimination mode = gnss::ClockElimination::DoubleDifference,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : DoubleDifferenceCarrierPhaseFactor(positionKey, mode, robust) {
    this->ecef_T_nav_ = ecef_T_nav;
  }

  /// Append a satellite observation and its ambiguity key.
  void add(Key ambiguityKey, const gnss::DifferencedCarrierPhase& model,
           double measured, double sigma = 1.0) {
    gnss::detail::checkDoubleDifferencePhase(
        this->doubleDifferenceMode(), this->epoch_, this->keys_, ambiguityKey);
    this->addClockEliminated({ambiguityKey}, model, measured, sigma);
  }

  typedef std::shared_ptr<DoubleDifferenceCarrierPhaseFactor> shared_ptr;
  typedef DoubleDifferenceCarrierPhaseFactor This;

  DoubleDifferenceCarrierPhaseFactor() = default;

  virtual ~DoubleDifferenceCarrierPhaseFactor() = default;

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use the batched constructor and add().
  DoubleDifferenceCarrierPhaseFactor(
      Key positionKey, Key ambRefKey, Key ambTargetKey,
      double cpRovRefMeters, double cpBaseRefMeters,
      double cpRovTargetMeters, double cpBaseTargetMeters,
      const Point3& satRefRov, const Point3& satTargetRov,
      const Point3& satRefBase, const Point3& satTargetBase,
      const Point3& basePos, double lam,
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
    if (version != 8)
      throw std::invalid_argument("Unsupported GNSS archive version");
    this->serializeClockBatch(ar, *this);
  }
#endif
};

template <>
struct traits<DoubleDifferenceCarrierPhaseFactor>
    : public Testable<DoubleDifferenceCarrierPhaseFactor> {};

/**
 * Double-difference carrier phase factor with lever arm correction.
 *
 * Like DoubleDifferenceCarrierPhaseFactor but uses Pose3 (position + attitude)
 * with lever arm offset. Optional ecef_T_nav for local navigation frame.
 *
 * The derivatives with respect to the reference and target ambiguities are
 * +lamRef and -lamTarget. Only the rover pose uses the antenna Jacobian.
 *
 * @ingroup gnss
 */
class GTSAM_EXPORT DoubleDifferenceCarrierPhaseFactorArm
    : public gnss::ClockEliminatingMeasurementFactor<
          gnss::DifferencedCarrierPhase, true, 1> {
 private:
  using Base =
      gnss::ClockEliminatingMeasurementFactor<gnss::DifferencedCarrierPhase,
                                              true, 1>;

 public:
  /**
   * Construct an empty epoch. In DD mode the first row is the reference.
   * In either mode, a Block estimator gives the whole batch one weight, and a
   * Scalar estimator gives each satellite its own.
   */
  explicit DoubleDifferenceCarrierPhaseFactorArm(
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
  DoubleDifferenceCarrierPhaseFactorArm(
      Key poseKey, const gnss::LeverArm& arm, const Pose3& ecef_T_nav,
      gnss::ClockElimination mode = gnss::ClockElimination::DoubleDifference,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : DoubleDifferenceCarrierPhaseFactorArm(poseKey, arm, mode, robust) {
    this->ecef_T_nav_ = ecef_T_nav;
  }

  /// Append a satellite observation and its ambiguity key.
  void add(Key ambiguityKey, const gnss::DifferencedCarrierPhase& model,
           double measured, double sigma = 1.0) {
    gnss::detail::checkDoubleDifferencePhase(
        this->doubleDifferenceMode(), this->epoch_, this->keys_, ambiguityKey);
    this->addClockEliminated({ambiguityKey}, model, measured, sigma);
  }

  typedef std::shared_ptr<DoubleDifferenceCarrierPhaseFactorArm> shared_ptr;
  typedef DoubleDifferenceCarrierPhaseFactorArm This;

  DoubleDifferenceCarrierPhaseFactorArm() = default;

  virtual ~DoubleDifferenceCarrierPhaseFactorArm() = default;

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use the batched constructor and add().
  DoubleDifferenceCarrierPhaseFactorArm(
      Key poseKey, Key ambRefKey, Key ambTargetKey, double cpRovRefMeters,
      double cpBaseRefMeters, double cpRovTargetMeters,
      double cpBaseTargetMeters, const Point3& satRefRov,
      const Point3& satTargetRov, const Point3& satRefBase,
      const Point3& satTargetBase, const Point3& basePos, double lam,
      const gnss::LeverArm& arm,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// @deprecated Use the batched constructor and add().
  DoubleDifferenceCarrierPhaseFactorArm(
      Key poseKey, Key ambRefKey, Key ambTargetKey, double cpRovRefMeters,
      double cpBaseRefMeters, double cpRovTargetMeters,
      double cpBaseTargetMeters, const Point3& satRefRov,
      const Point3& satTargetRov, const Point3& satRefBase,
      const Point3& satTargetBase, const Point3& basePos, double lam,
      const Point3& leverArm,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// @deprecated Use the batched constructor and add().
  DoubleDifferenceCarrierPhaseFactorArm(
      Key poseKey, Key ambRefKey, Key ambTargetKey, double cpRovRefMeters,
      double cpBaseRefMeters, double cpRovTargetMeters,
      double cpBaseTargetMeters, const Point3& satRefRov,
      const Point3& satTargetRov, const Point3& satRefBase,
      const Point3& satTargetBase, const Point3& basePos, double lam,
      const Point3& leverArm, const Pose3& ecef_T_nav,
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
    if (version != 8)
      throw std::invalid_argument("Unsupported GNSS archive version");
    this->serializeClockBatch(ar, *this);
  }
#endif
};

template <>
struct traits<DoubleDifferenceCarrierPhaseFactorArm>
    : public Testable<DoubleDifferenceCarrierPhaseFactorArm> {};

/// Differential phase factor with explicit clock, correction and ambiguity
/// keys.
class GTSAM_EXPORT DifferentialCarrierPhaseFactor
    : public gnss::CorrectedMeasurementBatch<gnss::CarrierPhase, false> {
  using Base = gnss::CorrectedMeasurementBatch<gnss::CarrierPhase, false>;

 public:
  using This = DifferentialCarrierPhaseFactor;
  using shared_ptr = std::shared_ptr<This>;

  DifferentialCarrierPhaseFactor() = default;

  /// Construct an empty batch with the shared receiver keys.
  DifferentialCarrierPhaseFactor(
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
  DifferentialCarrierPhaseFactor(
      Key receiverPositionKey, Key receiverClockBiasKey,
      const Pose3& ecef_T_nav,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : DifferentialCarrierPhaseFactor(receiverPositionKey,
                                       receiverClockBiasKey, robust) {
    this->ecef_T_nav_ = ecef_T_nav;
  }

  /// Append an observation and its satellite-specific keys.
  void add(Key differentialCorrectionKey, Key ambiguityKey,
           const gnss::CarrierPhase& model, double measured,
           double sigma = 1.0) {
    this->addIndependent({differentialCorrectionKey, ambiguityKey}, model,
                         measured, sigma);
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
struct traits<DifferentialCarrierPhaseFactor>
    : public Testable<DifferentialCarrierPhaseFactor> {};

/// Differential phase factor with explicit clock, correction and ambiguity
/// keys.
class GTSAM_EXPORT DifferentialCarrierPhaseFactorArm
    : public gnss::CorrectedMeasurementBatch<gnss::CarrierPhase, true> {
  using Base = gnss::CorrectedMeasurementBatch<gnss::CarrierPhase, true>;

 public:
  using This = DifferentialCarrierPhaseFactorArm;
  using shared_ptr = std::shared_ptr<This>;

  DifferentialCarrierPhaseFactorArm() = default;

  /// Construct an empty batch with the shared receiver keys.
  DifferentialCarrierPhaseFactorArm(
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
  DifferentialCarrierPhaseFactorArm(
      Key poseKey, Key receiverClockBiasKey, const gnss::LeverArm& arm,
      const Pose3& ecef_T_nav,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : DifferentialCarrierPhaseFactorArm(poseKey, receiverClockBiasKey, arm,
                                          robust) {
    this->ecef_T_nav_ = ecef_T_nav;
  }

  /// Append an observation and its satellite-specific keys.
  void add(Key differentialCorrectionKey, Key ambiguityKey,
           const gnss::CarrierPhase& model, double measured,
           double sigma = 1.0) {
    this->addIndependent({differentialCorrectionKey, ambiguityKey}, model,
                         measured, sigma);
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
struct traits<DifferentialCarrierPhaseFactorArm>
    : public Testable<DifferentialCarrierPhaseFactorArm> {};

/// Known-base factor with an explicit differential receiver clock.
class GTSAM_EXPORT ReceiverDifferenceCarrierPhaseFactor
    : public gnss::DifferentialMeasurementBatch<gnss::DifferencedCarrierPhase,
                                                false, 1> {
  using Base = gnss::DifferentialMeasurementBatch<gnss::DifferencedCarrierPhase,
                                                  false, 1>;

 public:
  using This = ReceiverDifferenceCarrierPhaseFactor;
  using shared_ptr = std::shared_ptr<This>;

  ReceiverDifferenceCarrierPhaseFactor() = default;

  /// Construct an empty batch with the shared receiver keys.
  ReceiverDifferenceCarrierPhaseFactor(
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
  ReceiverDifferenceCarrierPhaseFactor(
      Key receiverPositionKey, Key receiverClockBiasKey,
      const Pose3& ecef_T_nav,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : ReceiverDifferenceCarrierPhaseFactor(receiverPositionKey,
                                             receiverClockBiasKey, robust) {
    this->ecef_T_nav_ = ecef_T_nav;
  }

  /// Append an observation and its satellite-specific keys.
  void add(Key ambiguityKey, const gnss::DifferencedCarrierPhase& model,
           double measured, double sigma = 1.0) {
    this->addIndependent({ambiguityKey}, model, measured, sigma);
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
struct traits<ReceiverDifferenceCarrierPhaseFactor>
    : public Testable<ReceiverDifferenceCarrierPhaseFactor> {};

/// Known-base factor with an explicit differential receiver clock.
class GTSAM_EXPORT ReceiverDifferenceCarrierPhaseFactorArm
    : public gnss::DifferentialMeasurementBatch<gnss::DifferencedCarrierPhase,
                                                true, 1> {
  using Base = gnss::DifferentialMeasurementBatch<gnss::DifferencedCarrierPhase,
                                                  true, 1>;

 public:
  using This = ReceiverDifferenceCarrierPhaseFactorArm;
  using shared_ptr = std::shared_ptr<This>;

  ReceiverDifferenceCarrierPhaseFactorArm() = default;

  /// Construct an empty batch with the shared receiver keys.
  ReceiverDifferenceCarrierPhaseFactorArm(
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
  ReceiverDifferenceCarrierPhaseFactorArm(
      Key poseKey, Key receiverClockBiasKey, const gnss::LeverArm& arm,
      const Pose3& ecef_T_nav,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : ReceiverDifferenceCarrierPhaseFactorArm(poseKey, receiverClockBiasKey,
                                                arm, robust) {
    this->ecef_T_nav_ = ecef_T_nav;
  }

  /// Append an observation and its satellite-specific keys.
  void add(Key ambiguityKey, const gnss::DifferencedCarrierPhase& model,
           double measured, double sigma = 1.0) {
    this->addIndependent({ambiguityKey}, model, measured, sigma);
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
struct traits<ReceiverDifferenceCarrierPhaseFactorArm>
    : public Testable<ReceiverDifferenceCarrierPhaseFactorArm> {};

/**
 * Satellite-corrected phase factor with an internally eliminated clock.
 *
 * Every row uses the wavelength of its own model. As in
 * DoubleDifferenceCarrierPhaseFactor, GLONASS FDMA ambiguities should be kept
 * float.
 */
class GTSAM_EXPORT SatelliteDifferenceCarrierPhaseFactor
    : public gnss::SatelliteDifferenceBatch<gnss::CarrierPhase, false> {
  using Base = gnss::SatelliteDifferenceBatch<gnss::CarrierPhase, false>;

 public:
  using This = SatelliteDifferenceCarrierPhaseFactor;
  using shared_ptr = std::shared_ptr<This>;

  SatelliteDifferenceCarrierPhaseFactor() = default;

  /**
   * Construct an empty batch that eliminates the receiver clock internally.
   * In either mode, a Block estimator gives the whole batch one weight, and a
   * Scalar estimator gives each satellite its own.
   */
  explicit SatelliteDifferenceCarrierPhaseFactor(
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
  SatelliteDifferenceCarrierPhaseFactor(
      Key receiverPositionKey, const Pose3& ecef_T_nav,
      gnss::ClockElimination mode = gnss::ClockElimination::DoubleDifference,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : SatelliteDifferenceCarrierPhaseFactor(receiverPositionKey, mode,
                                              robust) {
    this->ecef_T_nav_ = ecef_T_nav;
  }

  /// Append an observation with explicit correction and ambiguity keys.
  void add(Key differentialCorrectionKey, Key ambiguityKey,
           const gnss::CarrierPhase& model, double measured,
           double sigma = 1.0) {
    this->addClockEliminated({differentialCorrectionKey, ambiguityKey}, model,
                             measured, sigma);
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
struct traits<SatelliteDifferenceCarrierPhaseFactor>
    : public Testable<SatelliteDifferenceCarrierPhaseFactor> {};

/// Satellite-corrected phase factor with lever arm and eliminated clock.
class GTSAM_EXPORT SatelliteDifferenceCarrierPhaseFactorArm
    : public gnss::SatelliteDifferenceBatch<gnss::CarrierPhase, true> {
  using Base = gnss::SatelliteDifferenceBatch<gnss::CarrierPhase, true>;

 public:
  using This = SatelliteDifferenceCarrierPhaseFactorArm;
  using shared_ptr = std::shared_ptr<This>;

  SatelliteDifferenceCarrierPhaseFactorArm() = default;

  /**
   * Construct an empty batch that eliminates the receiver clock internally.
   * In either mode, a Block estimator gives the whole batch one weight, and a
   * Scalar estimator gives each satellite its own.
   */
  SatelliteDifferenceCarrierPhaseFactorArm(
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
  SatelliteDifferenceCarrierPhaseFactorArm(
      Key poseKey, const gnss::LeverArm& arm, const Pose3& ecef_T_nav,
      gnss::ClockElimination mode = gnss::ClockElimination::DoubleDifference,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : SatelliteDifferenceCarrierPhaseFactorArm(poseKey, arm, mode, robust) {
    this->ecef_T_nav_ = ecef_T_nav;
  }

  /// Append an observation with explicit correction and ambiguity keys.
  void add(Key differentialCorrectionKey, Key ambiguityKey,
           const gnss::CarrierPhase& model, double measured,
           double sigma = 1.0) {
    this->addClockEliminated({differentialCorrectionKey, ambiguityKey}, model,
                             measured, sigma);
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
struct traits<SatelliteDifferenceCarrierPhaseFactorArm>
    : public Testable<SatelliteDifferenceCarrierPhaseFactorArm> {};

}  // namespace gtsam

#if GTSAM_ENABLE_BOOST_SERIALIZATION
BOOST_CLASS_VERSION(gtsam::UndifferencedCarrierPhaseFactor, 3)
BOOST_CLASS_VERSION(gtsam::UndifferencedCarrierPhaseFactorArm, 4)
BOOST_CLASS_VERSION(gtsam::CarrierPhaseFactor, 4)
BOOST_CLASS_VERSION(gtsam::CarrierPhaseFactorArm, 4)
BOOST_CLASS_VERSION(gtsam::DoubleDifferenceCarrierPhaseFactor, 8)
BOOST_CLASS_VERSION(gtsam::DoubleDifferenceCarrierPhaseFactorArm, 8)
BOOST_CLASS_VERSION(gtsam::SatelliteDifferenceCarrierPhaseFactor, 2)
BOOST_CLASS_VERSION(gtsam::SatelliteDifferenceCarrierPhaseFactorArm, 2)
BOOST_CLASS_VERSION(gtsam::DifferentialCarrierPhaseFactor, 1)
BOOST_CLASS_VERSION(gtsam::DifferentialCarrierPhaseFactorArm, 1)
BOOST_CLASS_VERSION(gtsam::ReceiverDifferenceCarrierPhaseFactor, 1)
BOOST_CLASS_VERSION(gtsam::ReceiverDifferenceCarrierPhaseFactorArm, 1)
#endif
