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
#include <gtsam/navigation/GnssCommon.h>
#include <gtsam/navigation/GnssMeasurementFactor.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#include <optional>
#include <string>
#include <vector>

namespace gtsam {

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
/// @deprecated Use gnss::Observation<gnss::CarrierPhase>.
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
 * @ingroup navigation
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

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use unwhitenedError(values, H) for batched evaluation.
  Vector1 evaluateError(const Point3& receiverPosition,
                        const double& receiverClockBias,
                        const double& ambiguity,
                        OptionalMatrixType Hposition = nullptr,
                        OptionalMatrixType Hclock = nullptr,
                        OptionalMatrixType Hambiguity = nullptr) const {
    return this->evaluateScalar(receiverPosition, receiverClockBias, ambiguity,
                                Hposition, Hclock, Hambiguity);
  }
#endif

  /// Append one observation and its satellite-specific keys.
  void add(Key ambiguityKey, const Row& observation) {
    this->addIndependent({ambiguityKey}, observation);
  }

  typedef std::shared_ptr<CarrierPhaseFactor> shared_ptr;
  typedef CarrierPhaseFactor This;

  /** default constructor - only use for serialization */
  CarrierPhaseFactor() = default;

  virtual ~CarrierPhaseFactor() = default;

  /**
   * Construct a CarrierPhaseFactor.
   *
   * @param receiverPositionKey Receiver gtsam::Point3 ECEF position node.
   * @param receiverClockBiasKey Receiver clock bias node (seconds).
   * @param ambiguityKey Ambiguity node in cycles.
   * @param measuredCarrierPhaseMeters Carrier phase measurement in meters.
   * @param satellitePosition Satellite ECEF position in meters.
   * @param satelliteClockBias Satellite clock bias in seconds.
   * @param wavelength Signal wavelength in meters per cycle.
   * @param model 1-D noise model.
   */
  CarrierPhaseFactor(
      Key receiverPositionKey, Key receiverClockBiasKey, Key ambiguityKey,
      double measuredCarrierPhaseMeters, const Point3& satellitePosition,
      double satelliteClockBias, double wavelength,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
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

  /// print
  void print(const std::string& s = "", const KeyFormatter& keyFormatter =
                                            DefaultKeyFormatter) const override;

  /// equals
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override;

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION  ///
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int version) {
    if (version != 3)
      throw std::invalid_argument("Unsupported GNSS archive version");
    this->serializeTypedBatch(ar, *this);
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
 * @ingroup navigation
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

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use unwhitenedError(values, H) for batched evaluation.
  Vector1 evaluateError(const Point3& receiverPosition,
                        const double& receiverClockBias,
                        const double& tropoZenithWet, const double& slantIono,
                        const double& ambiguity,
                        OptionalMatrixType Hposition = nullptr,
                        OptionalMatrixType Hclock = nullptr,
                        OptionalMatrixType Htropo = nullptr,
                        OptionalMatrixType Hiono = nullptr,
                        OptionalMatrixType Hambiguity = nullptr) const {
    return this->evaluateScalar(receiverPosition, receiverClockBias,
                                tropoZenithWet, slantIono, ambiguity, Hposition,
                                Hclock, Htropo, Hiono, Hambiguity);
  }
#endif

  /// Append one observation and its satellite-specific keys.
  void add(Key slantIonoKey, Key ambiguityKey, const Row& observation) {
    this->addIndependent({slantIonoKey, ambiguityKey}, observation);
  }

  typedef std::shared_ptr<UndifferencedCarrierPhaseFactor> shared_ptr;
  typedef UndifferencedCarrierPhaseFactor This;

  UndifferencedCarrierPhaseFactor() = default;
  virtual ~UndifferencedCarrierPhaseFactor() = default;

  /**
   * @param receiverPositionKey  Receiver Point3 ECEF position node.
   * @param receiverClockBiasKey Receiver clock bias node [s].
   * @param tropoZenithWetKey    Tropospheric zenith wet delay node [m].
   * @param slantIonoKey         Slant ionospheric delay node (this sat) [m].
   * @param ambiguityKey         Ambiguity node [cycles].
   * @param measuredCarrierPhaseMeters SSR-corrected carrier phase [m].
   * @param satellitePosition    Satellite ECEF position [m].
   * @param tropoWetMapping      Wet mapping function m_w at predicted elevation.
   * @param ionoCoefficient      Ionospheric coefficient mu_f (+1 on L1).
   * @param lambda_              Wavelength [m/cycle].
   * @param satelliteClockBias   Satellite clock bias [s].
   * @param model                1-D noise model.
   */
  UndifferencedCarrierPhaseFactor(
      Key receiverPositionKey, Key receiverClockBiasKey, Key tropoZenithWetKey,
      Key slantIonoKey, Key ambiguityKey, double measuredCarrierPhaseMeters,
      const Point3& satellitePosition, double tropoWetMapping,
      double ionoCoefficient, double lambda_, double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        gtsam::NonlinearFactor::shared_ptr(new This(*this)));
  }

  void print(const std::string& s = "", const KeyFormatter& keyFormatter =
                                            DefaultKeyFormatter) const override;
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override;

  /// Fixed mapping from zenith wet delay to delay along the signal path.
  inline double tropoMapping() const {
    return observation().model.tropoMapping;
  }
  /// Frequency coefficient before the observable determines the sign.
  inline double ionoCoefficient() const {
    return observation().model.ionoCoefficient;
  }
  /// Wavelength in meters per cycle of phase ambiguity.
  inline double wavelength() const {
    return observation().model.model.wavelength;
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int version) {
    if (version != 2)
      throw std::invalid_argument("Unsupported GNSS archive version");
    this->serializeTypedBatch(ar, *this);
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
 * @ingroup navigation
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

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use unwhitenedError(values, H) for batched evaluation.
  Vector1 evaluateError(const Pose3& pose, const double& receiverClockBias,
                        const double& tropoZenithWet, const double& slantIono,
                        const double& ambiguity,
                        OptionalMatrixType Hpose = nullptr,
                        OptionalMatrixType Hclock = nullptr,
                        OptionalMatrixType Htropo = nullptr,
                        OptionalMatrixType Hiono = nullptr,
                        OptionalMatrixType Hambiguity = nullptr) const {
    return this->evaluateScalar(pose, receiverClockBias, tropoZenithWet,
                                slantIono, ambiguity, Hpose, Hclock, Htropo,
                                Hiono, Hambiguity);
  }
#endif

  /// Append one observation and its satellite-specific keys.
  void add(Key slantIonoKey, Key ambiguityKey, const Row& observation) {
    this->addIndependent({slantIonoKey, ambiguityKey}, observation);
  }

  typedef std::shared_ptr<UndifferencedCarrierPhaseFactorArm> shared_ptr;
  typedef UndifferencedCarrierPhaseFactorArm This;

  UndifferencedCarrierPhaseFactorArm() = default;
  virtual ~UndifferencedCarrierPhaseFactorArm() = default;

  /// Construct a single observation using the body pose and antenna offset.
  UndifferencedCarrierPhaseFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key tropoZenithWetKey,
      Key slantIonoKey, Key ambiguityKey, double measuredCarrierPhaseMeters,
      const Point3& satellitePosition, const gnss::LeverArm& arm,
      double tropoWetMapping, double ionoCoefficient, double lambda_,
      double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Pass a gnss::LeverArm with the offset and optional frame.
  UndifferencedCarrierPhaseFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key tropoZenithWetKey,
      Key slantIonoKey, Key ambiguityKey, double measuredCarrierPhaseMeters,
      const Point3& satellitePosition, const Point3& leverArm,
      double tropoWetMapping, double ionoCoefficient, double lambda_,
      double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// @deprecated Pass a gnss::LeverArm with the offset and optional frame.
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

  void print(const std::string& s = "", const KeyFormatter& keyFormatter =
                                            DefaultKeyFormatter) const override;
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override;

  /// Antenna configuration shared by all observations in this factor.
  const gnss::LeverArm& arm() const { return arm_; }

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use arm().b.
  const Point3& leverArm() const { return arm_.b; }
  /// @deprecated Use arm().ecef_T_nav.
  const std::optional<Pose3>& ecefTnav() const { return arm_.ecef_T_nav; }
#endif
  /// Fixed mapping from zenith wet delay to delay along the signal path.
  inline double tropoMapping() const {
    return observation().model.tropoMapping;
  }
  /// Frequency coefficient before the observable determines the sign.
  inline double ionoCoefficient() const {
    return observation().model.ionoCoefficient;
  }
  /// Wavelength in meters per cycle of phase ambiguity.
  inline double wavelength() const {
    return observation().model.model.wavelength;
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int version) {
    if (version != 3)
      throw std::invalid_argument("Unsupported GNSS archive version");
    this->serializeTypedBatch(ar, *this);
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
 * @ingroup navigation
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

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use unwhitenedError(values, H) for batched evaluation.
  Vector1 evaluateError(const Pose3& pose, const double& receiverClockBias,
                        const double& ambiguity,
                        OptionalMatrixType Hpose = nullptr,
                        OptionalMatrixType Hclock = nullptr,
                        OptionalMatrixType Hambiguity = nullptr) const {
    return this->evaluateScalar(pose, receiverClockBias, ambiguity, Hpose,
                                Hclock, Hambiguity);
  }
#endif

  /// Append one observation and its satellite-specific keys.
  void add(Key ambiguityKey, const Row& observation) {
    this->addIndependent({ambiguityKey}, observation);
  }

  typedef std::shared_ptr<CarrierPhaseFactorArm> shared_ptr;
  typedef CarrierPhaseFactorArm This;

  /** default constructor - only use for serialization */
  CarrierPhaseFactorArm() = default;

  virtual ~CarrierPhaseFactorArm() = default;

  /// Use a phase measurement in meters and an ambiguity in cycles.
  CarrierPhaseFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key ambiguityKey,
      double measuredCarrierPhaseMeters, const Point3& satellitePosition,
      const gnss::LeverArm& arm, double satelliteClockBias, double wavelength,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Pass a gnss::LeverArm and a wavelength for ambiguities in
  /// cycles.
  CarrierPhaseFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key ambiguityKey,
      double measuredCarrierPhaseMeters, const Point3& satellitePosition,
      const Point3& leverArm, double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// @deprecated Pass a gnss::LeverArm and a wavelength for ambiguities in
  /// cycles.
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

  /// print
  void print(const std::string& s = "", const KeyFormatter& keyFormatter =
                                            DefaultKeyFormatter) const override;

  /// equals
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override;

  /// Antenna configuration shared by all observations in this factor.
  const gnss::LeverArm& arm() const { return arm_; }

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use arm().b.
  const Point3& leverArm() const { return arm_.b; }
  /// @deprecated Use arm().ecef_T_nav.
  const std::optional<Pose3>& ecefTnav() const { return arm_.ecef_T_nav; }
#endif

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION  ///
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int version) {
    if (version != 3)
      throw std::invalid_argument("Unsupported GNSS archive version");
    this->serializeTypedBatch(ar, *this);
  }
#endif
};

/// traits
template <>
struct traits<CarrierPhaseFactorArm>
    : public Testable<CarrierPhaseFactorArm> {};

/**
 * Double-difference carrier phase factor.
 *
 * This factor is a convenience wrapper that takes four raw (undifferenced)
 * carrier phase observations -- rover and base for both reference and target
 * satellites -- along with satellite positions at both rover and base
 * observation times, the base station position, and the wavelength.  The
 * factor forms the double-difference internally.
 *
 * @verbatim
 * ref = geometricRange(satRefRov, pos) - geometricRange(satRefBase, basePos)
 * target = geometricRange(satTargetRov, pos)
 *        - geometricRange(satTargetBase, basePos)
 * error = ref - target
 *       + lam * (ambRef - ambTarget)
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
 * is well-suited for fixed-baseline RTK post-processing and for use with an
 * external integer ambiguity resolver (e.g. LAMBDA).
 *
 * For scenarios where receiver clock biases are also being
 * estimated, prefer composing several CarrierPhaseFactors instead.
 *
 * The keys are the rover antenna position and the reference and target
 * ambiguities in cycles. Only the ambiguity difference is observable from
 * this factor. Adding a common offset leaves the residual unchanged.
 *
 * @ingroup navigation
 */
class GTSAM_EXPORT DoubleDifferenceCarrierPhaseFactor
    : public gnss::ClockEliminatingPhaseBatch<false> {
 private:
  using Base = gnss::ClockEliminatingPhaseBatch<false>;

 public:
  /// Construct an empty epoch. In DD mode the first observation is the
  /// reference.
  explicit DoubleDifferenceCarrierPhaseFactor(
      Key positionKey,
      gnss::ClockElimination mode = gnss::ClockElimination::DoubleDifference,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base(positionKey, mode, robust) {}

  /// Construct a batch with a shared reference observation.
  DoubleDifferenceCarrierPhaseFactor(
      Key positionKey, Key ambRefKey, const Row& reference,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base(positionKey, ambRefKey, reference, robust) {}

  typedef std::shared_ptr<DoubleDifferenceCarrierPhaseFactor> shared_ptr;
  typedef DoubleDifferenceCarrierPhaseFactor This;

  DoubleDifferenceCarrierPhaseFactor() = default;

  virtual ~DoubleDifferenceCarrierPhaseFactor() = default;

  DoubleDifferenceCarrierPhaseFactor(
      Key positionKey, Key ambRefKey, Key ambTargetKey,
      double cpRovRefMeters, double cpBaseRefMeters,
      double cpRovTargetMeters, double cpBaseTargetMeters,
      const Point3& satRefRov, const Point3& satTargetRov,
      const Point3& satRefBase, const Point3& satTargetBase,
      const Point3& basePos, double lam,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        gtsam::NonlinearFactor::shared_ptr(new This(*this)));
  }

  void print(const std::string& s = "", const KeyFormatter& keyFormatter =
                                            DefaultKeyFormatter) const override;

  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override;

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int version) {
    if (version != 6)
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
 * The ambiguity derivatives are the wavelength for the reference and its
 * negative for the target. Only the rover pose uses the antenna Jacobian.
 *
 * @ingroup navigation
 */
class GTSAM_EXPORT DoubleDifferenceCarrierPhaseFactorArm
    : public gnss::ClockEliminatingPhaseBatch<true> {
 private:
  using Base = gnss::ClockEliminatingPhaseBatch<true>;

 public:
  /// Construct an empty epoch. In DD mode the first observation is the
  /// reference.
  explicit DoubleDifferenceCarrierPhaseFactorArm(
      Key poseKey, const gnss::LeverArm& arm,
      gnss::ClockElimination mode = gnss::ClockElimination::DoubleDifference,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base(poseKey, mode, robust, {arm}) {}

  /// Construct a batch with a shared reference observation.
  DoubleDifferenceCarrierPhaseFactorArm(
      Key poseKey, Key ambRefKey, const Row& reference,
      const gnss::LeverArm& arm,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base(poseKey, ambRefKey, reference, robust, {arm}) {}

  typedef std::shared_ptr<DoubleDifferenceCarrierPhaseFactorArm> shared_ptr;
  typedef DoubleDifferenceCarrierPhaseFactorArm This;

  DoubleDifferenceCarrierPhaseFactorArm() = default;

  virtual ~DoubleDifferenceCarrierPhaseFactorArm() = default;

  /// Construct one reference-minus-target double difference.
  DoubleDifferenceCarrierPhaseFactorArm(
      Key poseKey, Key ambRefKey, Key ambTargetKey, double cpRovRefMeters,
      double cpBaseRefMeters, double cpRovTargetMeters,
      double cpBaseTargetMeters, const Point3& satRefRov,
      const Point3& satTargetRov, const Point3& satRefBase,
      const Point3& satTargetBase, const Point3& basePos, double lam,
      const gnss::LeverArm& arm,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Pass a gnss::LeverArm with the offset and optional frame.
  DoubleDifferenceCarrierPhaseFactorArm(
      Key poseKey, Key ambRefKey, Key ambTargetKey, double cpRovRefMeters,
      double cpBaseRefMeters, double cpRovTargetMeters,
      double cpBaseTargetMeters, const Point3& satRefRov,
      const Point3& satTargetRov, const Point3& satRefBase,
      const Point3& satTargetBase, const Point3& basePos, double lam,
      const Point3& leverArm,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// @deprecated Pass a gnss::LeverArm with the offset and optional frame.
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

  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override;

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
    if (version != 6)
      throw std::invalid_argument("Unsupported GNSS archive version");
    this->serializeClockBatch(ar, *this);
  }
#endif
};

template <>
struct traits<DoubleDifferenceCarrierPhaseFactorArm>
    : public Testable<DoubleDifferenceCarrierPhaseFactorArm> {};

}  // namespace gtsam

#if GTSAM_ENABLE_BOOST_SERIALIZATION
BOOST_CLASS_VERSION(gtsam::UndifferencedCarrierPhaseFactor, 2)
BOOST_CLASS_VERSION(gtsam::UndifferencedCarrierPhaseFactorArm, 3)
BOOST_CLASS_VERSION(gtsam::CarrierPhaseFactor, 3)
BOOST_CLASS_VERSION(gtsam::CarrierPhaseFactorArm, 3)
BOOST_CLASS_VERSION(gtsam::DoubleDifferenceCarrierPhaseFactor, 6)
BOOST_CLASS_VERSION(gtsam::DoubleDifferenceCarrierPhaseFactorArm, 6)
#endif
