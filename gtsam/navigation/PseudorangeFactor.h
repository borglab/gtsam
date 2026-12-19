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
#include <gtsam/navigation/GnssCommon.h>
#include <gtsam/navigation/GnssMeasurementFactor.h>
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
/// @deprecated Use gnss::Observation<gnss::Pseudorange>.
using PseudorangeBase = GnssMeasurementBase;
#endif

namespace gnss {

/// Code observations share a single clock bias in seconds.
template <>
struct Epoch<Pseudorange> : SharedKeys {
  using Input = Observation<Pseudorange>;
  using ArmStates = std::tuple<Pose3>;
  using Clocks = std::tuple<double>;

  /// Code uses the ECEF antenna position directly.
  static void prepare(Input&, const LeverArm&) {}

  /// Code observations already carry the complete prediction.
  static Input observation(const Input& row) { return row; }

  /// The clock derivative is constant across satellites.
  static auto clock(double bias) {
    return std::make_pair(bias, std::array{C_LIGHT});
  }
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
 * The two keys hold an ECEF Point3 in meters and a clock bias in seconds.
 * Use UndifferencedPseudorangeFactor to estimate atmospheric delays or
 * PseudorangeFactorArm when a body pose determines the antenna position.
 *
 * @ingroup navigation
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

  /** default constructor - only use for serialization */
  PseudorangeFactor() = default;

  ~PseudorangeFactor() override = default;

  /**
   * Construct a batched PseudorangeFactor from a vector of measurements.
   *
   * @param receiverPositionKey Receiver gtsam::Point3 ECEF position node.
   * @param receiverClockBiasKey Receiver clock bias node [s].
   * @param measurements Satellite pseudorange measurements at this epoch.
   * @param robust Optional per-satellite robust M-estimator (nullptr = L2).
   */
  PseudorangeFactor(
      Key receiverPositionKey, Key receiverClockBiasKey,
      std::vector<gnss::Observation<gnss::Pseudorange>> measurements = {},
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /**
   * Construct a single-satellite PseudorangeFactor (scalar convenience
   * constructor; prefer the batched constructor or add() for multi-satellite
   * epochs).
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

  /// @return a deep copy of this factor
  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        std::make_shared<This>(*this));
  }

  /// Unwhitened residual vector of size observations().size().
  Vector evaluateError(const Point3& receiverPosition,
                       const double& receiverClockBias,
                       OptionalMatrixType HreceiverPos = nullptr,
                       OptionalMatrixType HreceiverClockBias = nullptr) const;

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION  ///
  /// Serialization function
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
 * @ingroup navigation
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

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use unwhitenedError(values, H) for batched evaluation.
  Vector1 evaluateError(const Point3& receiverPosition,
                        const double& receiverClockBias,
                        const double& tropoZenithWet, const double& slantIono,
                        OptionalMatrixType Hposition = nullptr,
                        OptionalMatrixType Hclock = nullptr,
                        OptionalMatrixType Htropo = nullptr,
                        OptionalMatrixType Hiono = nullptr) const {
    return this->evaluateScalar(receiverPosition, receiverClockBias,
                                tropoZenithWet, slantIono, Hposition, Hclock,
                                Htropo, Hiono);
  }
#endif

  /// Append one observation and its satellite-specific keys.
  void add(Key slantIonoKey, const Row& observation) {
    this->addIndependent({slantIonoKey}, observation);
  }

  typedef std::shared_ptr<UndifferencedPseudorangeFactor> shared_ptr;
  typedef UndifferencedPseudorangeFactor This;

  UndifferencedPseudorangeFactor() = default;
  virtual ~UndifferencedPseudorangeFactor() = default;

  /**
   * @param receiverPositionKey  Receiver Point3 ECEF position node.
   * @param receiverClockBiasKey Receiver clock bias node [s].
   * @param tropoZenithWetKey    Tropospheric zenith wet delay node [m].
   * @param slantIonoKey         Slant ionospheric delay node (this sat) [m].
   * @param measuredPseudorange  SSR-corrected pseudorange [m].
   * @param satellitePosition    Satellite ECEF position [m].
   * @param tropoWetMapping      Wet mapping function m_w at predicted elevation.
   * @param ionoCoefficient      Ionospheric coefficient mu_f (+1 on L1).
   * @param satelliteClockBias   Satellite clock bias [s].
   * @param model                1-D pseudorange noise model.
   */
  UndifferencedPseudorangeFactor(
      Key receiverPositionKey, Key receiverClockBiasKey,
      Key tropoZenithWetKey, Key slantIonoKey,
      double measuredPseudorange, const Point3& satellitePosition,
      double tropoWetMapping, double ionoCoefficient,
      double satelliteClockBias = 0.0,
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
 * @ingroup navigation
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

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use unwhitenedError(values, H) for batched evaluation.
  Vector1 evaluateError(const Pose3& pose, const double& receiverClockBias,
                        const double& tropoZenithWet, const double& slantIono,
                        OptionalMatrixType Hpose = nullptr,
                        OptionalMatrixType Hclock = nullptr,
                        OptionalMatrixType Htropo = nullptr,
                        OptionalMatrixType Hiono = nullptr) const {
    return this->evaluateScalar(pose, receiverClockBias, tropoZenithWet,
                                slantIono, Hpose, Hclock, Htropo, Hiono);
  }
#endif

  /// Append one observation and its satellite-specific keys.
  void add(Key slantIonoKey, const Row& observation) {
    this->addIndependent({slantIonoKey}, observation);
  }

  typedef std::shared_ptr<UndifferencedPseudorangeFactorArm> shared_ptr;
  typedef UndifferencedPseudorangeFactorArm This;

  UndifferencedPseudorangeFactorArm() = default;
  virtual ~UndifferencedPseudorangeFactorArm() = default;

  /// Construct a single observation using the body pose and antenna offset.
  UndifferencedPseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key tropoZenithWetKey,
      Key slantIonoKey, double measuredPseudorange,
      const Point3& satellitePosition, const gnss::LeverArm& arm,
      double tropoWetMapping, double ionoCoefficient,
      double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Pass a gnss::LeverArm with the offset and optional frame.
  UndifferencedPseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key tropoZenithWetKey,
      Key slantIonoKey, double measuredPseudorange,
      const Point3& satellitePosition, const Point3& leverArm,
      double tropoWetMapping, double ionoCoefficient,
      double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// @deprecated Pass a gnss::LeverArm with the offset and optional frame.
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
 * @ingroup navigation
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

  /** default constructor - only use for serialization */
  PseudorangeFactorArm() = default;

  ~PseudorangeFactorArm() override = default;

  /// Construct a batch using the antenna configuration for this epoch.
  PseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, const gnss::LeverArm& arm,
      std::vector<gnss::Observation<gnss::Pseudorange>> measurements = {},
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /// Construct a single observation using the body pose and antenna offset.
  PseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, double measuredPseudorange,
      const Point3& satellitePosition, const gnss::LeverArm& arm,
      double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Pass a gnss::LeverArm with the offset and optional frame.
  PseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, double measuredPseudorange,
      const Point3& satellitePosition, const Point3& leverArm,
      double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// @deprecated Pass a gnss::LeverArm with the offset and optional frame.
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

  /// Unwhitened residual vector of size observations().size().
  Vector evaluateError(const Pose3& pose, const double& receiverClockBias,
                       OptionalMatrixType H_pose = nullptr,
                       OptionalMatrixType HreceiverClockBias = nullptr) const;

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
  /// Serialization function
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
struct traits<PseudorangeFactorArm>
    : public Testable<PseudorangeFactorArm> {};

namespace gnss {

/// Code epochs with an eliminated clock and the original typed interface.
template <bool Arm>
class ClockEliminatingCodeBatch
    : public ClockEliminatingMeasurementFactor<DifferencedPseudorange, Arm, 0> {
  using Base =
      ClockEliminatingMeasurementFactor<DifferencedPseudorange, Arm, 0>;
  using State = PositionState<Arm>;
  using typename Base::Robust;
  using typename Base::Row;

 protected:
  ClockEliminatingCodeBatch() = default;

  ClockEliminatingCodeBatch(Key key, ClockElimination mode,
                            const Robust& robust,
                            const ArmStorage<Arm>& storage = {})
      : Base({key}, robust, storage) {
    this->setClockElimination(mode);
  }

  ClockEliminatingCodeBatch(const SharedNoiseModel& noise, Key key,
                            const Row& reference, std::vector<Row> targets,
                            const ArmStorage<Arm>& storage = {})
      : ClockEliminatingCodeBatch(key, ClockElimination::DoubleDifference,
                                  nullptr, storage) {
    this->appendObservation({}, reference);
    for (const auto& target : targets) this->appendObservation({}, target);
    this->noiseModel_ = noise;
  }

  ClockEliminatingCodeBatch(Key key, const Row& reference,
                            std::vector<Row> targets, const Robust& robust,
                            const ArmStorage<Arm>& storage = {})
      : ClockEliminatingCodeBatch(key, ClockElimination::DoubleDifference,
                                  robust, storage) {
    add(reference);
    for (const auto& target : targets) add(target);
  }

 public:
  Vector evaluateError(const State& state,
                       OptionalMatrixType Hstate = nullptr) const {
    return this->evaluateClockRows(state, Hstate);
  }

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Pass a Matrix* (e.g. &H) instead of Matrix&.
  Vector evaluateError(const State& state, Matrix& Hstate) const {
    return evaluateError(state, &Hstate);
  }
#endif

  ClockElimination clockElimination() const {
    return this->clockEliminationMode();
  }

  /// Append a satellite observation. The first row is the DD reference.
  void add(const Row& row) {
    if (this->keys_.empty())
      throw std::logic_error("Use an epoch constructor to add DD observations");
    Row checked = row;
    this->prepare(checked, this->observations_.empty());
    SharedNoiseModel noise;
    if (this->doubleDifferenceMode()) {
      if (this->observations_.size() == 2 &&
          this->observations_.front().sigma == 0.0) {
        // A released scalar constructor may have supplied its own noise model.
        double sigma;
        Robust robust;
        extractScalarNoiseModel(this->noiseModel_, sigma, robust);
        if (!(sigma > 0.0) || !std::isfinite(sigma))
          throw std::invalid_argument(
              "Cannot extend a constrained DD observation");
        Vector2 sigmas(sigma, checked.sigma);
        noise = sharedReferenceNoise(0.0, sigmas, robust);
        this->appendObservation({}, checked);
        this->observations_[1].sigma = sigma;
        this->robust_ = std::move(robust);
        this->noiseModel_ = std::move(noise);
        return;
      }
    }
    noise = this->noiseWith(checked);
    this->appendObservation({}, std::move(checked));
    this->noiseModel_ = std::move(noise);
  }
};

}  // namespace gnss

/**
 * Double-difference pseudorange factor for one reference and multiple targets.
 *
 * Group observations by epoch, constellation and frequency. For independent
 * single differences, the DD covariance is diag(target variances) plus the
 * reference variance in every entry. To reproduce independent scalar factors,
 * use zero reference sigma and supply each DD sigma on its target.
 *
 * For robust estimation with nonzero reference sigma, prefer
 * ReweightScheme::Block because whitening mixes residuals across targets.
 * Use ReweightScheme::Scalar only with zero reference sigma, when each
 * whitened residual corresponds to a single target.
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
 * The only key is the rover's ECEF Point3 in meters. Use
 * DifferentialPseudorangeFactor to estimate a correction explicitly.
 *
 * @ingroup navigation
 */
class GTSAM_EXPORT DoubleDifferencePseudorangeFactor
    : public gnss::ClockEliminatingCodeBatch<false> {
 private:
  using Base = ClockEliminatingCodeBatch;

 public:
  using Base::evaluateError;

  /// Construct an empty epoch. In DD mode the first observation is the
  /// reference.
  explicit DoubleDifferencePseudorangeFactor(
      Key positionKey,
      gnss::ClockElimination mode = gnss::ClockElimination::DoubleDifference,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base(positionKey, mode, robust) {}

  typedef std::shared_ptr<DoubleDifferencePseudorangeFactor> shared_ptr;
  typedef DoubleDifferencePseudorangeFactor This;

  DoubleDifferencePseudorangeFactor() = default;

  virtual ~DoubleDifferencePseudorangeFactor() = default;

  /// Construct a batch sharing the same reference satellite.
  DoubleDifferencePseudorangeFactor(
      Key positionKey,
      const gnss::Observation<gnss::DifferencedPseudorange>& reference,
      std::vector<gnss::Observation<gnss::DifferencedPseudorange>> targets = {},
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /**
   * @param positionKey   Rover Point3 ECEF position.
   * @param prRovRef      Rover pseudorange for ref satellite [m].
   * @param prBaseRef     Base pseudorange for ref satellite [m].
   * @param prRovTarget   Rover pseudorange for target satellite [m].
   * @param prBaseTarget  Base pseudorange for target satellite [m].
   * @param satRefRov     Ref satellite ECEF at rover observation time [m].
   * @param satTargetRov  Target satellite ECEF at rover observation time [m].
   * @param satRefBase    Ref satellite ECEF at base observation time [m].
   * @param satTargetBase Target satellite ECEF at base observation time [m].
   * @param basePos       Base station ECEF position [m].
   * @param model         1-D noise model.
   */
  DoubleDifferencePseudorangeFactor(
      Key positionKey,
      double prRovRef, double prBaseRef,
      double prRovTarget, double prBaseTarget,
      const Point3& satRefRov, const Point3& satTargetRov,
      const Point3& satRefBase, const Point3& satTargetBase,
      const Point3& basePos,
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
    if (version != 3)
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
 * @ingroup navigation
 */
class GTSAM_EXPORT DoubleDifferencePseudorangeFactorArm
    : public gnss::ClockEliminatingCodeBatch<true> {
 private:
  using Base = ClockEliminatingCodeBatch;

 public:
  using Base::evaluateError;

  /// Construct an empty epoch. In DD mode the first observation is the
  /// reference.
  explicit DoubleDifferencePseudorangeFactorArm(
      Key poseKey, const gnss::LeverArm& arm,
      gnss::ClockElimination mode = gnss::ClockElimination::DoubleDifference,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr)
      : Base(poseKey, mode, robust, {arm}) {}

  typedef std::shared_ptr<DoubleDifferencePseudorangeFactorArm> shared_ptr;
  typedef DoubleDifferencePseudorangeFactorArm This;

  DoubleDifferencePseudorangeFactorArm() = default;

  virtual ~DoubleDifferencePseudorangeFactorArm() = default;

  /// Construct a batch with a shared reference satellite.
  DoubleDifferencePseudorangeFactorArm(
      Key poseKey, const gnss::LeverArm& arm,
      const gnss::Observation<gnss::DifferencedPseudorange>& reference,
      std::vector<gnss::Observation<gnss::DifferencedPseudorange>> targets = {},
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /// Construct one reference-minus-target double difference.
  DoubleDifferencePseudorangeFactorArm(
      Key poseKey, double prRovRef, double prBaseRef, double prRovTarget,
      double prBaseTarget, const Point3& satRefRov, const Point3& satTargetRov,
      const Point3& satRefBase, const Point3& satTargetBase,
      const Point3& basePos, const gnss::LeverArm& arm,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Pass a gnss::LeverArm with the offset and optional frame.
  DoubleDifferencePseudorangeFactorArm(
      Key poseKey, double prRovRef, double prBaseRef, double prRovTarget,
      double prBaseTarget, const Point3& satRefRov, const Point3& satTargetRov,
      const Point3& satRefBase, const Point3& satTargetBase,
      const Point3& basePos, const Point3& leverArm,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// @deprecated Pass a gnss::LeverArm with the offset and optional frame.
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
    if (version != 3)
      throw std::invalid_argument("Unsupported GNSS archive version");
    Base::serializeClockBatch(ar, *this);
  }
#endif
};

template <>
struct traits<DoubleDifferencePseudorangeFactorArm>
    : public Testable<DoubleDifferencePseudorangeFactorArm> {};

/// Share the batch evaluator while retaining the typed scalar factor API.
template <bool Arm>
class DifferentialPseudorangeFactorBase
    : public gnss::CorrectedMeasurementBatch<gnss::Pseudorange, Arm> {
  using State = gnss::PositionState<Arm>;
  using Batch = gnss::CorrectedMeasurementBatch<gnss::Pseudorange, Arm>;
  using typename Batch::Robust;

  bool scalar_ = false;

  void setScalar(Key correctionKey, double measuredPseudorange,
                 const Point3& satellitePosition, double satelliteClockBias);

  auto scalarResidual() const {
    return [this](const Point3& antenna, double clock, double correction,
                  auto&& Hposition, auto&& Hclock, auto&& Hcorrection) {
      return gnss::CorrectionEpoch<gnss::Pseudorange>::correctedResidual(
          this->observation(), antenna, clock, correction,
          std::forward<decltype(Hcorrection)>(Hcorrection),
          std::forward<decltype(Hposition)>(Hposition),
          std::forward<decltype(Hclock)>(Hclock));
    };
  }

  Vector1 evaluateScalar(
      const State& receiver, const double& receiverClockBias,
      const double& differentialCorrection,
      OptionalMatrixType Hreceiver = nullptr,
      OptionalMatrixType HreceiverClockBias = nullptr,
      OptionalMatrixType HdifferentialCorrection = nullptr) const;

 protected:
  DifferentialPseudorangeFactorBase() = default;

  DifferentialPseudorangeFactorBase(Key receiverKey, Key receiverClockBiasKey,
                                    const Robust& robust,
                                    const gnss::ArmStorage<Arm>& arm = {});

  DifferentialPseudorangeFactorBase(Key receiverKey, Key receiverClockBiasKey,
                                    Key differentialCorrectionKey,
                                    double measuredPseudorange,
                                    const Point3& satellitePosition,
                                    double satelliteClockBias,
                                    const SharedNoiseModel& model,
                                    const gnss::ArmStorage<Arm>& arm = {});

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  template <class Archive, class Derived>
  void serializeDifferential(Archive& ar, Derived& factor) {
    this->serializeBatch(ar, factor);
    ar& BOOST_SERIALIZATION_NVP(scalar_);
  }
#endif

 public:
  using NoiseModelFactor::unwhitenedError;
  using typename Batch::Row;

  /// Append a code observation with an explicit satellite correction key.
  void add(Key differentialCorrectionKey, const Row& observation);

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use unwhitenedError(values, H) for batched evaluation.
  Vector1 evaluateError(
      const State& receiver, const double& receiverClockBias,
      const double& differentialCorrection,
      OptionalMatrixType Hreceiver = nullptr,
      OptionalMatrixType HreceiverClockBias = nullptr,
      OptionalMatrixType HdifferentialCorrection = nullptr) const {
    return evaluateScalar(receiver, receiverClockBias, differentialCorrection,
                          Hreceiver, HreceiverClockBias,
                          HdifferentialCorrection);
  }

  /// @deprecated Use keys()[0..2] instead.
  Key key1() const { return this->keys_[0]; }
  Key key2() const { return this->keys_[1]; }
  Key key3() const { return this->keys_[2]; }

  /// @deprecated Pass Matrix* (or use unwhitenedError) instead of Matrix&.
  Vector1 evaluateError(const State& receiver, const double& receiverClockBias,
                        const double& differentialCorrection,
                        Matrix& Hreceiver) const {
    return evaluateScalar(receiver, receiverClockBias, differentialCorrection,
                          &Hreceiver);
  }
  Vector1 evaluateError(const State& receiver, const double& receiverClockBias,
                        const double& differentialCorrection, Matrix& Hreceiver,
                        Matrix& HreceiverClockBias) const {
    return evaluateScalar(receiver, receiverClockBias, differentialCorrection,
                          &Hreceiver, &HreceiverClockBias);
  }
  Vector1 evaluateError(const State& receiver, const double& receiverClockBias,
                        const double& differentialCorrection, Matrix& Hreceiver,
                        Matrix& HreceiverClockBias,
                        Matrix& HdifferentialCorrection) const {
    return evaluateScalar(receiver, receiverClockBias, differentialCorrection,
                          &Hreceiver, &HreceiverClockBias,
                          &HdifferentialCorrection);
  }
#endif

  /// Return unwhitened rows and one Jacobian block per distinct key.
  Vector unwhitenedError(const Values& values,
                         OptionalMatrixVecType H = nullptr) const override;
  double error(const Values& values) const override;
  GaussianFactor::shared_ptr linearize(const Values& values) const override;
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override;
};

extern template class DifferentialPseudorangeFactorBase<false>;
extern template class DifferentialPseudorangeFactorBase<true>;

/// Differential code factor with explicit receiver clock and correction keys.
class GTSAM_EXPORT DifferentialPseudorangeFactor
    : public DifferentialPseudorangeFactorBase<false> {
  using Base = DifferentialPseudorangeFactorBase<false>;

 public:
  using This = DifferentialPseudorangeFactor;
  using shared_ptr = std::shared_ptr<This>;

  DifferentialPseudorangeFactor() = default;

  /// Construct an empty batch with the shared receiver keys.
  DifferentialPseudorangeFactor(
      Key receiverPositionKey, Key receiverClockBiasKey,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /// Construct one observation with a caller-supplied noise model.
  DifferentialPseudorangeFactor(
      Key receiverPositionKey, Key receiverClockBiasKey,
      Key differentialCorrectionKey, double measuredPseudorange,
      const Point3& satellitePosition, double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<This>(*this);
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class Archive>
  void serialize(Archive& ar, unsigned int version) {
    if (version != 4)
      throw std::invalid_argument("Unsupported GNSS archive version");
    this->serializeDifferential(ar, *this);
  }
#endif
};

template <>
struct traits<DifferentialPseudorangeFactor>
    : public Testable<DifferentialPseudorangeFactor> {};

/// Differential code measured at an antenna driven by a body pose.
class GTSAM_EXPORT DifferentialPseudorangeFactorArm
    : public DifferentialPseudorangeFactorBase<true> {
  using Base = DifferentialPseudorangeFactorBase<true>;

 public:
  using This = DifferentialPseudorangeFactorArm;
  using shared_ptr = std::shared_ptr<This>;

  DifferentialPseudorangeFactorArm() = default;

  /// Construct an empty batch with a fixed antenna configuration.
  DifferentialPseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, const gnss::LeverArm& arm,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /// Construct one observation with a caller-supplied noise model.
  DifferentialPseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key differentialCorrectionKey,
      double measuredPseudorange, const Point3& satellitePosition,
      const gnss::LeverArm& arm, double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Pass a gnss::LeverArm.
  DifferentialPseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key differentialCorrectionKey,
      double measuredPseudorange, const Point3& satellitePosition,
      const Point3& leverArm, double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// @deprecated Pass a gnss::LeverArm with the navigation transform.
  DifferentialPseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key differentialCorrectionKey,
      double measuredPseudorange, const Point3& satellitePosition,
      const Point3& leverArm, const Pose3& ecef_T_nav,
      double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));
#endif

  NonlinearFactor::shared_ptr clone() const override {
    return std::make_shared<This>(*this);
  }

  /// Antenna configuration shared by all observations.
  const gnss::LeverArm& arm() const { return this->arm_; }

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Use arm().b.
  const Point3& leverArm() const { return arm().b; }
  /// @deprecated Use arm().ecef_T_nav.
  const std::optional<Pose3>& ecefTnav() const { return arm().ecef_T_nav; }
#endif

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class Archive>
  void serialize(Archive& ar, unsigned int version) {
    if (version != 5)
      throw std::invalid_argument("Unsupported GNSS archive version");
    this->serializeDifferential(ar, *this);
  }
#endif
};

template <>
struct traits<DifferentialPseudorangeFactorArm>
    : public Testable<DifferentialPseudorangeFactorArm> {};

}  // namespace gtsam

#if GTSAM_ENABLE_BOOST_SERIALIZATION
BOOST_CLASS_VERSION(gtsam::UndifferencedPseudorangeFactor, 2)
BOOST_CLASS_VERSION(gtsam::UndifferencedPseudorangeFactorArm, 3)
BOOST_CLASS_VERSION(gtsam::DoubleDifferencePseudorangeFactor, 3)
BOOST_CLASS_VERSION(gtsam::DoubleDifferencePseudorangeFactorArm, 3)
BOOST_CLASS_VERSION(gtsam::DifferentialPseudorangeFactor, 4)
BOOST_CLASS_VERSION(gtsam::DifferentialPseudorangeFactorArm, 5)
#endif
