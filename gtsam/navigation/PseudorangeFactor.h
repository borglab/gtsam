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
#include <gtsam/navigation/GnssBatchedMeasurementFactor.h>
#include <gtsam/navigation/GnssCommon.h>
#include <gtsam/navigation/GnssDifferencedMeasurementFactor.h>
#include <gtsam/navigation/GnssMeasurementFactor.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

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
struct Epoch<Pseudorange> {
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
    : public gnss::BatchedMeasurementFactor<gnss::Pseudorange> {
 private:
  using Base = BatchedMeasurementFactor;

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
    : public gnss::MeasurementFactor<gnss::Undifferenced<gnss::Pseudorange>> {
 private:
  using Base = MeasurementFactor;

 public:
  using Base::evaluateError;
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
  inline double tropoMapping() const { return observation_.model.tropoMapping; }
  /// Frequency coefficient before the observable determines the sign.
  inline double ionoCoefficient() const {
    return observation_.model.ionoCoefficient;
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    Base::serializeBase(ar, *this);
    gnss::serializePpp(ar, observation_);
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
    : public gnss::MeasurementFactor<gnss::Undifferenced<gnss::Pseudorange>,
                                     true> {
 private:
  using Base = MeasurementFactor;

 public:
  using Base::evaluateError;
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
  inline double tropoMapping() const { return observation_.model.tropoMapping; }
  /// Frequency coefficient before the observable determines the sign.
  inline double ionoCoefficient() const {
    return observation_.model.ionoCoefficient;
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int version) {
    Base::serializeBase(ar, *this);
    gnss::serializePpp(ar, observation_, &arm_, version);
  }
#endif
};

/// traits
template <>
struct traits<UndifferencedPseudorangeFactorArm>
    : public Testable<UndifferencedPseudorangeFactorArm> {};

/**
 * Simple differentially-corrected pseudorange factor for precise positioning.
 *
 * This factor implements the model prescribed by chapter 5.8.2 from [1],
 * where a reference GNSS receiver with known position provides differential
 * pseudorange corrections for a "user" receiver to eliminate common-mode
 * atmospheric errors. The idea being that spatially local receivers experience
 * the same atmospheric errors since their signal paths pass through the same
 * regions of Earth's atmosphere. Therefore, this factor accepts an additional
 * "differential correction" variable from a reference receiver to cancel-out
 * local-area biases from the user's pseudoranges.
 *
 * Note that this factor is designed for code-phase measurements.
 *
 * Please see the `DifferentialPseudorangeExample.ipynb` notebook
 * for a demonstration of this factor on CORS datasets.
 *
 * The keys are ECEF antenna position @f$p@f$ (Point3, meters), receiver
 * clock bias @f$dt_r@f$ (seconds) and correction @f$d_s@f$ (meters).
 * With Sagnac-corrected range @f$\rho_s@f$ and measured pseudorange
 * @f$P_s@f$, the residual is
 * @f[
 *   e_s = \rho_s(p) + c(dt_r-dt_s) - P_s - d_s.
 * @f]
 *
 * Base and rover factors can share the correction key for a satellite
 * while keeping separate position and clock keys. This lets the graph
 * constrain the base position independently. DoubleDifferencePseudorangeFactor
 * takes a fixed base position and forms differences within the factor.
 *
 * @ingroup navigation
 *
 * REFERENCES:
 * [1] P. Misra et. al., "Global Positioning Systems: Signals, Measurements, and
 * Performance", Second Edition, 2012.
 */
class GTSAM_EXPORT DifferentialPseudorangeFactor
    : public gnss::MeasurementFactor<gnss::Differential<gnss::Pseudorange>,
                                     false, Vector1> {
 private:
  using Base = MeasurementFactor;

 public:
  using Base::evaluateError;
  typedef std::shared_ptr<DifferentialPseudorangeFactor> shared_ptr;
  typedef DifferentialPseudorangeFactor This;

  DifferentialPseudorangeFactor() = default;
  virtual ~DifferentialPseudorangeFactor() = default;

  DifferentialPseudorangeFactor(
      Key receiverPositionKey, Key receiverClockBiasKey,
      Key differentialCorrectionKey, double measuredPseudorange,
      const Point3& satellitePosition, double satelliteClockBias = 0.0,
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
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    Base::serializeBase(ar, *this);
    gnss::serializeRange(ar, observation_.measured,
                         observation_.model.pseudorange);
  }
#endif
};

/// traits
template <>
struct traits<DifferentialPseudorangeFactor>
    : public Testable<DifferentialPseudorangeFactor> {};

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
    : public gnss::BatchedMeasurementFactor<gnss::Pseudorange, true> {
 private:
  using Base = BatchedMeasurementFactor;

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

/**
 * Differentially-corrected pseudorange factor with lever arm correction.
 *
 * Combines the differential correction model of DifferentialPseudorangeFactor
 * with the lever arm compensation of PseudorangeFactorArm. Uses a Pose3
 * (position + attitude) as the receiver state variable.
 *
 * The error model is:
 *   error = geometricRange(satPos, antenna_pos) + c*(dt_u - dt_s)
 *         - pseudorange - correction
 *
 * When the optional ecef_T_nav transform is provided, the pose key is
 * interpreted as a local navigation frame pose (e.g., ENU), and the factor
 * internally converts it to ECEF via ecef_T_body = ecef_T_nav * nav_T_body.
 *
 * Only the pose derivative depends on this mapping. The correction key
 * can be shared with a base receiver's DifferentialPseudorangeFactor.
 *
 * @ingroup navigation
 */
class GTSAM_EXPORT DifferentialPseudorangeFactorArm
    : public gnss::MeasurementFactor<gnss::Differential<gnss::Pseudorange>,
                                     true, Vector1> {
 private:
  using Base = MeasurementFactor;

 public:
  using Base::evaluateError;
  typedef std::shared_ptr<DifferentialPseudorangeFactorArm> shared_ptr;
  typedef DifferentialPseudorangeFactorArm This;

  DifferentialPseudorangeFactorArm() = default;
  virtual ~DifferentialPseudorangeFactorArm() = default;

  /// Construct a single observation using the body pose and antenna offset.
  DifferentialPseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key differentialCorrectionKey,
      double measuredPseudorange, const Point3& satellitePosition,
      const gnss::LeverArm& arm, double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
  /// @deprecated Pass a gnss::LeverArm with the offset and optional frame.
  DifferentialPseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key differentialCorrectionKey,
      double measuredPseudorange, const Point3& satellitePosition,
      const Point3& leverArm, double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// @deprecated Pass a gnss::LeverArm with the offset and optional frame.
  DifferentialPseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key differentialCorrectionKey,
      double measuredPseudorange, const Point3& satellitePosition,
      const Point3& leverArm, const Pose3& ecef_T_nav,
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

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int version) {
    Base::serializeBase(ar, *this);
    gnss::serializeRange(ar, observation_.measured,
                         observation_.model.pseudorange);
    gnss::serializeArm(ar, arm_, version);
  }
#endif
};

/// traits
template <>
struct traits<DifferentialPseudorangeFactorArm>
    : public Testable<DifferentialPseudorangeFactorArm> {};

namespace gnss {

/// Build the joint noise model for code rows with a shared reference.
GTSAM_EXPORT SharedNoiseModel sharedReferenceNoise(
    double refSigma, const std::vector<Observation<SingleDifference>>& targets,
    const noiseModel::mEstimator::Base::shared_ptr& robust);

/// Code observations share a fixed base and one receiver key.
template <bool Arm>
class DifferencedMeasurementFactor<SingleDifference, Arm>
    : public DifferencedRows<SingleDifference, Arm,
                             NoiseModelFactorN<PositionState<Arm>>> {
  using Base = DifferencedRows<SingleDifference, Arm,
                               NoiseModelFactorN<PositionState<Arm>>>;
  using typename Base::Row;
  using typename Base::State;
  using Robust = noiseModel::mEstimator::Base::shared_ptr;

  static void validate(const Row& row, bool reference) {
    if (!std::isfinite(row.sigma) || row.sigma < 0 ||
        (!reference && row.sigma == 0)) {
      throw std::invalid_argument(
          "DD sigmas must be finite and positive except for a fixed reference");
    }
  }

 protected:
  DifferencedMeasurementFactor() = default;

  DifferencedMeasurementFactor(const SharedNoiseModel& noise, Key key,
                               const Row& reference, std::vector<Row> targets,
                               const ArmStorage<Arm>& storage = {})
      : Base(noise, {key}, storage) {
    validate(reference, true);
    for (const auto& target : targets) validate(target, false);
    this->reference_ = reference;
    this->targets_ = std::move(targets);
  }

  DifferencedMeasurementFactor(Key key, const Row& reference,
                               std::vector<Row> targets, const Robust& robust,
                               const ArmStorage<Arm>& storage = {})
      : DifferencedMeasurementFactor(nullptr, key, reference,
                                     std::move(targets), storage) {
    this->noiseModel_ =
        sharedReferenceNoise(this->reference_.sigma, this->targets_, robust);
  }

  bool sameCode(const DifferencedMeasurementFactor& other, double tol) const {
    return traits<double>::Equals(this->reference_.sigma,
                                  other.reference_.sigma, tol) &&
           this->sameRows(other, tol);
  }

 public:
  using Base::evaluateError;

  /// Append a target only after its extended covariance has been validated.
  void add(const Row& target) {
    if (!this->noiseModel_)
      throw std::logic_error("A DD target requires a reference satellite");
    const double sigma = this->reference_.sigma;
    auto targets = this->targets_;
    Robust robust;
    if (targets.size() == 1 && sigma == 0.0) {
      // Recover the original noise of a one-target scalar constructor.
      double first = 1.0;
      extractScalarNoiseModel(this->noiseModel_, first, robust);
      if (!(first > 0.0) || !std::isfinite(first)) {
        throw std::invalid_argument(
            "Cannot extend a constrained DD observation");
      }
      targets.front().sigma = first;
    } else if (const auto wrapper =
                   std::dynamic_pointer_cast<noiseModel::Robust>(
                       this->noiseModel_)) {
      robust = wrapper->robust();
    }
    validate(target, false);
    targets.push_back(target);
    this->noiseModel_ = sharedReferenceNoise(sigma, targets, robust);
    this->targets_.swap(targets);
  }

  /// Subtract each unweighted target residual from the common reference.
  Vector evaluateError(const State& state, Matrix* Hstate) const override {
    return this->template errors<Vector>(state, Hstate, code);
  }

  /// Whiten the receiver columns and signed residuals together.
  GaussianFactor::shared_ptr linearize(const Values& values) const override {
    return linearizeGaussian<JacobianFactor, Base>(
        *this, values, this->targets_.size(),
        [&](const State& state, Matrix& Ab) {
          this->fillRows(state, Ab, code);
        });
  }

 private:
  static double code(const Row& row, const Point3& antenna, bool, Matrix13* H) {
    return row.residual(antenna, H);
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
    : public gnss::DifferencedMeasurementFactor<gnss::SingleDifference> {
 private:
  using Base = DifferencedMeasurementFactor;

 public:
  using Base::evaluateError;
  typedef std::shared_ptr<DoubleDifferencePseudorangeFactor> shared_ptr;
  typedef DoubleDifferencePseudorangeFactor This;

  DoubleDifferencePseudorangeFactor() = default;

  virtual ~DoubleDifferencePseudorangeFactor() = default;

  /// Construct a batch sharing the same reference satellite.
  DoubleDifferencePseudorangeFactor(
      Key positionKey,
      const gnss::Observation<gnss::SingleDifference>& reference,
      std::vector<gnss::Observation<gnss::SingleDifference>> targets = {},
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
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    Base::serializeBase(ar, *this);
    Base::serializeRows(ar);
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
    : public gnss::DifferencedMeasurementFactor<gnss::SingleDifference, true> {
 private:
  using Base = DifferencedMeasurementFactor;

 public:
  using Base::evaluateError;
  typedef std::shared_ptr<DoubleDifferencePseudorangeFactorArm> shared_ptr;
  typedef DoubleDifferencePseudorangeFactorArm This;

  DoubleDifferencePseudorangeFactorArm() = default;

  virtual ~DoubleDifferencePseudorangeFactorArm() = default;

  /// Construct a batch with a shared reference satellite.
  DoubleDifferencePseudorangeFactorArm(
      Key poseKey, const gnss::LeverArm& arm,
      const gnss::Observation<gnss::SingleDifference>& reference,
      std::vector<gnss::Observation<gnss::SingleDifference>> targets = {},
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
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    Base::serializeBase(ar, *this);
    Base::serializeRows(ar);
    ar& boost::serialization::make_nvp("arm_", arm_);
  }
#endif
};

template <>
struct traits<DoubleDifferencePseudorangeFactorArm>
    : public Testable<DoubleDifferencePseudorangeFactorArm> {};

}  // namespace gtsam

#if GTSAM_ENABLE_BOOST_SERIALIZATION
BOOST_CLASS_VERSION(gtsam::UndifferencedPseudorangeFactorArm, 1)
BOOST_CLASS_VERSION(gtsam::DifferentialPseudorangeFactorArm, 1)
#endif
