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

/**
 * Storage for the common fields of a pseudorange observation.
 *
 * Aliased to the shared GnssMeasurementBase.  In this alias the
 * `measurement_` field stores the pseudorange measurement in meters.
 */
using PseudorangeBase = GnssMeasurementBase;

/**
 * Single satellite pseudorange observation for PseudorangeFactor[Arm].
 *
 * Stores the measured pseudorange, satellite ECEF position, satellite clock
 * bias, and 1-D standard deviation for one satellite at a single epoch.
 *
 * Supply the position and standard deviation in meters and the clock bias
 * in seconds. All records in a factor share the receiver state and clock.
 *
 * @ingroup navigation
 */
struct GTSAM_EXPORT PseudorangeMeasurement {
  double measuredPseudorange = 0.0;   ///< Measured pseudorange [m].
  Point3 satellitePosition{0, 0, 0};  ///< Satellite ECEF position [m].
  double satelliteClockBias = 0.0;    ///< Satellite clock bias [s].
  double sigma = 1.0;                 ///< 1-D standard deviation [m], > 0.

  PseudorangeMeasurement() = default;
  PseudorangeMeasurement(double measuredPseudorange,
                         const Point3& satellitePosition,
                         double satelliteClockBias = 0.0, double sigma = 1.0);

  /// Print the measurement.
  void print(const std::string& s = "") const;

  /// Check equality up to a tolerance.
  bool equals(const PseudorangeMeasurement& other, double tol = 1e-9) const;

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_NVP(measuredPseudorange);
    ar& BOOST_SERIALIZATION_NVP(satellitePosition);
    ar& BOOST_SERIALIZATION_NVP(satelliteClockBias);
    ar& BOOST_SERIALIZATION_NVP(sigma);
  }
#endif
};

template <>
struct traits<PseudorangeMeasurement>
    : public Testable<PseudorangeMeasurement> {};

namespace gnss {

/// Code observations share a single clock bias in seconds.
template <>
struct Epoch<Pseudorange> {
  using Measurement = PseudorangeMeasurement;
  using Clocks = std::tuple<double>;

  /// Prepare the fixed satellite model and the observed range in meters.
  template <class Receiver = PointReceiver>
  static Observation<Pseudorange> observation(const Measurement& row,
                                              const Receiver& = {}) {
    return {{row.satellitePosition, row.satelliteClockBias},
            row.measuredPseudorange,
            row.sigma};
  }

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
 * Construct with a vector of PseudorangeMeasurements or incrementally via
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
    : public gnss::BatchedMeasurementFactor<gnss::Pseudorange,
                                            gnss::PointReceiver> {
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
      std::vector<PseudorangeMeasurement> measurements = {},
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

  /// Unwhitened residual vector of size measurements().size().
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
    Base::serializeMeasurements(ar);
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
    : public gnss::MeasurementFactor<gnss::Undifferenced<gnss::Pseudorange>,
                                     gnss::PointReceiver> {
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
                                     gnss::PoseReceiver> {
 private:
  using Base = MeasurementFactor;

 public:
  using Base::evaluateError;
  typedef std::shared_ptr<UndifferencedPseudorangeFactorArm> shared_ptr;
  typedef UndifferencedPseudorangeFactorArm This;

  UndifferencedPseudorangeFactorArm() = default;
  virtual ~UndifferencedPseudorangeFactorArm() = default;

  /// Construct with an ECEF pose key.
  UndifferencedPseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key tropoZenithWetKey,
      Key slantIonoKey, double measuredPseudorange,
      const Point3& satellitePosition, const Point3& leverArm,
      double tropoWetMapping, double ionoCoefficient,
      double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// Construct with a local nav-frame pose key + ecef_T_nav.
  UndifferencedPseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key tropoZenithWetKey,
      Key slantIonoKey, double measuredPseudorange,
      const Point3& satellitePosition, const Point3& leverArm,
      const Pose3& ecef_T_nav, double tropoWetMapping, double ionoCoefficient,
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

  /// Vector from the body origin to the antenna in body coordinates, in meters.
  inline const Point3& leverArm() const { return receiver_.arm.b; }
  /// Transform from local navigation coordinates to ECEF, if supplied.
  inline const std::optional<Pose3>& ecefTnav() const {
    return receiver_.arm.ecef_T_nav;
  }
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
    gnss::serializePpp(ar, observation_, &receiver_.arm);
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
                                     gnss::PointReceiver, Vector1> {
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
    : public gnss::BatchedMeasurementFactor<gnss::Pseudorange,
                                            gnss::PoseReceiver> {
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

  /// Construct a batched PseudorangeFactorArm from measurements (ECEF pose).
  PseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, const Point3& leverArm,
      std::vector<PseudorangeMeasurement> measurements = {},
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /// Construct a batched PseudorangeFactorArm from measurements (nav pose).
  PseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, const Point3& leverArm,
      const Pose3& ecef_T_nav,
      std::vector<PseudorangeMeasurement> measurements = {},
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /**
   * Construct a single-satellite PseudorangeFactorArm (ECEF pose key; scalar
   * convenience constructor).
   */
  PseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, double measuredPseudorange,
      const Point3& satellitePosition, const Point3& leverArm,
      double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /**
   * Construct a single-satellite PseudorangeFactorArm with ecef_T_nav (local
   * nav frame pose key; scalar convenience constructor).
   */
  PseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, double measuredPseudorange,
      const Point3& satellitePosition, const Point3& leverArm,
      const Pose3& ecef_T_nav, double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// @return a deep copy of this factor
  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        std::make_shared<This>(*this));
  }

  /// Unwhitened residual vector of size measurements().size().
  Vector evaluateError(const Pose3& pose, const double& receiverClockBias,
                       OptionalMatrixType H_pose = nullptr,
                       OptionalMatrixType HreceiverClockBias = nullptr) const;

  /// return the lever arm, a position in the body frame
  inline const Point3& leverArm() const { return receiver_.arm.b; }

  /// return the optional ecef_T_nav transform
  inline const std::optional<Pose3>& ecefTnav() const {
    return receiver_.arm.ecef_T_nav;
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION  ///
  /// Serialization function
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    Base::serializeBase(ar, *this);
    ar& boost::serialization::make_nvp("bL_", receiver_.arm.b);
    ar& boost::serialization::make_nvp("ecef_T_nav_", receiver_.arm.ecef_T_nav);
    Base::serializeMeasurements(ar);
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
                                     gnss::PoseReceiver, Vector1> {
 private:
  using Base = MeasurementFactor;

 public:
  using Base::evaluateError;
  typedef std::shared_ptr<DifferentialPseudorangeFactorArm> shared_ptr;
  typedef DifferentialPseudorangeFactorArm This;

  DifferentialPseudorangeFactorArm() = default;
  virtual ~DifferentialPseudorangeFactorArm() = default;

  DifferentialPseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key differentialCorrectionKey,
      double measuredPseudorange, const Point3& satellitePosition,
      const Point3& leverArm, double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  DifferentialPseudorangeFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key differentialCorrectionKey,
      double measuredPseudorange, const Point3& satellitePosition,
      const Point3& leverArm, const Pose3& ecef_T_nav,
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
  inline const Point3& leverArm() const { return receiver_.arm.b; }
  inline const std::optional<Pose3>& ecefTnav() const {
    return receiver_.arm.ecef_T_nav;
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    Base::serializeBase(ar, *this);
    gnss::serializeRange(ar, observation_.measured,
                         observation_.model.pseudorange);
    ar& boost::serialization::make_nvp("bL_", receiver_.arm.b);
    ar& boost::serialization::make_nvp("ecef_T_nav_", receiver_.arm.ecef_T_nav);
  }
#endif
};

/// traits
template <>
struct traits<DifferentialPseudorangeFactorArm>
    : public Testable<DifferentialPseudorangeFactorArm> {};

/**
 * Rover-minus-base code observation for a single satellite.
 *
 * The constructor subtracts the base pseudorange from the rover pseudorange.
 * Supply the satellite's ECEF position at each receiver's observation time
 * to account for satellite motion. The standard deviation applies to the
 * difference in meters.
 *
 * DoubleDifferencePseudorangeFactor uses one such observation as the
 * reference and one per target. A zero reference sigma selects independent
 * double-difference weights supplied by the targets.
 *
 * @ingroup navigation
 */
struct GTSAM_EXPORT SingleDifferencePseudorangeMeasurement {
  double pseudorange = 0.0;  ///< Rover minus base pseudorange [m].
  Point3 satRov{0, 0, 0};    ///< Satellite ECEF at rover time [m].
  Point3 satBase{0, 0, 0};   ///< Satellite ECEF at base time [m].
  double sigma = 1.0;        ///< Single-difference standard deviation [m].

  /// Default constructor for serialization.
  SingleDifferencePseudorangeMeasurement() = default;

  /// Form one single difference from two raw pseudoranges in meters.
  SingleDifferencePseudorangeMeasurement(double prRov, double prBase,
                                         const Point3& satRov,
                                         const Point3& satBase,
                                         double sigma = 1.0);

  /// Print the measurement.
  void print(const std::string& s = "") const;

  /// Compare the measurement, geometry and uncertainty.
  bool equals(const SingleDifferencePseudorangeMeasurement& other,
              double tol = 1e-9) const;

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_NVP(pseudorange);
    ar& BOOST_SERIALIZATION_NVP(satRov);
    ar& BOOST_SERIALIZATION_NVP(satBase);
    ar& BOOST_SERIALIZATION_NVP(sigma);
  }
#endif
};

template <>
struct traits<SingleDifferencePseudorangeMeasurement>
    : public Testable<SingleDifferencePseudorangeMeasurement> {};

namespace gnss {

/// Build the joint noise model for code rows with a shared reference.
GTSAM_EXPORT SharedNoiseModel sharedReferenceNoise(
    double refSigma, const std::vector<Observation<SingleDifference>>& targets,
    const noiseModel::mEstimator::Base::shared_ptr& robust);

#if GTSAM_ENABLE_BOOST_SERIALIZATION
/// Preserve the flat satellite fields of existing code factor archives.
template <class Archive>
void serialize(Archive& ar, Observation<SingleDifference>& row, unsigned int) {
  using boost::serialization::make_nvp;
  ar& make_nvp("satRov", row.model.satelliteAtRover);
  ar& make_nvp("baseRange", row.model.baseRange);
  ar& make_nvp("pseudorange", row.measured);
  ar& make_nvp("sigma", row.sigma);
}

/// The original archive packs the reference and targets in one vector.
struct CodeArchive {
  Point3 basePos_;
  std::vector<Observation<SingleDifference>> satellites_;

  template <class Archive>
  void serialize(Archive& ar, unsigned int) {
    ar& BOOST_SERIALIZATION_NVP(basePos_);
    ar& BOOST_SERIALIZATION_NVP(satellites_);
  }
};
#endif

/// Code observations share a fixed base and one receiver key.
template <class Receiver>
class DifferencedMeasurementFactor<SingleDifference, Receiver>
    : public DifferencedRows<SingleDifference, Receiver,
                             NoiseModelFactorN<typename Receiver::State>> {
  using Base = DifferencedRows<SingleDifference, Receiver,
                               NoiseModelFactorN<typename Receiver::State>>;
  using typename Base::Row;
  using typename Base::State;
  using Record = SingleDifferencePseudorangeMeasurement;
  using Robust = noiseModel::mEstimator::Base::shared_ptr;
  Point3 basePos_ = Point3::Zero();

  Row prepare(const Record& record, bool reference) const {
    if (!std::isfinite(record.sigma) || record.sigma < 0 ||
        (!reference && record.sigma == 0)) {
      throw std::invalid_argument(
          "DD sigmas must be finite and positive except for a fixed reference");
    }
    return {{record.satRov, record.satBase, basePos_},
            record.pseudorange,
            record.sigma};
  }

 protected:
  DifferencedMeasurementFactor() = default;

  DifferencedMeasurementFactor(const SharedNoiseModel& noise, Key key,
                               const Point3& base, const Record& reference,
                               const std::vector<Record>& targets,
                               const Receiver& receiver = {})
      : Base(noise, {key}, receiver), basePos_(base) {
    this->reference_ = prepare(reference, true);
    this->targets_.reserve(targets.size());
    for (const auto& target : targets)
      this->targets_.push_back(prepare(target, false));
  }

  DifferencedMeasurementFactor(Key key, const Point3& base,
                               const Record& reference,
                               const std::vector<Record>& targets,
                               const Robust& robust,
                               const Receiver& receiver = {})
      : DifferencedMeasurementFactor(nullptr, key, base, reference, targets,
                                     receiver) {
    this->noiseModel_ =
        sharedReferenceNoise(this->reference_.sigma, this->targets_, robust);
  }

  bool sameCode(const DifferencedMeasurementFactor& other, double tol) const {
    // The factor's joint noise model already compares the target variances.
    const auto same = [tol](const Row& a, const Row& b) {
      return traits<Point3>::Equals(a.model.satelliteAtRover,
                                    b.model.satelliteAtRover, tol) &&
             traits<double>::Equals(a.model.baseRange, b.model.baseRange,
                                    tol) &&
             traits<double>::Equals(a.measured, b.measured, tol);
    };
    return traits<Point3>::Equals(basePos_, other.basePos_, tol) &&
           traits<double>::Equals(this->reference_.sigma,
                                  other.reference_.sigma, tol) &&
           same(this->reference_, other.reference_) &&
           std::equal(this->targets_.begin(), this->targets_.end(),
                      other.targets_.begin(), other.targets_.end(), same);
  }

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  template <class Archive>
  void serializeFields(Archive& ar) {
    CodeArchive data;
    if constexpr (Archive::is_saving::value) {
      data.basePos_ = basePos_;
      data.satellites_.push_back(this->reference_);
      data.satellites_.insert(data.satellites_.end(), this->targets_.begin(),
                              this->targets_.end());
    }
    ar& boost::serialization::make_nvp("dd_", data);
    if constexpr (Archive::is_loading::value) {
      basePos_ = data.basePos_;
      this->reference_ = data.satellites_.at(0);
      this->targets_.assign(data.satellites_.begin() + 1,
                            data.satellites_.end());
    }
  }
#endif

 public:
  using Base::evaluateError;

  /// Append a target only after its extended covariance has been validated.
  void add(const Record& target) {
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
    targets.push_back(prepare(target, false));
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
    : public gnss::DifferencedMeasurementFactor<gnss::SingleDifference,
                                                gnss::PointReceiver> {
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
      Key positionKey, const Point3& basePos,
      const SingleDifferencePseudorangeMeasurement& reference,
      const std::vector<SingleDifferencePseudorangeMeasurement>& targets = {},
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
    Base::serializeFields(ar);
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
    : public gnss::DifferencedMeasurementFactor<gnss::SingleDifference,
                                                gnss::PoseReceiver> {
 private:
  using Base = DifferencedMeasurementFactor;

 public:
  using Base::evaluateError;
  typedef std::shared_ptr<DoubleDifferencePseudorangeFactorArm> shared_ptr;
  typedef DoubleDifferencePseudorangeFactorArm This;

  DoubleDifferencePseudorangeFactorArm() = default;

  virtual ~DoubleDifferencePseudorangeFactorArm() = default;

  /// Construct a batch sharing the same reference satellite.
  DoubleDifferencePseudorangeFactorArm(
      Key poseKey, const Point3& basePos, const Point3& leverArm,
      const SingleDifferencePseudorangeMeasurement& reference,
      const std::vector<SingleDifferencePseudorangeMeasurement>& targets = {},
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /// Construct a batch sharing the same reference satellite in a local frame.
  DoubleDifferencePseudorangeFactorArm(
      Key poseKey, const Point3& basePos, const Point3& leverArm, const Pose3& ecef_T_nav,
      const SingleDifferencePseudorangeMeasurement& reference,
      const std::vector<SingleDifferencePseudorangeMeasurement>& targets = {},
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  DoubleDifferencePseudorangeFactorArm(
      Key poseKey,
      double prRovRef, double prBaseRef,
      double prRovTarget, double prBaseTarget,
      const Point3& satRefRov, const Point3& satTargetRov,
      const Point3& satRefBase, const Point3& satTargetBase,
      const Point3& basePos, const Point3& leverArm,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  DoubleDifferencePseudorangeFactorArm(
      Key poseKey,
      double prRovRef, double prBaseRef,
      double prRovTarget, double prBaseTarget,
      const Point3& satRefRov, const Point3& satTargetRov,
      const Point3& satRefBase, const Point3& satTargetBase,
      const Point3& basePos, const Point3& leverArm,
      const Pose3& ecef_T_nav,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        gtsam::NonlinearFactor::shared_ptr(new This(*this)));
  }

  void print(const std::string& s = "", const KeyFormatter& keyFormatter =
                                            DefaultKeyFormatter) const override;

  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override;

  inline const Point3& leverArm() const { return receiver_.arm.b; }
  inline const std::optional<Pose3>& ecefTnav() const {
    return receiver_.arm.ecef_T_nav;
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    Base::serializeBase(ar, *this);
    Base::serializeFields(ar);
    ar& boost::serialization::make_nvp("bL_", receiver_.arm.b);
    ar& boost::serialization::make_nvp("ecef_T_nav_", receiver_.arm.ecef_T_nav);
  }
#endif
};

template <>
struct traits<DoubleDifferencePseudorangeFactorArm>
    : public Testable<DoubleDifferencePseudorangeFactorArm> {};

}  // namespace gtsam
