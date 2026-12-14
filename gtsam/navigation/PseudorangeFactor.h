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
#include <gtsam/nonlinear/NoiseModelFactorN.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#include <optional>
#include <string>
#include <vector>

namespace gtsam {

/**
 * Base class storing common members for GNSS-related pseudorange factors.
 *
 * Aliased to the shared GnssMeasurementBase so that pseudorange and carrier
 * phase factors share a single representation.  In this alias the
 * `measurement_` field stores the pseudorange measurement in meters.
 */
using PseudorangeBase = GnssMeasurementBase;

/**
 * Single satellite pseudorange observation for PseudorangeFactor[Arm].
 *
 * Stores the measured pseudorange, satellite ECEF position, satellite clock
 * bias, and 1-D standard deviation for one satellite at a single epoch.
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

/**
 * GNSS pseudorange factor batching all satellites observed at a single epoch.
 *
 * Implements equation 5.6 [1] for each satellite in the epoch:
 * \rho = r + c[\delta t_u - \delta t^s] + I_{\rho} + T_{\rho} + \epsilon_{\rho}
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
 * @ingroup navigation
 *
 * REFERENCES:
 * [1] P. Misra et. al., "Global Positioning Systems: Signals, Measurements, and
 * Performance", Second Edition, 2012.
 */
class GTSAM_EXPORT PseudorangeFactor : public NonlinearFactor {
 private:
  typedef NonlinearFactor Base;

  std::vector<PseudorangeMeasurement> measurements_;
  noiseModel::mEstimator::Base::shared_ptr robust_;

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

  /// Add a satellite pseudorange measurement to this epoch.
  void add(const PseudorangeMeasurement& measurement);

  /// Total residual dimension (one scalar residual per satellite).
  size_t dim() const override { return measurements_.size(); }

  /// Stored satellite measurements.
  const std::vector<PseudorangeMeasurement>& measurements() const {
    return measurements_;
  }

  /// Optional per-satellite robust M-estimator.
  const noiseModel::mEstimator::Base::shared_ptr& robust() const {
    return robust_;
  }

  /// @return a deep copy of this factor
  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        std::make_shared<This>(*this));
  }

  /// print
  void print(const std::string& s = "", const KeyFormatter& keyFormatter =
                                            DefaultKeyFormatter) const override;

  /// equals
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override;

  /// Unwhitened residual vector of size measurements().size().
  Vector evaluateError(const Point3& receiverPosition,
                       const double& receiverClockBias,
                       OptionalMatrixType HreceiverPos = nullptr,
                       OptionalMatrixType HreceiverClockBias = nullptr) const;

  /// Total negative log-likelihood error summed over all satellites.
  double error(const Values& values) const override;

  /// Linearize all satellites into a single whitened JacobianFactor.
  GaussianFactor::shared_ptr linearize(const Values& values) const override;

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION  ///
  /// Serialization function
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
    ar& BOOST_SERIALIZATION_NVP(measurements_);
    ar& BOOST_SERIALIZATION_NVP(robust_);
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
 *   error = geodist(sat, rcv) + c*(dt_u - dt_s)
 *         + m_w * ZTD_wet + mu_f * I_slant - measuredPseudorange
 *
 * where
 *   - geodist applies the Sagnac correction (see gnss::geodist),
 *   - m_w is the tropospheric wet mapping function evaluated at the predicted
 *     elevation,
 *   - mu_f = (f_1 / f_freq)^2 is the first-order ionospheric coefficient for
 *     the signal frequency (+1 on L1).  Code is delayed by the ionosphere, so
 *     the sign is positive.
 *
 * The mapping function and ionospheric coefficient are held constant per
 * factor; their (second-order) dependence on the pose is neglected, which is
 * standard practice for PPP estimators.
 *
 * @ingroup navigation
 */
class GTSAM_EXPORT UndifferencedPseudorangeFactor
    : public NoiseModelFactorN<Point3, double, double, double>,
      private PseudorangeBase {
 private:
  typedef NoiseModelFactorN<Point3, double, double, double> Base;
  double tropoMap_ = 0.0;   ///< Tropospheric wet mapping function (constant).
  double ionoCoeff_ = 1.0;  ///< Slant-iono coefficient mu_f (constant).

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

  Vector evaluateError(const Point3& receiverPosition,
                       const double& receiverClockBias,
                       const double& tropoZenithWet,
                       const double& slantIono,
                       OptionalMatrixType HreceiverPos,
                       OptionalMatrixType HreceiverClockBias,
                       OptionalMatrixType HtropoZenithWet,
                       OptionalMatrixType HslantIono) const override;

  inline double tropoMapping() const { return tropoMap_; }
  inline double ionoCoefficient() const { return ionoCoeff_; }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
    ar& BOOST_SERIALIZATION_NVP(measurement_);
    ar& BOOST_SERIALIZATION_NVP(satPos_);
    ar& BOOST_SERIALIZATION_NVP(satClkBias_);
    ar& BOOST_SERIALIZATION_NVP(tropoMap_);
    ar& BOOST_SERIALIZATION_NVP(ionoCoeff_);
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
 * @ingroup navigation
 */
class GTSAM_EXPORT UndifferencedPseudorangeFactorArm
    : public NoiseModelFactorN<Pose3, double, double, double>,
      private PseudorangeBase {
 private:
  typedef NoiseModelFactorN<Pose3, double, double, double> Base;
  gnss::LeverArm arm_;
  double tropoMap_ = 0.0;
  double ionoCoeff_ = 1.0;

 public:
  using Base::evaluateError;
  typedef std::shared_ptr<UndifferencedPseudorangeFactorArm> shared_ptr;
  typedef UndifferencedPseudorangeFactorArm This;

  UndifferencedPseudorangeFactorArm()
      : PseudorangeBase{0.0, Point3(0, 0, 0), 0.0} {}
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

  Vector evaluateError(const Pose3& pose, const double& receiverClockBias,
                       const double& tropoZenithWet, const double& slantIono,
                       OptionalMatrixType H_pose,
                       OptionalMatrixType HreceiverClockBias,
                       OptionalMatrixType HtropoZenithWet,
                       OptionalMatrixType HslantIono) const override;

  inline const Point3& leverArm() const { return arm_.b; }
  inline const std::optional<Pose3>& ecefTnav() const { return arm_.ecef_T_nav; }
  inline double tropoMapping() const { return tropoMap_; }
  inline double ionoCoefficient() const { return ionoCoeff_; }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
    ar& BOOST_SERIALIZATION_NVP(measurement_);
    ar& BOOST_SERIALIZATION_NVP(satPos_);
    ar& BOOST_SERIALIZATION_NVP(satClkBias_);
    ar& boost::serialization::make_nvp("bL_", arm_.b);
    ar& boost::serialization::make_nvp("ecef_T_nav_", arm_.ecef_T_nav);
    ar& BOOST_SERIALIZATION_NVP(tropoMap_);
    ar& BOOST_SERIALIZATION_NVP(ionoCoeff_);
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
 * @example Please see the `DifferentialPseudorangeExample.ipynb` notebook
 * for a demonstration of this factor on CORS datasets.
 *
 * @ingroup navigation
 *
 * REFERENCES:
 * [1] P. Misra et. al., "Global Positioning Systems: Signals, Measurements, and
 * Performance", Second Edition, 2012.
 */
class GTSAM_EXPORT DifferentialPseudorangeFactor
    : public NoiseModelFactorT<Vector1, Point3, double, double>,
      private PseudorangeBase {
 private:
  typedef NoiseModelFactorT<Vector1, Point3, double, double> Base;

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
  Vector1 evaluateError(
      const Point3& receiverPosition, const double& receiverClock_bias,
      const double& differentialCorrection, OptionalMatrixType HreceiverPos,
      OptionalMatrixType HreceiverClockBias,
      OptionalMatrixType HdifferentialCorrection) const override;

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
    ar& BOOST_SERIALIZATION_NVP(measurement_);
    ar& BOOST_SERIALIZATION_NVP(satPos_);
    ar& BOOST_SERIALIZATION_NVP(satClkBias_);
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
 * @ingroup navigation
 */
class GTSAM_EXPORT PseudorangeFactorArm : public NonlinearFactor {
 private:
  typedef NonlinearFactor Base;

  gnss::LeverArm arm_;  ///< Lever arm + optional ecef_T_nav.
  std::vector<PseudorangeMeasurement> measurements_;
  noiseModel::mEstimator::Base::shared_ptr robust_;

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

  /// Add a satellite pseudorange measurement to this epoch.
  void add(const PseudorangeMeasurement& measurement);

  /// Total residual dimension (one scalar residual per satellite).
  size_t dim() const override { return measurements_.size(); }

  /// Stored satellite measurements.
  const std::vector<PseudorangeMeasurement>& measurements() const {
    return measurements_;
  }

  /// Optional per-satellite robust M-estimator.
  const noiseModel::mEstimator::Base::shared_ptr& robust() const {
    return robust_;
  }

  /// @return a deep copy of this factor
  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        std::make_shared<This>(*this));
  }

  /// print
  void print(const std::string& s = "", const KeyFormatter& keyFormatter =
                                            DefaultKeyFormatter) const override;

  /// equals
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override;

  /// Unwhitened residual vector of size measurements().size().
  Vector evaluateError(const Pose3& pose, const double& receiverClockBias,
                       OptionalMatrixType H_pose = nullptr,
                       OptionalMatrixType HreceiverClockBias = nullptr) const;

  /// Total negative log-likelihood error summed over all satellites.
  double error(const Values& values) const override;

  /// Linearize all satellites into a single whitened JacobianFactor.
  GaussianFactor::shared_ptr linearize(const Values& values) const override;

  /// return the lever arm, a position in the body frame
  inline const Point3& leverArm() const { return arm_.b; }

  /// return the optional ecef_T_nav transform
  inline const std::optional<Pose3>& ecefTnav() const {
    return arm_.ecef_T_nav;
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION  ///
  /// Serialization function
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
    ar& boost::serialization::make_nvp("bL_", arm_.b);
    ar& boost::serialization::make_nvp("ecef_T_nav_", arm_.ecef_T_nav);
    ar& BOOST_SERIALIZATION_NVP(measurements_);
    ar& BOOST_SERIALIZATION_NVP(robust_);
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
 *   error = ||antenna_pos - satPos|| + c*(dt_u - dt_s) - pseudorange - correction
 *
 * When the optional ecef_T_nav transform is provided, the pose key is
 * interpreted as a local navigation frame pose (e.g., ENU), and the factor
 * internally converts it to ECEF via ecef_T_body = ecef_T_nav * nav_T_body.
 *
 * @ingroup navigation
 */
class GTSAM_EXPORT DifferentialPseudorangeFactorArm
    : public NoiseModelFactorT<Vector1, Pose3, double, double>,
      private PseudorangeBase {
 private:
  typedef NoiseModelFactorT<Vector1, Pose3, double, double> Base;
  gnss::LeverArm arm_;

 public:
  using Base::evaluateError;
  typedef std::shared_ptr<DifferentialPseudorangeFactorArm> shared_ptr;
  typedef DifferentialPseudorangeFactorArm This;

  DifferentialPseudorangeFactorArm()
      : PseudorangeBase{0.0, Point3(0, 0, 0), 0.0} {}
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
  Vector1 evaluateError(const Pose3& pose,
                        const double& receiverClockBias,
                        const double& differentialCorrection,
                        OptionalMatrixType H_pose,
                        OptionalMatrixType HreceiverClockBias,
                        OptionalMatrixType HdifferentialCorrection) const override;

  inline const Point3& leverArm() const { return arm_.b; }
  inline const std::optional<Pose3>& ecefTnav() const { return arm_.ecef_T_nav; }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
    ar& BOOST_SERIALIZATION_NVP(measurement_);
    ar& BOOST_SERIALIZATION_NVP(satPos_);
    ar& BOOST_SERIALIZATION_NVP(satClkBias_);
    ar& boost::serialization::make_nvp("bL_", arm_.b);
    ar& boost::serialization::make_nvp("ecef_T_nav_", arm_.ecef_T_nav);
  }
#endif
};

/// traits
template <>
struct traits<DifferentialPseudorangeFactorArm>
    : public Testable<DifferentialPseudorangeFactorArm> {};

/**
 * Rover and base observations of one satellite at their respective epochs.
 * The standard deviation describes the rover-minus-base difference in meters.
 * A zero sigma is allowed only for a reference with independent DD weights.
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

/// Shared epoch geometry for the position and lever-arm DD factors.
class GTSAM_EXPORT DoubleDifferencePseudoranges {
 public:
  /// Default constructor for serialization.
  DoubleDifferencePseudoranges() = default;

  /// Cache the fixed base-station ranges, with the reference first.
  DoubleDifferencePseudoranges(
      const Point3& basePos,
      const SingleDifferencePseudorangeMeasurement& reference,
      const std::vector<SingleDifferencePseudorangeMeasurement>& targets);

  /// Append a target and extend the current noise model.
  void add(const SingleDifferencePseudorangeMeasurement& target,
           SharedNoiseModel& model);

  /// Compute the residuals and optional antenna or pose derivatives.
  Vector evaluate(const Point3& antenna, OptionalMatrixType H,
                  const Matrix36* Hpose = nullptr) const;

  /// Construct the DD noise model from the single-difference variances.
  SharedNoiseModel makeNoiseModel(
      const noiseModel::mEstimator::Base::shared_ptr& robust) const;

  /// Compare cached geometry and observations.
  bool equals(const DoubleDifferencePseudoranges& other, double tol) const;

 private:
  struct Satellite {
    Point3 satRov;
    double baseRange;
    double pseudorange;
    double sigma;

#if GTSAM_ENABLE_BOOST_SERIALIZATION
    template <class ARCHIVE>
    void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
      ar& BOOST_SERIALIZATION_NVP(satRov);
      ar& BOOST_SERIALIZATION_NVP(baseRange);
      ar& BOOST_SERIALIZATION_NVP(pseudorange);
      ar& BOOST_SERIALIZATION_NVP(sigma);
    }
#endif
  };
  Point3 basePos_{0, 0, 0};
  std::vector<Satellite> satellites_;

  /// Compute the constant part of a satellite observation once.
  void append(const SingleDifferencePseudorangeMeasurement& measurement);

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_NVP(basePos_);
    ar& BOOST_SERIALIZATION_NVP(satellites_);
  }
#endif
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
 * move ~3 km/s. Using the same positions for both causes ~100m DD errors
 * when rover and base observation times differ (e.g. rover 5Hz, base 1Hz).
 *
 * error = [(geodist(satRefRov,pos) - geodist(satRefBase,basePos))
 *        - (geodist(satTargetRov,pos) - geodist(satTargetBase,basePos))]
 *       - [(prRovRef - prBaseRef) - (prRovTarget - prBaseTarget)]
 *
 * Use this factor (instead of connecting four PseudorangeFactors through
 * shared receiver/satellite clock-bias variables) when:
 *   - the base station position is known (not being estimated) so that the
 *     two base-side ranges are constants;
 *   - receiver and satellite clock biases can be cancelled analytically via
 *     the DD; this removes three state variables from the graph.
 * For scenarios where receiver/satellite clock biases are also being
 * estimated, prefer composing several PseudorangeFactors instead.
 *
 * @ingroup navigation
 */
class GTSAM_EXPORT DoubleDifferencePseudorangeFactor
    : public NoiseModelFactorN<Point3> {
 private:
  typedef NoiseModelFactorN<Point3> Base;

  gnss::DoubleDifferencePseudoranges dd_;

 public:
  // Expose the convenience evaluateError overloads from NoiseModelFactorN
  // (e.g. the no-Jacobian and Matrix& variants used in tests).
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

  /// Append one target before inserting this factor into the graph.
  void add(const SingleDifferencePseudorangeMeasurement& target) {
    dd_.add(target, noiseModel_);
  }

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

  Vector evaluateError(const Point3& pos,
                       OptionalMatrixType H) const override;

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
    ar& BOOST_SERIALIZATION_NVP(dd_);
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
 * @ingroup navigation
 */
class GTSAM_EXPORT DoubleDifferencePseudorangeFactorArm
    : public NoiseModelFactorN<Pose3> {
 private:
  typedef NoiseModelFactorN<Pose3> Base;

  gnss::DoubleDifferencePseudoranges dd_;
  gnss::LeverArm arm_;

 public:
  // Expose the convenience evaluateError overloads from NoiseModelFactorN
  // (e.g. the no-Jacobian and Matrix& variants used in tests).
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

  /// Append one target before inserting this factor into the graph.
  void add(const SingleDifferencePseudorangeMeasurement& target) {
    dd_.add(target, noiseModel_);
  }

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

  Vector evaluateError(const Pose3& pose,
                       OptionalMatrixType H_pose) const override;

  inline const Point3& leverArm() const { return arm_.b; }
  inline const std::optional<Pose3>& ecefTnav() const { return arm_.ecef_T_nav; }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
    ar& BOOST_SERIALIZATION_NVP(dd_);
    ar& boost::serialization::make_nvp("bL_", arm_.b);
    ar& boost::serialization::make_nvp("ecef_T_nav_", arm_.ecef_T_nav);
  }
#endif
};

template <>
struct traits<DoubleDifferencePseudorangeFactorArm>
    : public Testable<DoubleDifferencePseudorangeFactorArm> {};

}  // namespace gtsam
