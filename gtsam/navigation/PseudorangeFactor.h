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
 *  @brief  Code observations for standalone, PPP and differential positioning.
 *  @date   January 18, 2026
 **/
#pragma once

#include <gtsam/base/std_optional_serialization.h>
#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/linear/LossFunctions.h>
#include <gtsam/navigation/GnssCommon.h>
#include <gtsam/navigation/GnssMeasurementFactor.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#include <optional>
#include <string>
#include <vector>

namespace gtsam {

/**
 * Storage for the measured code range, satellite position and clock bias
 * used by DifferentialPseudorangeFactor and DifferentialPseudorangeFactorArm.
 */
using PseudorangeBase = GnssMeasurementBase;

/**
 * One satellite's code observation and uncertainty at a receiver epoch.
 *
 * Supply the pseudorange and satellite ECEF position in meters, the
 * satellite clock bias in seconds and a positive standard deviation in
 * meters. PseudorangeFactor and PseudorangeFactorArm use one such record
 * per residual. All records in a factor share the receiver state and clock.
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
 * Estimate ECEF antenna position and receiver clock bias from code at one epoch.
 *
 * The two keys hold a Point3 in meters and a clock bias in seconds. For each
 * PseudorangeMeasurement the unwhitened residual in meters is
 * @f[
 *   e_s = \rho_s(p) + c(dt_r - dt_s) - P_s,
 * @f]
 * where @f$\rho_s@f$ includes the Sagnac correction and @f$P_s@f$ is the
 * measured pseudorange. Supply a vector of observations or call add() for
 * each satellite. Each row uses its own standard deviation and optional
 * robust weight, so an outlier affects only its own row.
 *
 * Use UndifferencedPseudorangeFactor to estimate atmospheric delays or
 * PseudorangeFactorArm when a body pose determines the antenna position.
 *
 * @see P. Misra et al., Global Positioning Systems: Signals, Measurements,
 * and Performance, second edition, 2012, equation 5.6.
 *
 * @ingroup navigation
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
 * One code observation for precise point positioning (PPP).
 *
 * The keys are ECEF antenna position @f$p@f$ (Point3, meters), receiver
 * clock bias @f$dt_r@f$ (seconds), zenith wet delay @f$Z@f$ (meters) and
 * slant ionospheric delay @f$I@f$ (meters), in that order. For corrected
 * pseudorange @f$P@f$, the residual in meters is
 * @f[
 *   e_P = \rho(p) + c(dt_r-dt_s) + m_w Z + \mu I - P.
 * @f]
 * The geometric range includes the Sagnac correction. Evaluate the wet
 * mapping @f$m_w@f$ at the predicted elevation. Use @f$\mu=(f_1/f)^2@f$
 * for signal frequency @f$f@f$ and reference frequency @f$f_1@f$. Both
 * coefficients stay fixed during linearization.
 *
 * Share position, clock and wet delay across satellites at one epoch. For
 * the same satellite, UndifferencedCarrierPhaseFactor can also share the
 * ionospheric delay key. Its ionospheric term has the opposite sign.
 * Use UndifferencedPseudorangeFactorArm with a body pose.
 *
 * @see gnss::detail::MeasurementFactor for the receiver and observable models.
 * @ingroup navigation
 */
class GTSAM_EXPORT UndifferencedPseudorangeFactor
    : public gnss::detail::PppCodeFactor<gnss::detail::PointReceiver> {
 private:
  using PppBase = gnss::detail::PppCodeFactor<gnss::detail::PointReceiver>;

 public:
  using PppBase::evaluateError;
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
    return measurement_.corrections.tropoMapping;
  }
  /// Frequency coefficient before the observable determines the sign.
  inline double ionoCoefficient() const {
    return measurement_.corrections.ionoCoefficient;
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
    gnss::detail::serializePpp(ar, measurement_);
  }
#endif
};

/// traits
template <>
struct traits<UndifferencedPseudorangeFactor>
    : public Testable<UndifferencedPseudorangeFactor> {};

/**
 * One PPP code observation of an antenna mounted on a moving body.
 *
 * The keys are body pose (Pose3), receiver clock bias (seconds), zenith
 * wet delay (meters) and slant ionospheric delay (meters). The known
 * `leverArm` locates the antenna in the body frame. For an ECEF pose
 * @f$(R,t)@f$, the antenna position is @f$t+R b@f$. For a local pose,
 * `ecef_T_nav` then maps this point into ECEF.
 *
 * The factor evaluates the UndifferencedPseudorangeFactor equation at that
 * point. The pose Jacobian includes the effect of rotating the offset.
 * UndifferencedCarrierPhaseFactorArm can use the same four keys and adds
 * one ambiguity key.
 *
 * @see gnss::detail::MeasurementFactor for the receiver and observable models.
 * @ingroup navigation
 */
class GTSAM_EXPORT UndifferencedPseudorangeFactorArm
    : public gnss::detail::PppCodeFactor<gnss::detail::PoseReceiver> {
 private:
  using PppBase = gnss::detail::PppCodeFactor<gnss::detail::PoseReceiver>;

 public:
  using PppBase::evaluateError;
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
  inline double tropoMapping() const {
    return measurement_.corrections.tropoMapping;
  }
  /// Frequency coefficient before the observable determines the sign.
  inline double ionoCoefficient() const {
    return measurement_.corrections.ionoCoefficient;
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
    gnss::detail::serializePpp(ar, measurement_, &receiver_.arm);
  }
#endif
};

/// traits
template <>
struct traits<UndifferencedPseudorangeFactorArm>
    : public Testable<UndifferencedPseudorangeFactorArm> {};

/**
 * One code observation with an estimated satellite-specific correction.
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
 * See `DifferentialPseudorangeExample.ipynb` for a base and rover graph.
 *
 * @see P. Misra et al., Global Positioning Systems: Signals, Measurements,
 * and Performance, second edition, 2012, section 5.8.2.
 *
 * @ingroup navigation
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
 * Constrain a body pose and receiver clock bias with one epoch of code data.
 *
 * The keys are Pose3 and clock bias in seconds. The known body-frame
 * `leverArm` locates the antenna in meters. With a local body pose,
 * `ecef_T_nav` maps the resulting antenna position into ECEF. Omit the
 * transform when the pose is already in ECEF.
 *
 * All satellites share one antenna position and one 3-by-6 position
 * Jacobian per evaluation. The residuals, standard deviations and robust
 * weights follow PseudorangeFactor, with one row per satellite.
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
 * One differential code observation with a body pose as the first key.
 *
 * The remaining keys hold receiver clock bias in seconds and a satellite
 * correction in meters. The correction can be shared with a base receiver's
 * DifferentialPseudorangeFactor. A positive correction decreases the
 * residual by the same number of meters.
 *
 * The known body-frame `leverArm` and optional local-to-ECEF transform
 * `ecef_T_nav` determine the antenna position as in PseudorangeFactorArm.
 * Only the pose derivative depends on this mapping.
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

/**
 * Shared geometry and noise model for a batch of code double differences.
 *
 * The first single difference is the reference. Each subsequent observation
 * adds one target and one residual row. The base position is fixed, so each
 * base range can be cached. At evaluation time all targets reuse the same
 * rover-to-reference range and derivative.
 *
 * evaluate() returns derivatives with respect to the ECEF antenna position
 * or, given the antenna position Jacobian, the body pose. makeNoiseModel()
 * accounts for the reference observation shared by all rows.
 *
 * @ingroup navigation
 */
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
  /**
   * Data needed to evaluate one satellite at a candidate rover position.
   * The satellite position at base observation time enters only through
   * the cached base range. The rover position still varies with the state.
   */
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
 * Estimate a rover antenna position from code and a known base position.
 *
 * The only key is the rover's ECEF Point3 in meters. For each satellite
 * @f$s@f$, let @f$\Delta@f$ denote rover minus base. With one reference
 * @f$r@f$ and targets @f$i@f$, the residuals in meters are
 * @f[
 *   e_i = (\Delta\rho_r-\Delta\rho_i) - (\Delta P_r-\Delta P_i).
 * @f]
 * The geometric ranges include the Sagnac correction. Use satellite
 * positions at the respective receiver observation times. Group observations
 * by epoch, constellation and frequency so the clock terms cancel.
 *
 * Each target shares the reference observation. For independent single
 * differences, the covariance has the reference variance in every entry
 * plus each target variance on its diagonal. Prefer block robust weighting
 * when whitening mixes targets. For independent double-difference weights,
 * set the reference sigma to zero and supply each row's sigma on its target.
 *
 * Use DifferentialPseudorangeFactor to estimate a correction explicitly.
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
 * Constrain a rover body pose using code from the rover and a fixed base.
 *
 * The only key is the rover Pose3. The body-frame `leverArm` locates its
 * antenna. Supply `ecef_T_nav` for a local pose. The base and satellite
 * positions always use ECEF coordinates in meters.
 *
 * DoubleDifferencePseudorangeFactor defines the reference-minus-target
 * residual and covariance. All target rows use the same antenna position
 * Jacobian to differentiate with respect to the rover pose.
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
