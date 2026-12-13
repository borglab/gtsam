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
#include <gtsam/nonlinear/NonlinearFactor.h>

#include <optional>
#include <string>
#include <vector>

namespace gtsam {

/**
 * Single satellite Doppler observation for DopplerFactor[Arm].
 *
 * Precomputes the Sagnac-aware line-of-sight unit vector and Earth-rotation
 * (Sagnac) range-rate coefficients at construction time so repeated error and
 * Jacobian evaluations avoid redundant geometry work.
 *
 * @ingroup navigation
 */
struct GTSAM_EXPORT DopplerMeasurement {
  double measRangeRate = 0.0;  ///< Measured range rate = -lambda*D [m/s].
  Point3 los{0, 0, 0};         ///< Unit LOS, receiver -> satellite.
  Vector3 velocityGradient{0, 0, 0};  ///< ECEF derivative including Sagnac.
  double satelliteRate = 0.0;  ///< Satellite motion and clock terms [m/s].
  double sigma = 1.0;          ///< 1-D range-rate std dev [m/s], > 0.

  DopplerMeasurement() = default;

  /**
   * Construct a DopplerMeasurement from raw Doppler and satellite geometry.
   *
   * @param measuredDoppler     Measured Doppler [Hz].
   * @param wavelength          Carrier wavelength [m/cycle].
   * @param satellitePosition   Satellite ECEF position [m] (for the LOS).
   * @param satelliteVelocity   Satellite ECEF velocity [m/s].
   * @param receiverPosition    Nominal receiver ECEF position [m] (for LOS).
   * @param satelliteClockDrift Satellite clock drift [s/s].
   * @param sigma               1-D range-rate standard deviation [m/s], > 0.
   */
  DopplerMeasurement(double measuredDoppler, double wavelength,
                     const Point3& satellitePosition,
                     const Point3& satelliteVelocity,
                     const Point3& receiverPosition,
                     double satelliteClockDrift = 0.0, double sigma = 1.0);

  /// Predicted minus measured range rate, with clock rate in m/s.
  double residual(const Vector3& velocity, double clockRate) const {
    return satelliteRate + clockRate + velocityGradient.dot(velocity) -
           measRangeRate;
  }

  /// Print the measurement.
  void print(const std::string& s = "") const;

  /// Check equality up to a tolerance.
  bool equals(const DopplerMeasurement& other, double tol = 1e-9) const;

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_NVP(measRangeRate);
    ar& BOOST_SERIALIZATION_NVP(los);
    ar& BOOST_SERIALIZATION_NVP(velocityGradient);
    ar& BOOST_SERIALIZATION_NVP(satelliteRate);
    ar& BOOST_SERIALIZATION_NVP(sigma);
  }
#endif
};

template <>
struct traits<DopplerMeasurement> : public Testable<DopplerMeasurement> {};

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
 * Construct with a vector of DopplerMeasurements or incrementally via add().
 * When an optional M-estimator is provided, per-satellite IRLS weights
 * are applied independently to each satellite residual so a single outlier
 * does not downweight clean satellites in the same epoch.
 *
 * Keys: [velocity (Vector3, m/s),
 *        receiver clock bias at epoch k-1 (double, s),
 *        receiver clock bias at epoch k   (double, s)].
 *
 * @ingroup navigation
 */
class GTSAM_EXPORT DopplerFactor : public NonlinearFactor {
 private:
  typedef NonlinearFactor Base;

  double dt_ = 1.0;  ///< Epoch interval t_k - t_{k-1} [s].
  std::vector<DopplerMeasurement> measurements_;
  noiseModel::mEstimator::Base::shared_ptr robust_;

 public:
  typedef std::shared_ptr<DopplerFactor> shared_ptr;
  typedef DopplerFactor This;

  /** default constructor - only use for serialization */
  DopplerFactor() = default;
  ~DopplerFactor() override = default;

  /// Construct a batched DopplerFactor from a vector of measurements.
  DopplerFactor(
      Key velocityKey, Key clockBiasPrevKey, Key clockBiasCurrKey, double dt,
      std::vector<DopplerMeasurement> measurements = {},
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /**
   * Construct a single-satellite DopplerFactor (scalar convenience
   * constructor; prefer the batched constructor or add() for multi-satellite
   * epochs).
   */
  DopplerFactor(Key velocityKey, Key clockBiasPrevKey, Key clockBiasCurrKey,
                double measuredDoppler, double wavelength,
                const Point3& satellitePosition,
                const Point3& satelliteVelocity, const Point3& receiverPosition,
                double dt, double satelliteClockDrift = 0.0,
                const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// Add a satellite Doppler measurement to this epoch.
  void add(const DopplerMeasurement& measurement);

  /// Total residual dimension (one scalar residual per satellite).
  size_t dim() const override { return measurements_.size(); }

  /// Stored satellite measurements.
  const std::vector<DopplerMeasurement>& measurements() const {
    return measurements_;
  }

  /// Optional per-satellite robust M-estimator.
  const noiseModel::mEstimator::Base::shared_ptr& robust() const {
    return robust_;
  }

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
  Vector evaluateError(const Vector3& velocity, const double& clockBiasPrev,
                       const double& clockBiasCurr,
                       OptionalMatrixType Hvelocity = nullptr,
                       OptionalMatrixType HclockBiasPrev = nullptr,
                       OptionalMatrixType HclockBiasCurr = nullptr) const;

  /// Total negative log-likelihood error summed over all satellites.
  double error(const Values& values) const override;

  /// Linearize all satellites into a single whitened JacobianFactor.
  GaussianFactor::shared_ptr linearize(const Values& values) const override;

  /// Measured range rate (= -lambda * Doppler) [m/s] of the first measurement.
  double measuredRangeRate() const;
  /// Unit line-of-sight vector (receiver -> satellite) of the first measurement.
  const Point3& lineOfSight() const;
  /// Epoch interval t_k - t_{k-1} [s].
  inline double dt() const { return dt_; }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
    ar& BOOST_SERIALIZATION_NVP(dt_);
    ar& BOOST_SERIALIZATION_NVP(measurements_);
    ar& BOOST_SERIALIZATION_NVP(robust_);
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
class GTSAM_EXPORT DopplerFactorArm : public NonlinearFactor {
 private:
  typedef NonlinearFactor Base;

  double dt_ = 1.0;           ///< Epoch interval t_k - t_{k-1} [s].
  gnss::LeverArm arm_;        ///< Lever arm (body frame) + optional ecef_T_nav.
  Point3 leverVel_{0, 0, 0};  ///< omega x leverArm (body frame) [m/s].
  std::vector<DopplerMeasurement> measurements_;
  noiseModel::mEstimator::Base::shared_ptr robust_;

 public:
  typedef std::shared_ptr<DopplerFactorArm> shared_ptr;
  typedef DopplerFactorArm This;

  /** default constructor - only use for serialization */
  DopplerFactorArm() = default;
  ~DopplerFactorArm() override = default;

  /// Construct a batched DopplerFactorArm from measurements (ECEF pose key).
  DopplerFactorArm(
      Key poseKey, Key velocityKey, Key clockBiasPrevKey, Key clockBiasCurrKey,
      const Point3& leverArm, const Point3& angularVelocity, double dt,
      std::vector<DopplerMeasurement> measurements = {},
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /// Construct a batched DopplerFactorArm from measurements (nav pose key).
  DopplerFactorArm(
      Key poseKey, Key velocityKey, Key clockBiasPrevKey, Key clockBiasCurrKey,
      const Point3& leverArm, const Pose3& ecef_T_nav,
      const Point3& angularVelocity, double dt,
      std::vector<DopplerMeasurement> measurements = {},
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /**
   * Construct a single-satellite DopplerFactorArm with an ECEF pose key
   * (scalar convenience constructor).
   */
  DopplerFactorArm(Key poseKey, Key velocityKey, Key clockBiasPrevKey,
                   Key clockBiasCurrKey, double measuredDoppler,
                   double wavelength, const Point3& satellitePosition,
                   const Point3& satelliteVelocity,
                   const Point3& receiverPosition, const Point3& leverArm,
                   const Point3& angularVelocity, double dt,
                   double satelliteClockDrift = 0.0,
                   const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /**
   * Construct a single-satellite DopplerFactorArm with a local nav-frame pose
   * key + ecef_T_nav (scalar convenience constructor).
   */
  DopplerFactorArm(Key poseKey, Key velocityKey, Key clockBiasPrevKey,
                   Key clockBiasCurrKey, double measuredDoppler,
                   double wavelength, const Point3& satellitePosition,
                   const Point3& satelliteVelocity,
                   const Point3& receiverPosition, const Point3& leverArm,
                   const Pose3& ecef_T_nav, const Point3& angularVelocity,
                   double dt, double satelliteClockDrift = 0.0,
                   const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// Add a satellite Doppler measurement to this epoch.
  void add(const DopplerMeasurement& measurement);

  /// Total residual dimension (one scalar residual per satellite).
  size_t dim() const override { return measurements_.size(); }

  /// Stored satellite measurements.
  const std::vector<DopplerMeasurement>& measurements() const {
    return measurements_;
  }

  /// Optional per-satellite robust M-estimator.
  const noiseModel::mEstimator::Base::shared_ptr& robust() const {
    return robust_;
  }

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
  Vector evaluateError(const Pose3& pose, const Vector3& velocity,
                       const double& clockBiasPrev, const double& clockBiasCurr,
                       OptionalMatrixType Hpose = nullptr,
                       OptionalMatrixType Hvelocity = nullptr,
                       OptionalMatrixType HclockBiasPrev = nullptr,
                       OptionalMatrixType HclockBiasCurr = nullptr) const;

  /// Total negative log-likelihood error summed over all satellites.
  double error(const Values& values) const override;

  /// Linearize all satellites into a single whitened JacobianFactor.
  GaussianFactor::shared_ptr linearize(const Values& values) const override;

  /// Measured range rate (= -lambda * Doppler) [m/s] of the first measurement.
  double measuredRangeRate() const;
  /// Unit line-of-sight vector (receiver -> satellite) of the first measurement.
  const Point3& lineOfSight() const;
  /// Epoch interval t_k - t_{k-1} [s].
  inline double dt() const { return dt_; }
  /// Lever arm in the body frame [m].
  inline const Point3& leverArm() const { return arm_.b; }
  /// Optional ECEF-from-nav transform.
  inline const std::optional<Pose3>& ecefTnav() const {
    return arm_.ecef_T_nav;
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
    ar& BOOST_SERIALIZATION_NVP(dt_);
    ar& boost::serialization::make_nvp("bL_", arm_.b);
    ar& boost::serialization::make_nvp("ecef_T_nav_", arm_.ecef_T_nav);
    ar& BOOST_SERIALIZATION_NVP(leverVel_);
    ar& BOOST_SERIALIZATION_NVP(measurements_);
    ar& BOOST_SERIALIZATION_NVP(robust_);
  }
#endif
};

/// traits
template <>
struct traits<DopplerFactorArm> : public Testable<DopplerFactorArm> {};

/**
 * Single-difference satellite Doppler observation for
 * SingleDifferenceDopplerFactor[Arm].
 *
 * Precomputes the Sagnac-aware line-of-sight difference and Earth-rotation
 * (Sagnac) range-rate coefficients for a target/reference satellite pair at
 * construction time so repeated error and Jacobian evaluations avoid redundant
 * geometry work.
 *
 * @ingroup navigation
 */
struct GTSAM_EXPORT SingleDifferenceDopplerMeasurement {
  double offset = 0.0;  ///< v_r-independent range-rate term [m/s].
  Vector3 velocityGradient{0, 0, 0};  ///< Coefficient of receiver velocity.
  double sigma = 1.0;                 ///< 1-D range-rate std dev [m/s], > 0.

  SingleDifferenceDopplerMeasurement() = default;

  /**
   * Difference two observations from the same epoch (target minus reference).
   * Reuse the reference across targets. Assuming independent observations,
   * the pair's standard deviation is hypot(target.sigma, reference.sigma).
   */
  SingleDifferenceDopplerMeasurement(const DopplerMeasurement& target,
                                     const DopplerMeasurement& reference);

  /**
   * Construct a SingleDifferenceDopplerMeasurement for a target/reference pair.
   *
   * @param measuredDopplerTarget   Measured Doppler for target satellite [Hz].
   * @param measuredDopplerRef      Measured Doppler for reference sat [Hz].
   * @param wavelengthTarget        Target carrier wavelength [m/cycle].
   * @param wavelengthRef           Reference carrier wavelength [m/cycle].
   * @param satellitePosTarget      Target satellite ECEF position [m].
   * @param satelliteVelTarget      Target satellite ECEF velocity [m/s].
   * @param satellitePosRef         Reference satellite ECEF position [m].
   * @param satelliteVelRef         Reference satellite ECEF velocity [m/s].
   * @param receiverPosition        Nominal receiver ECEF position [m].
   * @param satelliteClkDriftTarget Target satellite clock drift [s/s].
   * @param satelliteClkDriftRef    Reference satellite clock drift [s/s].
   * @param sigma                   1-D range-rate std dev [m/s], > 0.
   */
  SingleDifferenceDopplerMeasurement(
      double measuredDopplerTarget, double measuredDopplerRef,
      double wavelengthTarget, double wavelengthRef,
      const Point3& satellitePosTarget, const Point3& satelliteVelTarget,
      const Point3& satellitePosRef, const Point3& satelliteVelRef,
      const Point3& receiverPosition, double satelliteClkDriftTarget = 0.0,
      double satelliteClkDriftRef = 0.0, double sigma = 1.0);

  /// Predicted minus measured single-difference range rate [m/s].
  double residual(const Vector3& velocity) const {
    return offset + velocityGradient.dot(velocity);
  }

  /// Print the measurement.
  void print(const std::string& s = "") const;

  /// Check equality up to a tolerance.
  bool equals(const SingleDifferenceDopplerMeasurement& other,
              double tol = 1e-9) const;

 private:
  /// Form the difference with a specified pair standard deviation.
  SingleDifferenceDopplerMeasurement(const DopplerMeasurement& target,
                                     const DopplerMeasurement& reference,
                                     double sigma);

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_NVP(offset);
    ar& BOOST_SERIALIZATION_NVP(velocityGradient);
    ar& BOOST_SERIALIZATION_NVP(sigma);
  }
#endif
};

template <>
struct traits<SingleDifferenceDopplerMeasurement>
    : public Testable<SingleDifferenceDopplerMeasurement> {};

/**
 * Single-difference GNSS Doppler (range-rate) factor batching all satellite
 * pairs observed at one epoch.
 *
 * Each measurement forms the difference between two satellite range-rate
 * observations (target - reference), which cancels the receiver clock drift
 * and leaves the receiver ECEF velocity:
 *
 *   error_i = offset_i + velocityGradient_i . v_r
 *
 * Construct with a vector of SingleDifferenceDopplerMeasurements or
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
class GTSAM_EXPORT SingleDifferenceDopplerFactor : public NonlinearFactor {
 private:
  typedef NonlinearFactor Base;

  std::vector<SingleDifferenceDopplerMeasurement> measurements_;
  noiseModel::mEstimator::Base::shared_ptr robust_;

 public:
  typedef std::shared_ptr<SingleDifferenceDopplerFactor> shared_ptr;
  typedef SingleDifferenceDopplerFactor This;

  /// Default constructor - only use for serialization.
  SingleDifferenceDopplerFactor() = default;
  ~SingleDifferenceDopplerFactor() override = default;

  /// Construct a batched SingleDifferenceDopplerFactor from measurements.
  SingleDifferenceDopplerFactor(
      Key velocityKey,
      std::vector<SingleDifferenceDopplerMeasurement> measurements = {},
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /**
   * Construct a single-pair SingleDifferenceDopplerFactor (scalar convenience
   * constructor; prefer the batched constructor or add() for multi-pair
   * epochs).
   */
  SingleDifferenceDopplerFactor(
      Key velocityKey, double measuredDopplerTarget, double measuredDopplerRef,
      double wavelengthTarget, double wavelengthRef,
      const Point3& satellitePosTarget, const Point3& satelliteVelTarget,
      const Point3& satellitePosRef, const Point3& satelliteVelRef,
      const Point3& receiverPosition, double satelliteClkDriftTarget = 0.0,
      double satelliteClkDriftRef = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// Add a single-difference Doppler measurement to this epoch.
  void add(const SingleDifferenceDopplerMeasurement& measurement);

  /// Total residual dimension (one scalar residual per measurement).
  size_t dim() const override { return measurements_.size(); }

  /// Stored single-difference measurements.
  const std::vector<SingleDifferenceDopplerMeasurement>& measurements() const {
    return measurements_;
  }

  /// Optional per-measurement robust M-estimator.
  const noiseModel::mEstimator::Base::shared_ptr& robust() const {
    return robust_;
  }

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
  Vector evaluateError(const Vector3& velocity,
                       OptionalMatrixType Hvelocity = nullptr) const;

  /// Total negative log-likelihood error summed over all measurements.
  double error(const Values& values) const override;

  /// Linearize all measurements into a single whitened JacobianFactor.
  GaussianFactor::shared_ptr linearize(const Values& values) const override;

  /// v_r-independent range-rate term [m/s] of the first measurement.
  double offset() const;
  /// Coefficient of the receiver velocity of the first measurement.
  const Point3& velocityCoefficient() const;

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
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
class GTSAM_EXPORT SingleDifferenceDopplerFactorArm : public NonlinearFactor {
 private:
  typedef NonlinearFactor Base;

  gnss::LeverArm arm_;        ///< Antenna lever arm and optional nav frame.
  Point3 leverVel_{0, 0, 0};  ///< omega x leverArm (body frame) [m/s].
  std::vector<SingleDifferenceDopplerMeasurement> measurements_;
  noiseModel::mEstimator::Base::shared_ptr robust_;

 public:
  typedef std::shared_ptr<SingleDifferenceDopplerFactorArm> shared_ptr;
  typedef SingleDifferenceDopplerFactorArm This;

  /// Default constructor - only use for serialization.
  SingleDifferenceDopplerFactorArm() = default;
  ~SingleDifferenceDopplerFactorArm() override = default;

  /// Construct a batched SingleDifferenceDopplerFactorArm (ECEF pose key).
  SingleDifferenceDopplerFactorArm(
      Key poseKey, Key velocityKey, const Point3& leverArm,
      const Point3& angularVelocity,
      std::vector<SingleDifferenceDopplerMeasurement> measurements = {},
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /// Construct a batched SingleDifferenceDopplerFactorArm (nav pose key).
  SingleDifferenceDopplerFactorArm(
      Key poseKey, Key velocityKey, const Point3& leverArm,
      const Pose3& ecef_T_nav, const Point3& angularVelocity,
      std::vector<SingleDifferenceDopplerMeasurement> measurements = {},
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /// Construct a single-pair SingleDifferenceDopplerFactorArm with an ECEF
  /// body pose key (scalar convenience constructor).
  SingleDifferenceDopplerFactorArm(
      Key poseKey, Key velocityKey, double measuredDopplerTarget,
      double measuredDopplerRef, double wavelengthTarget, double wavelengthRef,
      const Point3& satellitePosTarget, const Point3& satelliteVelTarget,
      const Point3& satellitePosRef, const Point3& satelliteVelRef,
      const Point3& receiverPosition, const Point3& leverArm,
      const Point3& angularVelocity, double satelliteClkDriftTarget = 0.0,
      double satelliteClkDriftRef = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// Construct a single-pair SingleDifferenceDopplerFactorArm with a local
  /// nav-frame pose key and ecef_T_nav (scalar convenience constructor).
  SingleDifferenceDopplerFactorArm(
      Key poseKey, Key velocityKey, double measuredDopplerTarget,
      double measuredDopplerRef, double wavelengthTarget, double wavelengthRef,
      const Point3& satellitePosTarget, const Point3& satelliteVelTarget,
      const Point3& satellitePosRef, const Point3& satelliteVelRef,
      const Point3& receiverPosition, const Point3& leverArm,
      const Pose3& ecef_T_nav, const Point3& angularVelocity,
      double satelliteClkDriftTarget = 0.0, double satelliteClkDriftRef = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// Add a single-difference Doppler measurement to this epoch.
  void add(const SingleDifferenceDopplerMeasurement& measurement);

  /// Total residual dimension (one scalar residual per measurement).
  size_t dim() const override { return measurements_.size(); }

  /// Stored single-difference measurements.
  const std::vector<SingleDifferenceDopplerMeasurement>& measurements() const {
    return measurements_;
  }

  /// Optional per-measurement robust M-estimator.
  const noiseModel::mEstimator::Base::shared_ptr& robust() const {
    return robust_;
  }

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
  Vector evaluateError(const Pose3& pose, const Vector3& velocity,
                       OptionalMatrixType Hpose = nullptr,
                       OptionalMatrixType Hvelocity = nullptr) const;

  /// Total negative log-likelihood error summed over all measurements.
  double error(const Values& values) const override;

  /// Linearize all measurements into a single whitened JacobianFactor.
  GaussianFactor::shared_ptr linearize(const Values& values) const override;

  /// v-independent range-rate term [m/s] of the first measurement.
  double offset() const;
  /// Coefficient of the antenna velocity of the first measurement.
  const Point3& velocityCoefficient() const;
  /// Antenna lever arm in the body frame [m].
  inline const Point3& leverArm() const { return arm_.b; }
  /// Optional ECEF-from-nav transform.
  inline const std::optional<Pose3>& ecefTnav() const {
    return arm_.ecef_T_nav;
  }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
    ar& BOOST_SERIALIZATION_NVP(arm_);
    ar& BOOST_SERIALIZATION_NVP(leverVel_);
    ar& BOOST_SERIALIZATION_NVP(measurements_);
    ar& BOOST_SERIALIZATION_NVP(robust_);
  }
#endif
};

/// traits
template <>
struct traits<SingleDifferenceDopplerFactorArm>
    : public Testable<SingleDifferenceDopplerFactorArm> {};

}  // namespace gtsam
