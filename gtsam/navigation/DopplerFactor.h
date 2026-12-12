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
  Point3 satVel{0, 0, 0};      ///< Satellite ECEF velocity [m/s].
  Point3 los{0, 0, 0};         ///< Unit LOS, receiver -> satellite.
  double satClkDrift = 0.0;    ///< Satellite clock drift [s/s].
  Point3 velSagnac{0, 0, 0};   ///< Sagnac rate coeff, d(rate)/d(v_ant).
  double sagnacOffset = 0.0;   ///< v_ant-independent Sagnac offset [m/s].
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
    ar& BOOST_SERIALIZATION_NVP(satVel);
    ar& BOOST_SERIALIZATION_NVP(los);
    ar& BOOST_SERIALIZATION_NVP(satClkDrift);
    ar& BOOST_SERIALIZATION_NVP(velSagnac);
    ar& BOOST_SERIALIZATION_NVP(sagnacOffset);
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
 * When an optional M-estimator is provided, per-satellite scalar IRLS weights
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

  /// Construct an empty batched DopplerFactor; populate with add().
  DopplerFactor(
      Key velocityKey, Key clockBiasPrevKey, Key clockBiasCurrKey, double dt,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /// Construct a batched DopplerFactor from a vector of measurements.
  DopplerFactor(
      Key velocityKey, Key clockBiasPrevKey, Key clockBiasCurrKey, double dt,
      const std::vector<DopplerMeasurement>& measurements,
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

  /// Add a satellite Doppler measurement directly from raw observation fields.
  void add(double measuredDoppler, double wavelength,
           const Point3& satellitePosition, const Point3& satelliteVelocity,
           const Point3& receiverPosition, double satelliteClockDrift = 0.0,
           double sigma = 1.0);

  /// Number of satellite measurements in this epoch.
  size_t size() const { return measurements_.size(); }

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
                       OptionalMatrixType Hvelocity,
                       OptionalMatrixType HclockBiasPrev = nullptr,
                       OptionalMatrixType HclockBiasCurr = nullptr) const;

  /// Unwhitened residual vector without Jacobians.
  Vector evaluateError(const Vector3& velocity, const double& clockBiasPrev,
                       const double& clockBiasCurr) const {
    return evaluateError(velocity, clockBiasPrev, clockBiasCurr, nullptr,
                         nullptr, nullptr);
  }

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

  /// Construct an empty batched DopplerFactorArm (ECEF pose key).
  DopplerFactorArm(
      Key poseKey, Key velocityKey, Key clockBiasPrevKey, Key clockBiasCurrKey,
      const Point3& leverArm, const Point3& angularVelocity, double dt,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /// Construct an empty batched DopplerFactorArm (local nav pose key).
  DopplerFactorArm(
      Key poseKey, Key velocityKey, Key clockBiasPrevKey, Key clockBiasCurrKey,
      const Point3& leverArm, const Pose3& ecef_T_nav,
      const Point3& angularVelocity, double dt,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /// Construct a batched DopplerFactorArm from measurements (ECEF pose key).
  DopplerFactorArm(
      Key poseKey, Key velocityKey, Key clockBiasPrevKey, Key clockBiasCurrKey,
      const Point3& leverArm, const Point3& angularVelocity, double dt,
      const std::vector<DopplerMeasurement>& measurements,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /// Construct a batched DopplerFactorArm from measurements (nav pose key).
  DopplerFactorArm(
      Key poseKey, Key velocityKey, Key clockBiasPrevKey, Key clockBiasCurrKey,
      const Point3& leverArm, const Pose3& ecef_T_nav,
      const Point3& angularVelocity, double dt,
      const std::vector<DopplerMeasurement>& measurements,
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

  /// Add a satellite Doppler measurement directly from raw observation fields.
  void add(double measuredDoppler, double wavelength,
           const Point3& satellitePosition, const Point3& satelliteVelocity,
           const Point3& receiverPosition, double satelliteClockDrift = 0.0,
           double sigma = 1.0);

  /// Number of satellite measurements in this epoch.
  size_t size() const { return measurements_.size(); }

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
                       OptionalMatrixType Hpose,
                       OptionalMatrixType Hvelocity = nullptr,
                       OptionalMatrixType HclockBiasPrev = nullptr,
                       OptionalMatrixType HclockBiasCurr = nullptr) const;

  /// Unwhitened residual vector without Jacobians.
  Vector evaluateError(const Pose3& pose, const Vector3& velocity,
                       const double& clockBiasPrev,
                       const double& clockBiasCurr) const {
    return evaluateError(pose, velocity, clockBiasPrev, clockBiasCurr, nullptr,
                         nullptr, nullptr, nullptr);
  }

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

}  // namespace gtsam
