/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   CarrierPhaseFactor.h
 *  @brief  Carrier phase observations and their ambiguity conventions.
 *  @date   March 23, 2026
 **/
#pragma once

#include <gtsam/geometry/Point3.h>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/navigation/GnssCommon.h>
#include <gtsam/navigation/GnssMeasurementFactor.h>
#include <gtsam/nonlinear/NoiseModelFactorN.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#include <optional>
#include <string>

namespace gtsam {

/**
 * Storage for CarrierPhaseFactor and CarrierPhaseFactorArm. The phase
 * observation is in meters, the satellite position is in ECEF meters and
 * the satellite clock bias is in seconds.
 */
using CarrierPhaseBase = GnssMeasurementBase;

/**
 * One carrier-phase observation with an ambiguity expressed in meters.
 *
 * The keys are antenna position @f$p@f$ (ECEF Point3, meters), receiver
 * clock bias @f$dt_r@f$ (seconds) and ambiguity @f$A@f$ (meters).
 * Given a phase observation @f$L@f$ converted to meters, the residual is
 * @f[
 *   e_L = \rho(p) + c(dt_r-dt_s) + A - L.
 * @f]
 * The geometric range includes the Sagnac correction. The ambiguity
 * derivative is one. A receiver tracking the same signal continuously
 * can reuse the ambiguity key across epochs until a cycle slip.
 *
 * Use UndifferencedCarrierPhaseFactor for a model with atmospheric delays
 * and an ambiguity in cycles. CarrierPhaseFactorArm uses a body pose.
 *
 * @ingroup navigation
 */
class GTSAM_EXPORT CarrierPhaseFactor
    : public NoiseModelFactorT<Vector1, Point3, double, double>,
      private CarrierPhaseBase {
 private:
  typedef NoiseModelFactorT<Vector1, Point3, double, double> Base;

 public:
  using Base::evaluateError;

  typedef std::shared_ptr<CarrierPhaseFactor> shared_ptr;
  typedef CarrierPhaseFactor This;

  /** default constructor - only use for serialization */
  CarrierPhaseFactor()
      : CarrierPhaseBase{0.0, Point3(0, 0, 0), 0.0} {}

  virtual ~CarrierPhaseFactor() = default;

  /**
   * Construct a CarrierPhaseFactor.
   *
   * @param receiverPositionKey Receiver gtsam::Point3 ECEF position node.
   * @param receiverClockBiasKey Receiver clock bias node (seconds).
   * @param ambiguityKey Ambiguity node (meters, = lambda * N).
   * @param measuredCarrierPhaseMeters Carrier phase measurement in meters.
   * @param satellitePosition Satellite ECEF position in meters.
   * @param satelliteClockBias Satellite clock bias in seconds.
   * @param model 1-D noise model.
   */
  CarrierPhaseFactor(
      Key receiverPositionKey, Key receiverClockBiasKey, Key ambiguityKey,
      double measuredCarrierPhaseMeters, const Point3& satellitePosition,
      double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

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

  /// vector of errors
  Vector1 evaluateError(const Point3& receiverPosition,
                        const double& receiverClockBias,
                        const double& ambiguity,
                        OptionalMatrixType HreceiverPos,
                        OptionalMatrixType HreceiverClockBias,
                        OptionalMatrixType Hambiguity) const override;

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION  ///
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
struct traits<CarrierPhaseFactor> : public Testable<CarrierPhaseFactor> {};

/**
 * One carrier-phase observation for precise point positioning (PPP).
 *
 * The keys are ECEF antenna position @f$p@f$ (Point3, meters), receiver
 * clock bias @f$dt_r@f$ (seconds), zenith wet delay @f$Z@f$ (meters),
 * slant ionospheric delay @f$I@f$ (meters) and ambiguity @f$N@f$ (cycles).
 * For corrected phase @f$L@f$ in meters, the residual is
 * @f[
 *   e_L = \rho(p) + c(dt_r-dt_s) + m_w Z - \mu I + \lambda N - L.
 * @f]
 * The geometric range includes the Sagnac correction. The wet mapping
 * @f$m_w@f$, frequency coefficient @f$\mu@f$ and wavelength @f$\lambda@f$
 * in meters per cycle are fixed for this observation.
 *
 * For paired code and phase observations, share the first four keys with
 * UndifferencedPseudorangeFactor. Supply the same positive ionospheric
 * coefficient for the same frequency. Phase advances where code is delayed,
 * so the factor applies the minus sign. The graph estimates a continuous
 * ambiguity. Integer resolution is a separate step.
 *
 * @see gnss::detail::MeasurementFactor for the receiver and observable models.
 * @ingroup navigation
 */
class GTSAM_EXPORT UndifferencedCarrierPhaseFactor
    : public gnss::detail::PppPhaseFactor<gnss::detail::PointReceiver> {
 private:
  using PppBase = gnss::detail::PppPhaseFactor<gnss::detail::PointReceiver>;

 public:
  using PppBase::evaluateError;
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
    return measurement_.corrections.tropoMapping;
  }
  /// Frequency coefficient before the observable determines the sign.
  inline double ionoCoefficient() const {
    return measurement_.corrections.ionoCoefficient;
  }
  /// Wavelength in meters per cycle of phase ambiguity.
  inline double wavelength() const {
    return measurement_.corrections.wavelength;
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
struct traits<UndifferencedCarrierPhaseFactor>
    : public Testable<UndifferencedCarrierPhaseFactor> {};

/**
 * One PPP phase observation from an antenna mounted on a body with a Pose3 key.
 *
 * The remaining keys hold clock bias in seconds, zenith wet and slant
 * ionospheric delays in meters, and ambiguity in cycles. The observation
 * is in meters. A one-cycle increase in ambiguity increases the residual
 * by one wavelength.
 *
 * The known `leverArm` locates the antenna in body coordinates. For a
 * local body pose, `ecef_T_nav` places the navigation frame in ECEF.
 * UndifferencedCarrierPhaseFactor defines the residual at the resulting
 * antenna position. The pose derivative uses the same antenna Jacobian
 * as UndifferencedPseudorangeFactorArm.
 *
 * @see gnss::detail::MeasurementFactor for the receiver and observable models.
 * @ingroup navigation
 */
class GTSAM_EXPORT UndifferencedCarrierPhaseFactorArm
    : public gnss::detail::PppPhaseFactor<gnss::detail::PoseReceiver> {
 private:
  using PppBase = gnss::detail::PppPhaseFactor<gnss::detail::PoseReceiver>;

 public:
  using PppBase::evaluateError;
  typedef std::shared_ptr<UndifferencedCarrierPhaseFactorArm> shared_ptr;
  typedef UndifferencedCarrierPhaseFactorArm This;

  UndifferencedCarrierPhaseFactorArm() = default;
  virtual ~UndifferencedCarrierPhaseFactorArm() = default;

  /// Construct with an ECEF pose key.
  UndifferencedCarrierPhaseFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key tropoZenithWetKey,
      Key slantIonoKey, Key ambiguityKey, double measuredCarrierPhaseMeters,
      const Point3& satellitePosition, const Point3& leverArm,
      double tropoWetMapping, double ionoCoefficient, double lambda_,
      double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /// Construct with a local nav-frame pose key + ecef_T_nav.
  UndifferencedCarrierPhaseFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key tropoZenithWetKey,
      Key slantIonoKey, Key ambiguityKey, double measuredCarrierPhaseMeters,
      const Point3& satellitePosition, const Point3& leverArm,
      const Pose3& ecef_T_nav, double tropoWetMapping, double ionoCoefficient,
      double lambda_, double satelliteClockBias = 0.0,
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
  /// Wavelength in meters per cycle of phase ambiguity.
  inline double wavelength() const {
    return measurement_.corrections.wavelength;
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
struct traits<UndifferencedCarrierPhaseFactorArm>
    : public Testable<UndifferencedCarrierPhaseFactorArm> {};

/**
 * Constrain a body pose, receiver clock bias and phase ambiguity with one signal.
 *
 * The first key is a Pose3, the clock bias is in seconds, and both the
 * ambiguity and the observation are in meters. The known `leverArm` is the
 * body-frame vector from body origin to antenna. Supply `ecef_T_nav` if
 * the pose is expressed in a local navigation frame.
 *
 * The factor evaluates CarrierPhaseFactor at the ECEF antenna position.
 * The pose derivative includes the rotational effect of the offset.
 * For an ambiguity in cycles and explicit atmospheric delays, use
 * UndifferencedCarrierPhaseFactorArm.
 *
 * @ingroup navigation
 */
class GTSAM_EXPORT CarrierPhaseFactorArm
    : public NoiseModelFactorT<Vector1, Pose3, double, double>,
      private CarrierPhaseBase {
 private:
  typedef NoiseModelFactorT<Vector1, Pose3, double, double> Base;

  gnss::LeverArm arm_;

 public:
  using Base::evaluateError;

  typedef std::shared_ptr<CarrierPhaseFactorArm> shared_ptr;
  typedef CarrierPhaseFactorArm This;

  /** default constructor - only use for serialization */
  CarrierPhaseFactorArm() : CarrierPhaseBase{0.0, Point3(0, 0, 0), 0.0} {}

  virtual ~CarrierPhaseFactorArm() = default;

  /**
   * Construct a CarrierPhaseFactorArm (ECEF pose key).
   */
  CarrierPhaseFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key ambiguityKey,
      double measuredCarrierPhaseMeters, const Point3& satellitePosition,
      const Point3& leverArm, double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  /**
   * Construct a CarrierPhaseFactorArm with ecef_T_nav (local nav frame pose).
   */
  CarrierPhaseFactorArm(
      Key poseKey, Key receiverClockBiasKey, Key ambiguityKey,
      double measuredCarrierPhaseMeters, const Point3& satellitePosition,
      const Point3& leverArm, const Pose3& ecef_T_nav,
      double satelliteClockBias = 0.0,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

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

  /// vector of errors
  Vector1 evaluateError(const Pose3& pose,
                        const double& receiverClockBias,
                        const double& ambiguity,
                        OptionalMatrixType H_pose,
                        OptionalMatrixType HreceiverClockBias,
                        OptionalMatrixType Hambiguity) const override;

  /// return the lever arm
  inline const Point3& leverArm() const { return arm_.b; }

  /// return the optional ecef_T_nav transform
  inline const std::optional<Pose3>& ecefTnav() const { return arm_.ecef_T_nav; }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION  ///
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
struct traits<CarrierPhaseFactorArm>
    : public Testable<CarrierPhaseFactorArm> {};

/**
 * One carrier-phase double difference for a rover and a known base station.
 *
 * The keys are the rover antenna position (ECEF Point3, meters), reference
 * ambiguity and target ambiguity (both in cycles). Supply four phase
 * observations in meters and satellite positions at each observation time.
 * Let @f$\Delta@f$ denote rover minus base for each satellite. For reference
 * @f$r@f$ and target @f$i@f$ the residual in meters is
 * @f[
 *   e = (\Delta\rho_r-\Delta\rho_i) + \lambda(N_r-N_i)
 *       - (\Delta L_r-\Delta L_i).
 * @f]
 * The Sagnac-corrected ranges and observations use the same subtraction
 * order. Differencing cancels the clock terms. Both signals use the same
 * wavelength @f$\lambda@f$ in meters per cycle.
 *
 * Only the ambiguity difference is observable from this factor. Adding a
 * common offset to both ambiguities leaves the residual unchanged.
 *
 * @ingroup navigation
 */
class GTSAM_EXPORT DoubleDifferenceCarrierPhaseFactor
    : public NoiseModelFactorT<Vector1, Point3, double, double> {
 private:
  typedef NoiseModelFactorT<Vector1, Point3, double, double> Base;

  gnss::DoubleDifferenceData dd_;
  double lam_ = 0;

 public:
  // Expose the convenience evaluateError overloads from NoiseModelFactorN
  // (e.g. the no-Jacobian and Matrix& variants used in tests).
  using Base::evaluateError;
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

  Vector1 evaluateError(const Point3& pos, const double& ambRef,
                        const double& ambTarget, OptionalMatrixType Hpos,
                        OptionalMatrixType HambRef,
                        OptionalMatrixType HambTarget) const override;

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
    ar& boost::serialization::make_nvp("cpRovRef_", dd_.rovRef);
    ar& boost::serialization::make_nvp("cpBaseRef_", dd_.baseRef);
    ar& boost::serialization::make_nvp("cpRovTarget_", dd_.rovTarget);
    ar& boost::serialization::make_nvp("cpBaseTarget_", dd_.baseTarget);
    ar& boost::serialization::make_nvp("satRefRov_", dd_.satRefRov);
    ar& boost::serialization::make_nvp("satTargetRov_", dd_.satTargetRov);
    ar& boost::serialization::make_nvp("satRefBase_", dd_.satRefBase);
    ar& boost::serialization::make_nvp("satTargetBase_", dd_.satTargetBase);
    ar& boost::serialization::make_nvp("basePos_", dd_.basePos);
    ar& BOOST_SERIALIZATION_NVP(lam_);
  }
#endif
};

template <>
struct traits<DoubleDifferenceCarrierPhaseFactor>
    : public Testable<DoubleDifferenceCarrierPhaseFactor> {};

/**
 * One carrier-phase double difference with a rover body pose as the first key.
 *
 * The two other keys hold reference and target ambiguities in cycles.
 * The known body-frame `leverArm` locates the rover antenna. Supply
 * `ecef_T_nav` for a local pose. The base and satellite positions always
 * use ECEF coordinates in meters.
 *
 * The factor evaluates DoubleDifferenceCarrierPhaseFactor's equation at
 * the rover antenna. The pose derivative combines the two rover range
 * derivatives with the antenna position Jacobian. The ambiguity derivatives
 * are the wavelength for the reference and its negative for the target.
 *
 * @ingroup navigation
 */
class GTSAM_EXPORT DoubleDifferenceCarrierPhaseFactorArm
    : public NoiseModelFactorT<Vector1, Pose3, double, double> {
 private:
  typedef NoiseModelFactorT<Vector1, Pose3, double, double> Base;

  gnss::DoubleDifferenceData dd_;
  double lam_ = 0;
  gnss::LeverArm arm_;

 public:
  // Expose the convenience evaluateError overloads from NoiseModelFactorN
  // (e.g. the no-Jacobian and Matrix& variants used in tests).
  using Base::evaluateError;
  typedef std::shared_ptr<DoubleDifferenceCarrierPhaseFactorArm> shared_ptr;
  typedef DoubleDifferenceCarrierPhaseFactorArm This;

  DoubleDifferenceCarrierPhaseFactorArm() = default;

  virtual ~DoubleDifferenceCarrierPhaseFactorArm() = default;

  DoubleDifferenceCarrierPhaseFactorArm(
      Key poseKey, Key ambRefKey, Key ambTargetKey,
      double cpRovRefMeters, double cpBaseRefMeters,
      double cpRovTargetMeters, double cpBaseTargetMeters,
      const Point3& satRefRov, const Point3& satTargetRov,
      const Point3& satRefBase, const Point3& satTargetBase,
      const Point3& basePos, double lam,
      const Point3& leverArm,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  DoubleDifferenceCarrierPhaseFactorArm(
      Key poseKey, Key ambRefKey, Key ambTargetKey,
      double cpRovRefMeters, double cpBaseRefMeters,
      double cpRovTargetMeters, double cpBaseTargetMeters,
      const Point3& satRefRov, const Point3& satTargetRov,
      const Point3& satRefBase, const Point3& satTargetBase,
      const Point3& basePos, double lam,
      const Point3& leverArm, const Pose3& ecef_T_nav,
      const SharedNoiseModel& model = noiseModel::Unit::Create(1));

  gtsam::NonlinearFactor::shared_ptr clone() const override {
    return std::static_pointer_cast<gtsam::NonlinearFactor>(
        gtsam::NonlinearFactor::shared_ptr(new This(*this)));
  }

  void print(const std::string& s = "", const KeyFormatter& keyFormatter =
                                            DefaultKeyFormatter) const override;

  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override;

  Vector1 evaluateError(const Pose3& pose, const double& ambRef,
                        const double& ambTarget, OptionalMatrixType H_pose,
                        OptionalMatrixType HambRef,
                        OptionalMatrixType HambTarget) const override;

  inline const Point3& leverArm() const { return arm_.b; }
  inline const std::optional<Pose3>& ecefTnav() const { return arm_.ecef_T_nav; }

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class ARCHIVE>
  void serialize(ARCHIVE& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
    ar& boost::serialization::make_nvp("cpRovRef_", dd_.rovRef);
    ar& boost::serialization::make_nvp("cpBaseRef_", dd_.baseRef);
    ar& boost::serialization::make_nvp("cpRovTarget_", dd_.rovTarget);
    ar& boost::serialization::make_nvp("cpBaseTarget_", dd_.baseTarget);
    ar& boost::serialization::make_nvp("satRefRov_", dd_.satRefRov);
    ar& boost::serialization::make_nvp("satTargetRov_", dd_.satTargetRov);
    ar& boost::serialization::make_nvp("satRefBase_", dd_.satRefBase);
    ar& boost::serialization::make_nvp("satTargetBase_", dd_.satTargetBase);
    ar& boost::serialization::make_nvp("basePos_", dd_.basePos);
    ar& BOOST_SERIALIZATION_NVP(lam_);
    ar& boost::serialization::make_nvp("bL_", arm_.b);
    ar& boost::serialization::make_nvp("ecef_T_nav_", arm_.ecef_T_nav);
  }
#endif
};

template <>
struct traits<DoubleDifferenceCarrierPhaseFactorArm>
    : public Testable<DoubleDifferenceCarrierPhaseFactorArm> {};

}  // namespace gtsam
