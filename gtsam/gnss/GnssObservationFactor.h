/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file GnssObservationFactor.h
 * @brief Joint code and carrier phase at one satellite and epoch.
 * @author GTSAM contributors
 */
#pragma once

#include <gtsam/base/std_optional_serialization.h>
#include <gtsam/gnss/GnssCommon.h>
#include <gtsam/gnss/GnssEpoch.h>
#include <gtsam/nonlinear/NonlinearFactor.h>

#include <optional>
#include <vector>

namespace gtsam {

namespace gnss {

/// Signal information for one row of a joint satellite observation.
struct SignalObservation {
  double frequency = 0.0;  ///< Carrier frequency in Hz.
  bool phase = false;      ///< True for carrier phase, false for code.

  /// Compare the frequency and observable type.
  bool equals(const SignalObservation& other, double tol = 1e-9) const {
    return phase == other.phase &&
           traits<double>::Equals(frequency, other.frequency, tol);
  }

#if GTSAM_ENABLE_BOOST_SERIALIZATION
 private:
  friend class boost::serialization::access;
  template <class Archive>
  void serialize(Archive& ar, unsigned int) {
    ar& BOOST_SERIALIZATION_NVP(frequency);
    ar& BOOST_SERIALIZATION_NVP(phase);
  }
#endif
};

}  // namespace gnss

/**
 * Joint pseudorange and carrier phase from one satellite at one epoch.
 *
 * Configure the shared states before adding rows. Correct fixed effects such
 * as dry delay and signal group delays in the measurements. The prediction
 * uses geometric range including Sagnac, receiver minus satellite clock,
 * and the selected scalar states. Residuals are prediction minus measurement
 * in meters. Rows are independent by default. To specify a full conditional
 * covariance in row order, use cloneWithNewNoiseModel() on the completed batch.
 *
 * Use one reference signal for receiver code biases and provide priors or
 * dynamics for otherwise unobservable states. Finish construction before
 * graph insertion. Clones reject changes to the observations and keys.
 *
 * @ingroup gnss
 */
class GTSAM_EXPORT GnssObservationFactor : public NoiseModelFactor {
  using Base = NoiseModelFactor;
  using Robust = noiseModel::mEstimator::Base::shared_ptr;
  enum class Role {
    Clock,
    InterSystem,
    Wet,
    Ionosphere,
    Correction,
    Bias,
    Ambiguity
  };

  gnss::Pseudorange range_;
  std::optional<Pose3> ecef_T_nav_;
  gnss::Epoch<gnss::SignalObservation> epoch_;
  // Column j always describes keys_[j+1], including after rekeying.
  std::vector<Role> roles_;
  Matrix coefficients_;
  double referenceFrequency_ = 0.0;
  double wetMapping_ = 0.0;
  bool complete_ = false;

  void checkMutable() const;
  void addShared(Key key, Role role);
  size_t column(Key key, Role role);
  void append(double frequency, double measured, double sigma,
              std::optional<Key> ambiguityKey, std::optional<Key> biasKey);

 protected:
  /// Return the antenna position and its Jacobian in the receiver state frame.
  virtual Point3 antennaPosition(const Values& values, Matrix* H) const;

  /// Preserve the dynamic type and prevent further changes after cloning.
  template <class Factor>
  static NonlinearFactor::shared_ptr cloneBatch(const Factor& factor) {
    auto copy = std::make_shared<Factor>(factor);
    copy->complete_ = true;
    return copy;
  }

 public:
  using Base::unwhitenedError;

  /// Default constructor for serialization only.
  GnssObservationFactor() = default;

  /**
   * Construct an empty batch for an ECEF antenna position.
   * @param positionKey Antenna position (Point3, m).
   * @param clockKey Receiver clock bias (double, s).
   * @param satellitePosition Unrotated transmit-time ECEF position (m).
   * @param satelliteClockBias Satellite clock bias (s).
   * @param robust Optional independent robust estimator for each row.
   * @throws std::invalid_argument for repeated keys or nonfinite satellite
   * data.
   */
  GnssObservationFactor(Key positionKey, Key clockKey,
                        const Point3& satellitePosition,
                        double satelliteClockBias = 0.0,
                        const Robust& robust = nullptr);

  /**
   * Construct an empty batch for a local antenna position.
   * @param positionKey Antenna position in the navigation frame (Point3, m).
   * @param clockKey Receiver clock bias (double, s).
   * @param satellitePosition Unrotated transmit-time ECEF position (m).
   * @param satelliteClockBias Satellite clock bias (s).
   * @param ecef_T_nav Fixed navigation-to-ECEF transform.
   * @param robust Optional independent robust estimator for each row.
   * @throws std::invalid_argument for repeated keys or nonfinite satellite
   * data.
   */
  GnssObservationFactor(Key positionKey, Key clockKey,
                        const Point3& satellitePosition,
                        double satelliteClockBias, const Pose3& ecef_T_nav,
                        const Robust& robust = nullptr);

  /// Add an inter-system offset (s) to the receiver clock for every row.
  void setInterSystemBias(Key key);

  /// Estimate slant delay (m) at a positive reference frequency (Hz, GPS L1 by
  /// default).
  void setIonosphere(Key key, double referenceFrequency = 1575.42e6);

  /// Add the zenith wet delay (m) scaled by a positive slant mapping factor.
  void setTroposphere(Key key, double wetMapping);

  /// Subtract a common range correction (m), as in
  /// DifferentialPseudorangeFactor.
  void setSatelliteCorrection(Key key);

  /// Append code in meters with positive carrier frequency (Hz) and sigma (m).
  void addPseudorange(double frequency, double measured, double sigma = 1.0);

  /// Append code as above with an additive receiver signal bias (m).
  void addPseudorange(double frequency, double measured, double sigma,
                      Key biasKey);

  /**
   * Append carrier phase in meters with a positive frequency (Hz) and sigma
   * (m). Use a scalar ambiguity in cycles, shared over continuous lock on this
   * signal. The ionosphere coefficient has the opposite sign from code.
   */
  void addCarrierPhase(double frequency, Key ambiguityKey, double measured,
                       double sigma = 1.0);

  /// Add coefficient times a scalar bias to a zero-based row, in meters.
  void addBias(size_t row, Key biasKey, double coefficient = 1.0);

  /// Return the ambiguity and bias keys for a row in graph key order.
  KeyVector observationKeys(size_t row) const;

  /// Return the original signal types, measurements and standard deviations.
  const gnss::Epoch<gnss::SignalObservation>& epoch() const { return epoch_; }

  /// Return the active robust estimator, or nullptr for Gaussian weighting.
  Robust robust() const;

  /// Return the local navigation frame if specified.
  const std::optional<Pose3>& ecefTnav() const { return ecef_T_nav_; }

  /// Number of code and phase observations.
  size_t dim() const override { return epoch_.size(); }

  /// Return a completed copy.
  NonlinearFactor::shared_ptr clone() const override {
    return cloneBatch(*this);
  }

  /// Compare the receiver, satellite, observations, coefficients and noise.
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override;

  /// Predict the code and phase residuals and their derivatives in key order.
  Vector unwhitenedError(const Values& values,
                         OptionalMatrixVecType H = nullptr) const override;

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class Archive>
  void serialize(Archive& ar, unsigned int) {
    ar.template register_type<gnss::IndependentRobust>();
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
    ar& BOOST_SERIALIZATION_NVP(range_);
    ar& BOOST_SERIALIZATION_NVP(ecef_T_nav_);
    epoch_.serialize(ar);
    ar& BOOST_SERIALIZATION_NVP(roles_);
    ar& BOOST_SERIALIZATION_NVP(coefficients_);
    ar& BOOST_SERIALIZATION_NVP(referenceFrequency_);
    ar& BOOST_SERIALIZATION_NVP(wetMapping_);
    ar& BOOST_SERIALIZATION_NVP(complete_);
  }
#endif
};

/// Joint code and carrier phase for an antenna displaced from a body pose.
class GTSAM_EXPORT GnssObservationFactorArm : public GnssObservationFactor {
  using Base = GnssObservationFactor;
  gnss::LeverArm arm_;

  Point3 antennaPosition(const Values& values, Matrix* H) const override;

 public:
  /// Default constructor for serialization only.
  GnssObservationFactorArm() = default;

  /**
   * Construct an empty batch for an ECEF body pose.
   * @param poseKey Body pose in ECEF (Pose3, m).
   * @param clockKey Receiver clock bias (double, s).
   * @param satellitePosition Unrotated transmit-time ECEF position (m).
   * @param satelliteClockBias Satellite clock bias (s).
   * @param arm Body-frame offset to the antenna (m).
   * @param robust Optional independent robust estimator for each row.
   * @throws std::invalid_argument for repeated keys or nonfinite satellite
   * data.
   */
  GnssObservationFactorArm(
      Key poseKey, Key clockKey, const Point3& satellitePosition,
      double satelliteClockBias, const gnss::LeverArm& arm,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /**
   * Construct an empty batch for a local body pose.
   * @param poseKey Body pose in the navigation frame (Pose3, m).
   * @param clockKey Receiver clock bias (double, s).
   * @param satellitePosition Unrotated transmit-time ECEF position (m).
   * @param satelliteClockBias Satellite clock bias (s).
   * @param arm Body-frame offset to the antenna (m).
   * @param ecef_T_nav Fixed navigation-to-ECEF transform.
   * @param robust Optional independent robust estimator for each row.
   * @throws std::invalid_argument for repeated keys or nonfinite satellite
   * data.
   */
  GnssObservationFactorArm(
      Key poseKey, Key clockKey, const Point3& satellitePosition,
      double satelliteClockBias, const gnss::LeverArm& arm,
      const Pose3& ecef_T_nav,
      const noiseModel::mEstimator::Base::shared_ptr& robust = nullptr);

  /// Return the antenna configuration.
  const gnss::LeverArm& arm() const { return arm_; }

  /// Return a completed copy with the same lever arm.
  NonlinearFactor::shared_ptr clone() const override {
    return cloneBatch(*this);
  }

  /// Compare the lever arm and the underlying joint observations.
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override;

 private:
#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;
  template <class Archive>
  void serialize(Archive& ar, unsigned int) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
    ar& BOOST_SERIALIZATION_NVP(arm_);
  }
#endif
};

/// Testable traits for joint satellite observations.
template <>
struct traits<GnssObservationFactor> : Testable<GnssObservationFactor> {};

/// Testable traits for joint observations with a lever arm.
template <>
struct traits<GnssObservationFactorArm> : Testable<GnssObservationFactorArm> {};

}  // namespace gtsam
