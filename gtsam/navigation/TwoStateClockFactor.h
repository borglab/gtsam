/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 * @file TwoStateClockFactor.h
 * @brief Receiver clock bias and drift dynamics
 * @author Scott Baker
 */

#pragma once

#include <gtsam/nonlinear/NoiseModelFactorN.h>

namespace gtsam {

/**
 * Gaussian clock dynamics between two epochs. Each Vector2 contains clock
 * bias in seconds followed by fractional frequency offset (drift) in seconds
 * per second. Over an interval T, the mean transition is [b + T*d, d].
 *
 * For continuous white frequency noise with intensity S_b and random-walk
 * frequency noise with intensity S_d, the discrete process covariance is
 * Q(0,0) = S_b*T + S_d*T^3/3, Q(0,1) = Q(1,0) = S_d*T^2/2, and
 * Q(1,1) = S_d*T. The same drift perturbation contributes to both errors.
 *
 * Add a factor for each interval of continuous oscillator operation. Start a
 * new chain after a clock reset. Priors or measurements must anchor the chain.
 *
 * @ingroup navigation
 */
class GTSAM_EXPORT TwoStateClockFactor
    : public NoiseModelFactorT<Vector2, Vector2, Vector2> {
  using Base = NoiseModelFactorT<Vector2, Vector2, Vector2>;

 public:
  using shared_ptr = std::shared_ptr<TwoStateClockFactor>;
  using This = TwoStateClockFactor;
  using Base::evaluateError;

  /// Construct an empty factor for serialization.
  TwoStateClockFactor() = default;

  /**
   * Construct a clock transition with a supplied noise model.
   * @param previousClockKey Previous [bias, drift] state key.
   * @param currentClockKey Current [bias, drift] state key, distinct from
   * previousClockKey.
   * @param deltaTime Positive finite interval in seconds.
   * @param model Two-dimensional noise model in [bias, drift] residual order.
   * @throws std::invalid_argument if the keys are not distinct, or if the
   * interval or noise model is invalid.
   */
  TwoStateClockFactor(Key previousClockKey, Key currentClockKey,
                      double deltaTime, const SharedNoiseModel& model);

  /**
   * Construct a transition with the discrete oscillator process covariance.
   * @param previousClockKey Previous [bias, drift] state key.
   * @param currentClockKey Current [bias, drift] state key, distinct from
   * previousClockKey.
   * @param deltaTime Positive finite interval in seconds.
   * @param biasSpectralDensity Nonnegative finite white frequency noise
   * intensity S_b in seconds.
   * @param driftSpectralDensity Positive finite random-walk frequency noise
   * intensity S_d in inverse seconds.
   * @throws std::invalid_argument if the keys are not distinct, or if the
   * interval or noise parameters are invalid. For a fully deterministic
   * transition, use the supplied-model overload with
   * noiseModel::Constrained::All(2). For noisy bias with exact drift equality,
   * use separate bias and drift factors rather than
   * noiseModel::Constrained::MixedSigmas in a single factor, which can trigger
   * IndeterminateSystemException in sequential and multifrontal QR solvers.
   */
  TwoStateClockFactor(Key previousClockKey, Key currentClockKey,
                      double deltaTime, double biasSpectralDensity,
                      double driftSpectralDensity);

  /**
   * Construct a transition using fractional-frequency noise coefficients
   * S_b = h_0/2 and S_d = 2*pi^2*h_{-2}.
   * @param previousClockKey Previous [bias, drift] state key.
   * @param currentClockKey Current [bias, drift] state key, distinct from
   * previousClockKey.
   * @param deltaTime Positive finite interval in seconds.
   * @param whiteFrequencyCoefficient Nonnegative finite h_0 in seconds.
   * @param randomWalkFrequencyCoefficient Positive finite h_{-2} in inverse
   * seconds.
   * @throws std::invalid_argument if the keys are not distinct, or if the
   * interval or noise parameters are invalid.
   */
  static TwoStateClockFactor FromAllan(Key previousClockKey,
                                       Key currentClockKey, double deltaTime,
                                       double whiteFrequencyCoefficient,
                                       double randomWalkFrequencyCoefficient);

  /// Return the interval between clock states in seconds.
  double dt() const { return deltaTime_; }

  /// Return the current clock state minus the predicted clock state.
  Vector2 evaluateError(const Vector2& previousClock,
                        const Vector2& currentClock,
                        OptionalJacobian<2, 2> Hprevious,
                        OptionalJacobian<2, 2> Hcurrent) const override;

  /// Make a copy of the factor.
  NonlinearFactor::shared_ptr clone() const override;

  /// Check factor equality, including the epoch interval.
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override;

  /// Print the factor and epoch interval.
  void print(const std::string& s = "", const KeyFormatter& keyFormatter =
                                            DefaultKeyFormatter) const override;

 private:
  double deltaTime_ = 0.0;

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;

  template <class Archive>
  void serialize(Archive& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
    ar& boost::serialization::make_nvp("dt_", deltaTime_);
  }
#endif
};

/// Testable traits for the vector clock factor.
template <>
struct traits<TwoStateClockFactor> : public Testable<TwoStateClockFactor> {};

/**
 * The same oscillator transition as TwoStateClockFactor with separate scalar
 * bias and drift keys. Code and carrier-phase factors can use the bias key
 * directly. Bias is in seconds and drift is in seconds per second.
 *
 * @ingroup navigation
 */
class GTSAM_EXPORT TwoStateClockFactorScalar
    : public NoiseModelFactorT<Vector2, double, double, double, double> {
  using Base = NoiseModelFactorT<Vector2, double, double, double, double>;

 public:
  using shared_ptr = std::shared_ptr<TwoStateClockFactorScalar>;
  using This = TwoStateClockFactorScalar;
  using Base::evaluateError;

  /// Construct an empty factor for serialization.
  TwoStateClockFactorScalar() = default;

  /**
   * Construct a scalar-key clock transition with a supplied noise model.
   * All four keys must be distinct.
   * @param previousBiasKey Previous clock bias key.
   * @param previousDriftKey Previous clock drift key.
   * @param currentBiasKey Current clock bias key.
   * @param currentDriftKey Current clock drift key.
   * @param deltaTime Positive finite interval in seconds.
   * @param model Two-dimensional noise model in [bias, drift] residual order.
   * @throws std::invalid_argument if the four keys are not distinct, or if the
   * interval or noise model is invalid.
   */
  TwoStateClockFactorScalar(Key previousBiasKey, Key previousDriftKey,
                            Key currentBiasKey, Key currentDriftKey,
                            double deltaTime, const SharedNoiseModel& model);

  /**
   * Construct a scalar-key transition with the discrete oscillator covariance.
   * All four keys must be distinct.
   * @param previousBiasKey Previous clock bias key.
   * @param previousDriftKey Previous clock drift key.
   * @param currentBiasKey Current clock bias key.
   * @param currentDriftKey Current clock drift key.
   * @param deltaTime Positive finite interval in seconds.
   * @param biasSpectralDensity Nonnegative finite white frequency noise
   * intensity S_b in seconds.
   * @param driftSpectralDensity Positive finite random-walk frequency noise
   * intensity S_d in inverse seconds.
   * @throws std::invalid_argument if the four keys are not distinct, or if the
   * interval or noise parameters are invalid. For a fully deterministic
   * transition, use the supplied-model overload with
   * noiseModel::Constrained::All(2). For noisy bias with exact drift equality,
   * use separate bias and drift factors rather than
   * noiseModel::Constrained::MixedSigmas in a single factor, which can trigger
   * IndeterminateSystemException in sequential and multifrontal QR solvers.
   */
  TwoStateClockFactorScalar(Key previousBiasKey, Key previousDriftKey,
                            Key currentBiasKey, Key currentDriftKey,
                            double deltaTime, double biasSpectralDensity,
                            double driftSpectralDensity);

  /**
   * Construct a scalar-key transition using fractional-frequency noise
   * coefficients S_b = h_0/2 and S_d = 2*pi^2*h_{-2}.
   * All four keys must be distinct.
   * @param previousBiasKey Previous clock bias key.
   * @param previousDriftKey Previous clock drift key.
   * @param currentBiasKey Current clock bias key.
   * @param currentDriftKey Current clock drift key.
   * @param deltaTime Positive finite interval in seconds.
   * @param whiteFrequencyCoefficient Nonnegative finite h_0 in seconds.
   * @param randomWalkFrequencyCoefficient Positive finite h_{-2} in inverse
   * seconds.
   * @throws std::invalid_argument if the four keys are not distinct, or if the
   * interval or noise parameters are invalid.
   */
  static TwoStateClockFactorScalar FromAllan(
      Key previousBiasKey, Key previousDriftKey, Key currentBiasKey,
      Key currentDriftKey, double deltaTime, double whiteFrequencyCoefficient,
      double randomWalkFrequencyCoefficient);

  /// Return the interval between clock states in seconds.
  double dt() const { return deltaTime_; }

  /// Return the residual in [bias, drift] order.
  Vector2 evaluateError(const double& previousBias, const double& previousDrift,
                        const double& currentBias, const double& currentDrift,
                        OptionalJacobian<2, 1> HpreviousBias,
                        OptionalJacobian<2, 1> HpreviousDrift,
                        OptionalJacobian<2, 1> HcurrentBias,
                        OptionalJacobian<2, 1> HcurrentDrift) const override;

  /// Make a copy of the factor.
  NonlinearFactor::shared_ptr clone() const override;

  /// Check factor equality, including the epoch interval.
  bool equals(const NonlinearFactor& expected,
              double tol = 1e-9) const override;

  /// Print the factor and epoch interval.
  void print(const std::string& s = "", const KeyFormatter& keyFormatter =
                                            DefaultKeyFormatter) const override;

 private:
  double deltaTime_ = 0.0;

#if GTSAM_ENABLE_BOOST_SERIALIZATION
  friend class boost::serialization::access;

  template <class Archive>
  void serialize(Archive& ar, const unsigned int /*version*/) {
    ar& BOOST_SERIALIZATION_BASE_OBJECT_NVP(Base);
    ar& boost::serialization::make_nvp("dt_", deltaTime_);
  }
#endif
};

/// Testable traits for the scalar clock factor.
template <>
struct traits<TwoStateClockFactorScalar>
    : public Testable<TwoStateClockFactorScalar> {};

}  // namespace gtsam
