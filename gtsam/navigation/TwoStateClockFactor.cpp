/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

// TwoStateClockFactor.cpp implements receiver clock dynamics.

#include <gtsam/navigation/TwoStateClockFactor.h>

#include <cmath>
#include <iostream>
#include <stdexcept>

namespace gtsam {
namespace {

void checkDistinctKeys(Key previousClockKey, Key currentClockKey) {
  if (previousClockKey == currentClockKey) {
    throw std::invalid_argument(
        "Clock transition requires distinct previous and current keys.");
  }
}

void checkDistinctKeys(Key previousBiasKey, Key previousDriftKey,
                       Key currentBiasKey, Key currentDriftKey) {
  if (previousBiasKey == previousDriftKey ||
      previousBiasKey == currentBiasKey ||
      previousBiasKey == currentDriftKey ||
      previousDriftKey == currentBiasKey ||
      previousDriftKey == currentDriftKey ||
      currentBiasKey == currentDriftKey) {
    throw std::invalid_argument(
        "Scalar clock transition requires four distinct keys.");
  }
}

void checkDeltaTime(double deltaTime) {
  if (!(deltaTime > 0.0) || !std::isfinite(deltaTime)) {
    throw std::invalid_argument("Clock interval must be positive and finite.");
  }
}

void checkModel(double deltaTime, const SharedNoiseModel& model) {
  checkDeltaTime(deltaTime);
  if (!model || model->dim() != 2) {
    throw std::invalid_argument("Clock transition requires a 2D noise model.");
  }
}

SharedNoiseModel oscillatorNoise(double deltaTime, double biasSpectralDensity,
                                 double driftSpectralDensity) {
  checkDeltaTime(deltaTime);
  if (!(biasSpectralDensity >= 0.0) || !std::isfinite(biasSpectralDensity) ||
      !(driftSpectralDensity > 0.0) || !std::isfinite(driftSpectralDensity)) {
    throw std::invalid_argument(
        "Clock noise intensities must be finite, with nonnegative bias "
        "intensity and positive drift intensity.");
  }

  // For Q = U*U^T with U upper triangular, U(0,1) = T*U(1,1)/2 and
  // U(0,0)^2 = S_b*T + S_d*T^3/12. Form U^{-1} directly to avoid an
  // absolute covariance threshold that would discard clock correlation.
  const double sqrtDeltaTime = std::sqrt(deltaTime);
  const double driftSigma = std::sqrt(driftSpectralDensity) * sqrtDeltaTime;
  const double biasSigma =
      std::hypot(std::sqrt(biasSpectralDensity) * sqrtDeltaTime,
                 (deltaTime / std::sqrt(12.0)) * driftSigma);
  const double inverseBiasSigma = 1.0 / biasSigma;
  const double inverseDriftSigma = 1.0 / driftSigma;
  const Matrix2 sqrtInformation{
      {inverseBiasSigma, -(0.5 * deltaTime) * inverseBiasSigma},
      {0.0, inverseDriftSigma}};
  if (!sqrtInformation.allFinite() ||
      !(inverseBiasSigma > 0.0 && inverseDriftSigma > 0.0)) {
    throw std::invalid_argument(
        "Clock noise is outside the representable range.");
  }
  return noiseModel::Gaussian::SqrtInformation(sqrtInformation, false);
}

SharedNoiseModel noiseFromAllan(double deltaTime,
                                double whiteFrequencyCoefficient,
                                double randomWalkFrequencyCoefficient) {
  checkDeltaTime(deltaTime);
  if (!(whiteFrequencyCoefficient >= 0.0) ||
      !std::isfinite(whiteFrequencyCoefficient) ||
      !(randomWalkFrequencyCoefficient > 0.0) ||
      !std::isfinite(randomWalkFrequencyCoefficient)) {
    throw std::invalid_argument(
        "Clock Allan noise coefficients must be finite, with nonnegative "
        "white frequency noise and positive random-walk frequency noise.");
  }
  // The one-sided fractional-frequency spectrum uses h_{-2}/f^2.
  constexpr double driftScale = 2.0 * M_PI * M_PI;
  return oscillatorNoise(deltaTime, 0.5 * whiteFrequencyCoefficient,
                         driftScale * randomWalkFrequencyCoefficient);
}

}  // namespace

TwoStateClockFactor::TwoStateClockFactor(Key previousClockKey,
                                         Key currentClockKey, double deltaTime,
                                         const SharedNoiseModel& model)
    : Base(model, previousClockKey, currentClockKey), deltaTime_(deltaTime) {
  checkDistinctKeys(previousClockKey, currentClockKey);
  checkModel(deltaTime, model);
}

TwoStateClockFactor::TwoStateClockFactor(Key previousClockKey,
                                         Key currentClockKey, double deltaTime,
                                         double biasSpectralDensity,
                                         double driftSpectralDensity)
    : TwoStateClockFactor(previousClockKey, currentClockKey, deltaTime,
                          oscillatorNoise(deltaTime, biasSpectralDensity,
                                          driftSpectralDensity)) {}

TwoStateClockFactor TwoStateClockFactor::FromAllan(
    Key previousClockKey, Key currentClockKey, double deltaTime,
    double whiteFrequencyCoefficient, double randomWalkFrequencyCoefficient) {
  return TwoStateClockFactor(
      previousClockKey, currentClockKey, deltaTime,
      noiseFromAllan(deltaTime, whiteFrequencyCoefficient,
                     randomWalkFrequencyCoefficient));
}

Vector2 TwoStateClockFactor::evaluateError(const Vector2& previousClock,
                                           const Vector2& currentClock,
                                           OptionalMatrixType Hprevious,
                                           OptionalMatrixType Hcurrent) const {
  const Matrix2 transition{{1.0, deltaTime_}, {0.0, 1.0}};
  if (Hprevious) *Hprevious = -transition;
  if (Hcurrent) *Hcurrent = Matrix2::Identity();
  return currentClock - transition * previousClock;
}

NonlinearFactor::shared_ptr TwoStateClockFactor::clone() const {
  return std::make_shared<TwoStateClockFactor>(*this);
}

bool TwoStateClockFactor::equals(const NonlinearFactor& expected,
                                 double tol) const {
  const auto* other = dynamic_cast<const TwoStateClockFactor*>(&expected);
  return other && Base::equals(*other, tol) &&
         traits<double>::Equals(deltaTime_, other->deltaTime_, tol);
}

void TwoStateClockFactor::print(const std::string& s,
                                const KeyFormatter& keyFormatter) const {
  Base::print(s, keyFormatter);
  std::cout << "  Clock interval: " << deltaTime_ << " s\n";
}

TwoStateClockFactorScalar::TwoStateClockFactorScalar(
    Key previousBiasKey, Key previousDriftKey, Key currentBiasKey,
    Key currentDriftKey, double deltaTime, const SharedNoiseModel& model)
    : Base(model, previousBiasKey, previousDriftKey, currentBiasKey,
           currentDriftKey),
      deltaTime_(deltaTime) {
  checkDistinctKeys(previousBiasKey, previousDriftKey, currentBiasKey,
                    currentDriftKey);
  checkModel(deltaTime, model);
}

TwoStateClockFactorScalar::TwoStateClockFactorScalar(
    Key previousBiasKey, Key previousDriftKey, Key currentBiasKey,
    Key currentDriftKey, double deltaTime, double biasSpectralDensity,
    double driftSpectralDensity)
    : TwoStateClockFactorScalar(previousBiasKey, previousDriftKey,
                                currentBiasKey, currentDriftKey, deltaTime,
                                oscillatorNoise(deltaTime, biasSpectralDensity,
                                                driftSpectralDensity)) {}

TwoStateClockFactorScalar TwoStateClockFactorScalar::FromAllan(
    Key previousBiasKey, Key previousDriftKey, Key currentBiasKey,
    Key currentDriftKey, double deltaTime, double whiteFrequencyCoefficient,
    double randomWalkFrequencyCoefficient) {
  return TwoStateClockFactorScalar(
      previousBiasKey, previousDriftKey, currentBiasKey, currentDriftKey,
      deltaTime,
      noiseFromAllan(deltaTime, whiteFrequencyCoefficient,
                     randomWalkFrequencyCoefficient));
}

Vector2 TwoStateClockFactorScalar::evaluateError(
    const double& previousBias, const double& previousDrift,
    const double& currentBias, const double& currentDrift,
    OptionalMatrixType HpreviousBias, OptionalMatrixType HpreviousDrift,
    OptionalMatrixType HcurrentBias, OptionalMatrixType HcurrentDrift) const {
  if (HpreviousBias) *HpreviousBias = Vector2{-1.0, 0.0};
  if (HpreviousDrift) *HpreviousDrift = Vector2{-deltaTime_, -1.0};
  if (HcurrentBias) *HcurrentBias = Vector2{1.0, 0.0};
  if (HcurrentDrift) *HcurrentDrift = Vector2{0.0, 1.0};
  return Vector2{currentBias - (previousBias + deltaTime_ * previousDrift),
                 currentDrift - previousDrift};
}

NonlinearFactor::shared_ptr TwoStateClockFactorScalar::clone() const {
  return std::make_shared<TwoStateClockFactorScalar>(*this);
}

bool TwoStateClockFactorScalar::equals(const NonlinearFactor& expected,
                                       double tol) const {
  const auto* other = dynamic_cast<const TwoStateClockFactorScalar*>(&expected);
  return other && Base::equals(*other, tol) &&
         traits<double>::Equals(deltaTime_, other->deltaTime_, tol);
}

void TwoStateClockFactorScalar::print(const std::string& s,
                                      const KeyFormatter& keyFormatter) const {
  Base::print(s, keyFormatter);
  std::cout << "  Clock interval: " << deltaTime_ << " s\n";
}

}  // namespace gtsam
