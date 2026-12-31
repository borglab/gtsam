/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

// GnssObservationFactor.cpp
// Joint satellite observation batches. Author: GTSAM contributors.

#include <gtsam/gnss/GnssObservationFactor.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <typeinfo>

namespace gtsam {

GnssObservationFactor::GnssObservationFactor(Key positionKey, Key clockKey,
                                             const Point3& satellitePosition,
                                             double satelliteClockBias,
                                             const Robust& robust)
    : range_(satellitePosition, satelliteClockBias), epoch_(robust) {
  if (!satellitePosition.allFinite() || !std::isfinite(satelliteClockBias))
    throw std::invalid_argument("Nonfinite GNSS satellite state");
  keys_.push_back(positionKey);
  addShared(clockKey, Role::Clock);
}

GnssObservationFactor::GnssObservationFactor(Key positionKey, Key clockKey,
                                             const Point3& satellitePosition,
                                             double satelliteClockBias,
                                             const Pose3& ecef_T_nav,
                                             const Robust& robust)
    : GnssObservationFactor(positionKey, clockKey, satellitePosition,
                            satelliteClockBias, robust) {
  ecef_T_nav_ = ecef_T_nav;
}

void GnssObservationFactor::checkMutable() const {
  if (complete_ || keys_.empty()) {
    throw std::logic_error(
        "Cannot modify a cloned or uninitialized GNSS batch");
  }
}

void GnssObservationFactor::addShared(Key key, Role role) {
  checkMutable();
  if (!epoch_.empty())
    throw std::logic_error("Configure shared GNSS states before adding rows");
  if (std::find(roles_.begin(), roles_.end(), role) != roles_.end())
    throw std::invalid_argument("GNSS state already configured");
  column(key, role);
}

size_t GnssObservationFactor::column(Key key, Role role) {
  const auto it = std::find(keys_.begin(), keys_.end(), key);
  if (it != keys_.end()) {
    const size_t index = it - keys_.begin();
    if (index == 0 || roles_[index - 1] != role)
      throw std::invalid_argument("GNSS key used for different variables");
    return index - 1;
  }
  keys_.push_back(key);
  roles_.push_back(role);
  coefficients_.conservativeResize(Eigen::NoChange, roles_.size());
  coefficients_.col(roles_.size() - 1).setZero();
  return roles_.size() - 1;
}

void GnssObservationFactor::setInterSystemBias(Key key) {
  addShared(key, Role::InterSystem);
}

void GnssObservationFactor::setIonosphere(Key key, double referenceFrequency) {
  if (!std::isfinite(referenceFrequency) || referenceFrequency <= 0) {
    throw std::invalid_argument(
        "Expected a positive reference frequency in Hz");
  }
  addShared(key, Role::Ionosphere);
  referenceFrequency_ = referenceFrequency;
}

void GnssObservationFactor::setTroposphere(Key key, double wetMapping) {
  if (!std::isfinite(wetMapping) || wetMapping <= 0)
    throw std::invalid_argument("Expected a positive wet mapping factor");
  addShared(key, Role::Wet);
  wetMapping_ = wetMapping;
}

void GnssObservationFactor::setSatelliteCorrection(Key key) {
  addShared(key, Role::Correction);
}

void GnssObservationFactor::addPseudorange(double frequency, double measured,
                                           double sigma) {
  append(frequency, measured, sigma, std::nullopt, std::nullopt);
}

void GnssObservationFactor::addPseudorange(double frequency, double measured,
                                           double sigma, Key biasKey) {
  append(frequency, measured, sigma, std::nullopt, biasKey);
}

void GnssObservationFactor::addCarrierPhase(double frequency, Key ambiguityKey,
                                            double measured, double sigma) {
  append(frequency, measured, sigma, ambiguityKey, std::nullopt);
}

void GnssObservationFactor::append(double frequency, double measured,
                                   double sigma,
                                   std::optional<Key> ambiguityKey,
                                   std::optional<Key> biasKey) {
  checkMutable();
  if (!std::isfinite(frequency) || frequency <= 0 || !std::isfinite(measured))
    throw std::invalid_argument("Invalid GNSS frequency or measurement");
  const double ratio = referenceFrequency_ / frequency;
  const double iono = (ambiguityKey ? -1.0 : 1.0) * ratio * ratio;
  const double wavelength = gnss::C_LIGHT / frequency;
  if (!std::isfinite(iono) || !std::isfinite(wavelength))
    throw std::invalid_argument("Invalid GNSS frequency ratio");

  auto noise = epoch_.independentNoiseWith(sigma);
  epoch_.reserveNext();
  const auto row = coefficients_.rows();
  std::optional<size_t> slot;
  if (ambiguityKey) slot = column(*ambiguityKey, Role::Ambiguity);
  if (biasKey) slot = column(*biasKey, Role::Bias);
  coefficients_.conservativeResize(row + 1, Eigen::NoChange);
  for (size_t j = 0; j < roles_.size(); ++j) {
    double coefficient = 0.0;
    switch (roles_[j]) {
      case Role::Clock:
      case Role::InterSystem:
        coefficient = gnss::C_LIGHT;
        break;
      case Role::Wet:
        coefficient = wetMapping_;
        break;
      case Role::Ionosphere:
        coefficient = iono;
        break;
      case Role::Correction:
        coefficient = -1.0;
        break;
      case Role::Ambiguity:
      case Role::Bias:
        break;
    }
    coefficients_(row, j) = coefficient;
  }
  if (slot) coefficients_(row, *slot) = ambiguityKey ? wavelength : 1.0;
  epoch_.push({frequency, ambiguityKey.has_value()}, measured, sigma);
  noiseModel_ = std::move(noise);
}

void GnssObservationFactor::addBias(size_t row, Key biasKey,
                                    double coefficient) {
  checkMutable();
  if (row >= dim()) throw std::out_of_range("Invalid GNSS row");
  if (!std::isfinite(coefficient) || coefficient == 0.0)
    throw std::invalid_argument("Expected a finite nonzero bias coefficient");
  const size_t j = column(biasKey, Role::Bias);
  if (coefficients_(row, j) != 0.0)
    throw std::invalid_argument("Duplicate bias on GNSS row");
  coefficients_(row, j) = coefficient;
}

GnssObservationFactor::Robust GnssObservationFactor::robust() const {
  if (!noiseModel_ && epoch_.empty()) return epoch_.robust();
  const auto* model =
      dynamic_cast<const noiseModel::Robust*>(noiseModel_.get());
  return model ? model->robust() : nullptr;
}

KeyVector GnssObservationFactor::observationKeys(size_t row) const {
  if (row >= dim()) throw std::out_of_range("Invalid GNSS row");
  KeyVector result;
  for (size_t j = 0; j < roles_.size(); ++j) {
    if ((roles_[j] == Role::Bias || roles_[j] == Role::Ambiguity) &&
        coefficients_(row, j) != 0.0)
      result.push_back(keys_[j + 1]);
  }
  return result;
}

Point3 GnssObservationFactor::antennaPosition(const Values& values,
                                              Matrix* H) const {
  if (H) *H = Matrix3::Identity();
  return values.at<Point3>(keys_[0]);
}

Vector GnssObservationFactor::unwhitenedError(const Values& values,
                                              OptionalMatrixVecType H) const {
  if (H) H->resize(size());
  if (epoch_.empty()) {
    if (H && !keys_.empty()) {
      (*H)[0].resize(
          0, dynamic_cast<const GnssObservationFactorArm*>(this) ? 6 : 3);
      for (size_t i = 1; i < size(); ++i) (*H)[i].resize(0, 1);
    }
    return Vector(0);
  }

  Matrix Dantenna;
  Point3 position = antennaPosition(values, H ? &Dantenna : nullptr);
  if (ecef_T_nav_) {
    position = ecef_T_nav_->transformFrom(position);
    if (H) Dantenna = ecef_T_nav_->rotation().matrix() * Dantenna;
  }
  Matrix13 Drange;
  const double prediction =
      range_(position, values.at<double>(keys_[1]), H ? &Drange : nullptr);
  Vector residuals = Vector::Constant(dim(), prediction);
  // The receiver clock is already included in the common range prediction.
  for (size_t j = 1; j < roles_.size(); ++j)
    residuals += coefficients_.col(j) * values.at<double>(keys_[j + 1]);
  residuals -= Eigen::Map<const Vector>(epoch_.measured().data(), dim());
  if (H) {
    (*H)[0] = (Drange * Dantenna).replicate(dim(), 1);
    for (size_t j = 0; j < roles_.size(); ++j)
      (*H)[j + 1] = coefficients_.col(j);
  }
  return residuals;
}

bool GnssObservationFactor::equals(const NonlinearFactor& expected,
                                   double tol) const {
  const auto* other = dynamic_cast<const GnssObservationFactor*>(&expected);
  return other && typeid(*this) == typeid(expected) &&
         Base::equals(expected, tol) && range_.equals(other->range_, tol) &&
         roles_ == other->roles_ &&
         std::abs(referenceFrequency_ - other->referenceFrequency_) <= tol &&
         std::abs(wetMapping_ - other->wetMapping_) <= tol &&
         ecef_T_nav_.has_value() == other->ecef_T_nav_.has_value() &&
         (!ecef_T_nav_ || ecef_T_nav_->equals(*other->ecef_T_nav_, tol)) &&
         epoch_.equals(other->epoch_, tol) &&
         equal_with_abs_tol(coefficients_, other->coefficients_, tol);
}

GnssObservationFactorArm::GnssObservationFactorArm(
    Key poseKey, Key clockKey, const Point3& satellitePosition,
    double satelliteClockBias, const gnss::LeverArm& arm,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base(poseKey, clockKey, satellitePosition, satelliteClockBias, robust),
      arm_(arm) {}

GnssObservationFactorArm::GnssObservationFactorArm(
    Key poseKey, Key clockKey, const Point3& satellitePosition,
    double satelliteClockBias, const gnss::LeverArm& arm,
    const Pose3& ecef_T_nav,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base(poseKey, clockKey, satellitePosition, satelliteClockBias, ecef_T_nav,
           robust),
      arm_(arm) {}

Point3 GnssObservationFactorArm::antennaPosition(const Values& values,
                                                 Matrix* H) const {
  Matrix36 Dpose;
  const Point3 position =
      arm_(values.at<Pose3>(keys_[0]), H ? &Dpose : nullptr);
  if (H) *H = Dpose;
  return position;
}

bool GnssObservationFactorArm::equals(const NonlinearFactor& expected,
                                      double tol) const {
  const auto* other = dynamic_cast<const GnssObservationFactorArm*>(&expected);
  return other && arm_.equals(other->arm_, tol) && Base::equals(expected, tol);
}

}  // namespace gtsam
