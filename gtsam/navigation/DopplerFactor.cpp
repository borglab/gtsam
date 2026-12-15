/* ----------------------------------------------------------------------------

 * GTSAM Copyright 2010, Georgia Tech Research Corporation,
 * Atlanta, Georgia 30332-0415
 * All Rights Reserved
 * Authors: Frank Dellaert, et al. (see THANKS for the full author list)

 * See LICENSE for the license information

 * -------------------------------------------------------------------------- */

/**
 *  @file   DopplerFactor.cpp
 *  @brief  Implementation of the GNSS Doppler (range-rate) factor
 *  @date   July 2026
 **/

#include "DopplerFactor.h"

#include <cmath>
#include <stdexcept>
#include <utility>

namespace gtsam {

using gnss::C_LIGHT;
using gnss::OMGE;

namespace {

void checkPositiveDt(const double dt, const char* factorName) {
  if (!(dt > 0.0)) {
    throw std::invalid_argument(std::string(factorName) +
                                ": dt must be positive");
  }
}

}  // namespace

//***************************************************************************
// DopplerMeasurement
//***************************************************************************
DopplerMeasurement::DopplerMeasurement(
    const double measuredDoppler, const double wavelength,
    const Point3& satellitePosition, const Point3& satelliteVelocity,
    const Point3& receiverPosition, const double satelliteClockDrift,
    const double sigma)
    : measRangeRate(-wavelength * measuredDoppler),
      sigma(sigma) {
  if (!(sigma > 0.0)) {
    throw std::invalid_argument("DopplerMeasurement: sigma must be positive");
  }
  // Line-of-sight unit vector (receiver -> satellite), Sagnac-aware geodist.
  gnss::geodist(satellitePosition, receiverPosition, los);
  // Earth-rotation (Sagnac) rate term:
  //   (OMGE/c) * (v_s.x*r_r.y + r_s.x*v_r.y - v_s.y*r_r.x - r_s.y*v_r.x)
  const double k = OMGE / C_LIGHT;
  const double sagnacOffset =
      k * (satelliteVelocity.x() * receiverPosition.y() -
           satelliteVelocity.y() * receiverPosition.x());
  velocityGradient =
      Vector3(-k * satellitePosition.y(), k * satellitePosition.x(), 0.0) - los;
  satelliteRate =
      los.dot(satelliteVelocity) - C_LIGHT * satelliteClockDrift + sagnacOffset;
}

void DopplerMeasurement::print(const std::string& s) const {
  if (!s.empty()) std::cout << s << '\n';
  gtsam::print(measRangeRate, "  measured range rate (m/s): ");
  gtsam::print(Vector(los), "  line-of-sight (rcv->sat): ");
  gtsam::print(Vector(velocityGradient), "  velocity gradient (ECEF): ");
  gtsam::print(satelliteRate, "  satellite contribution (m/s): ");
  gtsam::print(sigma, "  sigma (m/s): ");
}

bool DopplerMeasurement::equals(const DopplerMeasurement& other,
                                double tol) const {
  return traits<double>::Equals(measRangeRate, other.measRangeRate, tol) &&
         traits<Point3>::Equals(los, other.los, tol) &&
         traits<Vector3>::Equals(velocityGradient, other.velocityGradient,
                                 tol) &&
         traits<double>::Equals(satelliteRate, other.satelliteRate, tol) &&
         traits<double>::Equals(sigma, other.sigma, tol);
}

//***************************************************************************
// DopplerFactor
//***************************************************************************
DopplerFactor::DopplerFactor(
    const Key velocityKey, const Key clockBiasPrevKey,
    const Key clockBiasCurrKey, const double dt,
    std::vector<DopplerMeasurement> measurements,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base({velocityKey, clockBiasPrevKey, clockBiasCurrKey},
           std::move(measurements), robust, {}, {dt}) {
  checkPositiveDt(dt, "DopplerFactor");
}

DopplerFactor::DopplerFactor(const Key velocityKey, const Key clockBiasPrevKey,
                             const Key clockBiasCurrKey,
                             const double measuredDoppler,
                             const double wavelength,
                             const Point3& satellitePosition,
                             const Point3& satelliteVelocity,
                             const Point3& receiverPosition, const double dt,
                             const double satelliteClockDrift,
                             const SharedNoiseModel& model)
    : DopplerFactor(velocityKey, clockBiasPrevKey, clockBiasCurrKey, dt) {
  double sigma = 1.0;
  gnss::extractScalarNoiseModel(model, sigma, robust_);
  measurements_.emplace_back(measuredDoppler, wavelength, satellitePosition,
                             satelliteVelocity, receiverPosition,
                             satelliteClockDrift, sigma);
}

Vector DopplerFactor::evaluateError(const Vector3& velocity,
                                    const double& clockBiasPrev,
                                    const double& clockBiasCurr,
                                    OptionalMatrixType Hvelocity,
                                    OptionalMatrixType HclockBiasPrev,
                                    OptionalMatrixType HclockBiasCurr) const {
  return evaluateRows(velocity, clockBiasPrev, clockBiasCurr, Hvelocity,
                      HclockBiasPrev, HclockBiasCurr);
}

double DopplerFactor::measuredRangeRate() const {
  if (measurements_.empty()) {
    throw std::out_of_range("DopplerFactor has no measurements");
  }
  return measurements_.front().measRangeRate;
}

const Point3& DopplerFactor::lineOfSight() const {
  if (measurements_.empty()) {
    throw std::out_of_range("DopplerFactor has no measurements");
  }
  return measurements_.front().los;
}

//***************************************************************************
// DopplerFactorArm
//***************************************************************************
DopplerFactorArm::DopplerFactorArm(
    const Key poseKey, const Key velocityKey, const Key clockBiasPrevKey,
    const Key clockBiasCurrKey, const Point3& leverArm,
    const Point3& angularVelocity, const double dt,
    std::vector<DopplerMeasurement> measurements,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base({poseKey, velocityKey, clockBiasPrevKey, clockBiasCurrKey},
           std::move(measurements), robust,
           {gnss::LeverArm(leverArm), angularVelocity}, {dt}) {
  checkPositiveDt(dt, "DopplerFactorArm");
}

DopplerFactorArm::DopplerFactorArm(
    const Key poseKey, const Key velocityKey, const Key clockBiasPrevKey,
    const Key clockBiasCurrKey, const Point3& leverArm, const Pose3& ecef_T_nav,
    const Point3& angularVelocity, const double dt,
    std::vector<DopplerMeasurement> measurements,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base({poseKey, velocityKey, clockBiasPrevKey, clockBiasCurrKey},
           std::move(measurements), robust,
           {gnss::LeverArm(leverArm, ecef_T_nav), angularVelocity}, {dt}) {
  checkPositiveDt(dt, "DopplerFactorArm");
}

DopplerFactorArm::DopplerFactorArm(
    const Key poseKey, const Key velocityKey, const Key clockBiasPrevKey,
    const Key clockBiasCurrKey, const double measuredDoppler,
    const double wavelength, const Point3& satellitePosition,
    const Point3& satelliteVelocity, const Point3& receiverPosition,
    const Point3& leverArm, const Point3& angularVelocity, const double dt,
    const double satelliteClockDrift, const SharedNoiseModel& model)
    : DopplerFactorArm(poseKey, velocityKey, clockBiasPrevKey, clockBiasCurrKey,
                       leverArm, angularVelocity, dt) {
  double sigma = 1.0;
  gnss::extractScalarNoiseModel(model, sigma, robust_);
  measurements_.emplace_back(measuredDoppler, wavelength, satellitePosition,
                             satelliteVelocity, receiverPosition,
                             satelliteClockDrift, sigma);
}

DopplerFactorArm::DopplerFactorArm(
    const Key poseKey, const Key velocityKey, const Key clockBiasPrevKey,
    const Key clockBiasCurrKey, const double measuredDoppler,
    const double wavelength, const Point3& satellitePosition,
    const Point3& satelliteVelocity, const Point3& receiverPosition,
    const Point3& leverArm, const Pose3& ecef_T_nav,
    const Point3& angularVelocity, const double dt,
    const double satelliteClockDrift, const SharedNoiseModel& model)
    : DopplerFactorArm(poseKey, velocityKey, clockBiasPrevKey, clockBiasCurrKey,
                       leverArm, ecef_T_nav, angularVelocity, dt) {
  double sigma = 1.0;
  gnss::extractScalarNoiseModel(model, sigma, robust_);
  measurements_.emplace_back(measuredDoppler, wavelength, satellitePosition,
                             satelliteVelocity, receiverPosition,
                             satelliteClockDrift, sigma);
}

Vector DopplerFactorArm::evaluateError(
    const Pose3& pose, const Vector3& velocity, const double& clockBiasPrev,
    const double& clockBiasCurr, OptionalMatrixType Hpose,
    OptionalMatrixType Hvelocity, OptionalMatrixType HclockBiasPrev,
    OptionalMatrixType HclockBiasCurr) const {
  return evaluateRows(pose, velocity, clockBiasPrev, clockBiasCurr, Hpose,
                      Hvelocity, HclockBiasPrev, HclockBiasCurr);
}

double DopplerFactorArm::measuredRangeRate() const {
  if (measurements_.empty()) {
    throw std::out_of_range("DopplerFactorArm has no measurements");
  }
  return measurements_.front().measRangeRate;
}

const Point3& DopplerFactorArm::lineOfSight() const {
  if (measurements_.empty()) {
    throw std::out_of_range("DopplerFactorArm has no measurements");
  }
  return measurements_.front().los;
}

//***************************************************************************
// SingleDifferenceDopplerMeasurement
//***************************************************************************
SingleDifferenceDopplerMeasurement::SingleDifferenceDopplerMeasurement(
    const DopplerMeasurement& target, const DopplerMeasurement& reference)
    : SingleDifferenceDopplerMeasurement(
          target, reference, std::hypot(target.sigma, reference.sigma)) {}

SingleDifferenceDopplerMeasurement::SingleDifferenceDopplerMeasurement(
    const double measuredDopplerTarget, const double measuredDopplerRef,
    const double wavelengthTarget, const double wavelengthRef,
    const Point3& satellitePosTarget, const Point3& satelliteVelTarget,
    const Point3& satellitePosRef, const Point3& satelliteVelRef,
    const Point3& receiverPosition, const double satelliteClkDriftTarget,
    const double satelliteClkDriftRef, const double sigma)
    : SingleDifferenceDopplerMeasurement(
          DopplerMeasurement(measuredDopplerTarget, wavelengthTarget,
                             satellitePosTarget, satelliteVelTarget,
                             receiverPosition, satelliteClkDriftTarget),
          DopplerMeasurement(measuredDopplerRef, wavelengthRef, satellitePosRef,
                             satelliteVelRef, receiverPosition,
                             satelliteClkDriftRef),
          sigma) {}

SingleDifferenceDopplerMeasurement::SingleDifferenceDopplerMeasurement(
    const DopplerMeasurement& target, const DopplerMeasurement& reference,
    double sigma)
    : offset((target.satelliteRate - target.measRangeRate) -
             (reference.satelliteRate - reference.measRangeRate)),
      velocityGradient(target.velocityGradient - reference.velocityGradient),
      sigma(sigma) {
  if (!(sigma > 0.0)) {
    throw std::invalid_argument(
        "SingleDifferenceDopplerMeasurement: sigma must be positive");
  }
}

void SingleDifferenceDopplerMeasurement::print(const std::string& s) const {
  if (!s.empty()) std::cout << s << '\n';
  gtsam::print(offset, "  offset (m/s): ");
  gtsam::print(Vector(velocityGradient), "  velocity gradient (ECEF): ");
  gtsam::print(sigma, "  sigma (m/s): ");
}

bool SingleDifferenceDopplerMeasurement::equals(
    const SingleDifferenceDopplerMeasurement& other, double tol) const {
  return traits<double>::Equals(offset, other.offset, tol) &&
         traits<Vector3>::Equals(velocityGradient, other.velocityGradient,
                                 tol) &&
         traits<double>::Equals(sigma, other.sigma, tol);
}

//***************************************************************************
// SingleDifferenceDopplerFactor
//***************************************************************************
SingleDifferenceDopplerFactor::SingleDifferenceDopplerFactor(
    const Key velocityKey,
    std::vector<SingleDifferenceDopplerMeasurement> measurements,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base({velocityKey}, std::move(measurements), robust) {}

SingleDifferenceDopplerFactor::SingleDifferenceDopplerFactor(
    const Key velocityKey, const double measuredDopplerTarget,
    const double measuredDopplerRef, const double wavelengthTarget,
    const double wavelengthRef, const Point3& satellitePosTarget,
    const Point3& satelliteVelTarget, const Point3& satellitePosRef,
    const Point3& satelliteVelRef, const Point3& receiverPosition,
    const double satelliteClkDriftTarget, const double satelliteClkDriftRef,
    const SharedNoiseModel& model)
    : SingleDifferenceDopplerFactor(velocityKey) {
  double sigma = 1.0;
  gnss::extractScalarNoiseModel(model, sigma, robust_);
  measurements_.emplace_back(
      measuredDopplerTarget, measuredDopplerRef, wavelengthTarget,
      wavelengthRef, satellitePosTarget, satelliteVelTarget, satellitePosRef,
      satelliteVelRef, receiverPosition, satelliteClkDriftTarget,
      satelliteClkDriftRef, sigma);
}

Vector SingleDifferenceDopplerFactor::evaluateError(
    const Vector3& velocity, OptionalMatrixType Hvelocity) const {
  return evaluateRows(velocity, Hvelocity);
}

double SingleDifferenceDopplerFactor::offset() const {
  if (measurements_.empty()) {
    throw std::out_of_range("SingleDifferenceDopplerFactor has no measurements");
  }
  return measurements_.front().offset;
}

const Point3& SingleDifferenceDopplerFactor::velocityCoefficient() const {
  if (measurements_.empty()) {
    throw std::out_of_range("SingleDifferenceDopplerFactor has no measurements");
  }
  return measurements_.front().velocityGradient;
}

//***************************************************************************
// SingleDifferenceDopplerFactorArm
//***************************************************************************
SingleDifferenceDopplerFactorArm::SingleDifferenceDopplerFactorArm(
    const Key poseKey, const Key velocityKey, const Point3& leverArm,
    const Point3& angularVelocity,
    std::vector<SingleDifferenceDopplerMeasurement> measurements,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base({poseKey, velocityKey}, std::move(measurements), robust,
           {gnss::LeverArm(leverArm), angularVelocity}) {}

SingleDifferenceDopplerFactorArm::SingleDifferenceDopplerFactorArm(
    const Key poseKey, const Key velocityKey, const Point3& leverArm,
    const Pose3& ecef_T_nav, const Point3& angularVelocity,
    std::vector<SingleDifferenceDopplerMeasurement> measurements,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base({poseKey, velocityKey}, std::move(measurements), robust,
           {gnss::LeverArm(leverArm, ecef_T_nav), angularVelocity}) {}

SingleDifferenceDopplerFactorArm::SingleDifferenceDopplerFactorArm(
    const Key poseKey, const Key velocityKey,
    const double measuredDopplerTarget, const double measuredDopplerRef,
    const double wavelengthTarget, const double wavelengthRef,
    const Point3& satellitePosTarget, const Point3& satelliteVelTarget,
    const Point3& satellitePosRef, const Point3& satelliteVelRef,
    const Point3& receiverPosition, const Point3& leverArm,
    const Point3& angularVelocity, const double satelliteClkDriftTarget,
    const double satelliteClkDriftRef, const SharedNoiseModel& model)
    : SingleDifferenceDopplerFactorArm(poseKey, velocityKey, leverArm,
                                       angularVelocity) {
  double sigma = 1.0;
  gnss::extractScalarNoiseModel(model, sigma, robust_);
  measurements_.emplace_back(
      measuredDopplerTarget, measuredDopplerRef, wavelengthTarget,
      wavelengthRef, satellitePosTarget, satelliteVelTarget, satellitePosRef,
      satelliteVelRef, receiverPosition, satelliteClkDriftTarget,
      satelliteClkDriftRef, sigma);
}

SingleDifferenceDopplerFactorArm::SingleDifferenceDopplerFactorArm(
    const Key poseKey, const Key velocityKey,
    const double measuredDopplerTarget, const double measuredDopplerRef,
    const double wavelengthTarget, const double wavelengthRef,
    const Point3& satellitePosTarget, const Point3& satelliteVelTarget,
    const Point3& satellitePosRef, const Point3& satelliteVelRef,
    const Point3& receiverPosition, const Point3& leverArm,
    const Pose3& ecef_T_nav, const Point3& angularVelocity,
    const double satelliteClkDriftTarget, const double satelliteClkDriftRef,
    const SharedNoiseModel& model)
    : SingleDifferenceDopplerFactorArm(poseKey, velocityKey, leverArm,
                                       ecef_T_nav, angularVelocity) {
  double sigma = 1.0;
  gnss::extractScalarNoiseModel(model, sigma, robust_);
  measurements_.emplace_back(
      measuredDopplerTarget, measuredDopplerRef, wavelengthTarget,
      wavelengthRef, satellitePosTarget, satelliteVelTarget, satellitePosRef,
      satelliteVelRef, receiverPosition, satelliteClkDriftTarget,
      satelliteClkDriftRef, sigma);
}

Vector SingleDifferenceDopplerFactorArm::evaluateError(
    const Pose3& pose, const Vector3& velocity, OptionalMatrixType Hpose,
    OptionalMatrixType Hvelocity) const {
  return evaluateRows(pose, velocity, Hpose, Hvelocity);
}

double SingleDifferenceDopplerFactorArm::offset() const {
  if (measurements_.empty()) {
    throw std::out_of_range(
        "SingleDifferenceDopplerFactorArm has no measurements");
  }
  return measurements_.front().offset;
}

const Point3& SingleDifferenceDopplerFactorArm::velocityCoefficient() const {
  if (measurements_.empty()) {
    throw std::out_of_range(
        "SingleDifferenceDopplerFactorArm has no measurements");
  }
  return measurements_.front().velocityGradient;
}


}  // namespace gtsam
