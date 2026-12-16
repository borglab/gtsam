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

//***************************************************************************
// DopplerFactor
//***************************************************************************
DopplerFactor::DopplerFactor(
    const Key velocityKey, const Key clockBiasPrevKey,
    const Key clockBiasCurrKey, const double dt,
    std::vector<gnss::Observation<gnss::RangeRate>> measurements,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base({velocityKey, clockBiasPrevKey, clockBiasCurrKey},
           std::move(measurements), robust, {}, {dt}) {}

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
  add(gnss::doppler(measuredDoppler, wavelength, satellitePosition,
                    satelliteVelocity, receiverPosition, satelliteClockDrift,
                    sigma));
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
  if (observations_.empty()) {
    throw std::out_of_range("DopplerFactor has no measurements");
  }
  return observations_.front().measured;
}

const Point3& DopplerFactor::lineOfSight() const {
  if (observations_.empty()) {
    throw std::out_of_range("DopplerFactor has no measurements");
  }
  return observations_.front().model.rangeRate.lineOfSight;
}

//***************************************************************************
// DopplerFactorArm
//***************************************************************************
DopplerFactorArm::DopplerFactorArm(
    const Key poseKey, const Key velocityKey, const Key clockBiasPrevKey,
    const Key clockBiasCurrKey, const Point3& leverArm,
    const Point3& angularVelocity, const double dt,
    std::vector<gnss::Observation<gnss::RangeRate>> measurements,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base({poseKey, velocityKey, clockBiasPrevKey, clockBiasCurrKey},
           std::move(measurements), robust,
           {gnss::LeverArm(leverArm), angularVelocity}, {dt}) {}

DopplerFactorArm::DopplerFactorArm(
    const Key poseKey, const Key velocityKey, const Key clockBiasPrevKey,
    const Key clockBiasCurrKey, const Point3& leverArm, const Pose3& ecef_T_nav,
    const Point3& angularVelocity, const double dt,
    std::vector<gnss::Observation<gnss::RangeRate>> measurements,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base({poseKey, velocityKey, clockBiasPrevKey, clockBiasCurrKey},
           std::move(measurements), robust,
           {gnss::LeverArm(leverArm, ecef_T_nav), angularVelocity}, {dt}) {}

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
  add(gnss::doppler(measuredDoppler, wavelength, satellitePosition,
                    satelliteVelocity, receiverPosition, satelliteClockDrift,
                    sigma));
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
  add(gnss::doppler(measuredDoppler, wavelength, satellitePosition,
                    satelliteVelocity, receiverPosition, satelliteClockDrift,
                    sigma));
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
  if (observations_.empty()) {
    throw std::out_of_range("DopplerFactorArm has no measurements");
  }
  return observations_.front().measured;
}

const Point3& DopplerFactorArm::lineOfSight() const {
  if (observations_.empty()) {
    throw std::out_of_range("DopplerFactorArm has no measurements");
  }
  return observations_.front().model.rangeRate.lineOfSight;
}

//***************************************************************************
// SingleDifferenceDopplerFactor
//***************************************************************************
SingleDifferenceDopplerFactor::SingleDifferenceDopplerFactor(
    const Key velocityKey,
    std::vector<gnss::Observation<gnss::BetweenSatellites<gnss::RangeRate>>>
        measurements,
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
  add(gnss::betweenSatellites(
      gnss::doppler(measuredDopplerTarget, wavelengthTarget, satellitePosTarget,
                    satelliteVelTarget, receiverPosition,
                    satelliteClkDriftTarget),
      gnss::doppler(measuredDopplerRef, wavelengthRef, satellitePosRef,
                    satelliteVelRef, receiverPosition, satelliteClkDriftRef),
      sigma));
}

Vector SingleDifferenceDopplerFactor::evaluateError(
    const Vector3& velocity, OptionalMatrixType Hvelocity) const {
  return evaluateRows(velocity, Hvelocity);
}

double SingleDifferenceDopplerFactor::offset() const {
  if (observations_.empty()) {
    throw std::out_of_range("SingleDifferenceDopplerFactor has no measurements");
  }
  const auto& row = observations_.front();
  return row.model.difference.satelliteRate - row.measured;
}

const Point3& SingleDifferenceDopplerFactor::velocityCoefficient() const {
  if (observations_.empty()) {
    throw std::out_of_range("SingleDifferenceDopplerFactor has no measurements");
  }
  return observations_.front().model.difference.velocityGradient;
}

//***************************************************************************
// SingleDifferenceDopplerFactorArm
//***************************************************************************
SingleDifferenceDopplerFactorArm::SingleDifferenceDopplerFactorArm(
    const Key poseKey, const Key velocityKey, const Point3& leverArm,
    const Point3& angularVelocity,
    std::vector<gnss::Observation<gnss::BetweenSatellites<gnss::RangeRate>>>
        measurements,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base({poseKey, velocityKey}, std::move(measurements), robust,
           {gnss::LeverArm(leverArm), angularVelocity}) {}

SingleDifferenceDopplerFactorArm::SingleDifferenceDopplerFactorArm(
    const Key poseKey, const Key velocityKey, const Point3& leverArm,
    const Pose3& ecef_T_nav, const Point3& angularVelocity,
    std::vector<gnss::Observation<gnss::BetweenSatellites<gnss::RangeRate>>>
        measurements,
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
  add(gnss::betweenSatellites(
      gnss::doppler(measuredDopplerTarget, wavelengthTarget, satellitePosTarget,
                    satelliteVelTarget, receiverPosition,
                    satelliteClkDriftTarget),
      gnss::doppler(measuredDopplerRef, wavelengthRef, satellitePosRef,
                    satelliteVelRef, receiverPosition, satelliteClkDriftRef),
      sigma));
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
  add(gnss::betweenSatellites(
      gnss::doppler(measuredDopplerTarget, wavelengthTarget, satellitePosTarget,
                    satelliteVelTarget, receiverPosition,
                    satelliteClkDriftTarget),
      gnss::doppler(measuredDopplerRef, wavelengthRef, satellitePosRef,
                    satelliteVelRef, receiverPosition, satelliteClkDriftRef),
      sigma));
}

Vector SingleDifferenceDopplerFactorArm::evaluateError(
    const Pose3& pose, const Vector3& velocity, OptionalMatrixType Hpose,
    OptionalMatrixType Hvelocity) const {
  return evaluateRows(pose, velocity, Hpose, Hvelocity);
}

double SingleDifferenceDopplerFactorArm::offset() const {
  if (observations_.empty()) {
    throw std::out_of_range(
        "SingleDifferenceDopplerFactorArm has no measurements");
  }
  const auto& row = observations_.front();
  return row.model.difference.satelliteRate - row.measured;
}

const Point3& SingleDifferenceDopplerFactorArm::velocityCoefficient() const {
  if (observations_.empty()) {
    throw std::out_of_range(
        "SingleDifferenceDopplerFactorArm has no measurements");
  }
  return observations_.front().model.difference.velocityGradient;
}


}  // namespace gtsam
