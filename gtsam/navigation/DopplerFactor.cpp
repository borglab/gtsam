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
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base({velocityKey, clockBiasPrevKey, clockBiasCurrKey}, robust, {},
           {dt}) {}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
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
  noiseModel::mEstimator::Base::shared_ptr robust;
  gnss::extractScalarNoiseModel(model, sigma, robust);
  epoch_.setRobust(std::move(robust));
  add({satellitePosition, satelliteVelocity, receiverPosition,
       satelliteClockDrift},
      -gnss::checkedWavelength(wavelength) * measuredDoppler, sigma);
}

double DopplerFactor::measuredRangeRate() const {
  if (epoch_.empty()) {
    throw std::out_of_range("DopplerFactor has no measurements");
  }
  return epoch_.measured(0);
}

const Point3& DopplerFactor::lineOfSight() const {
  if (epoch_.empty()) {
    throw std::out_of_range("DopplerFactor has no measurements");
  }
  return epoch_.model(0).lineOfSight;
}
#endif

//***************************************************************************
// DopplerFactorArm
//***************************************************************************
DopplerFactorArm::DopplerFactorArm(
    const Key poseKey, const Key velocityKey, const Key clockBiasPrevKey,
    const Key clockBiasCurrKey, const gnss::LeverArm& arm, const double dt,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base({poseKey, velocityKey, clockBiasPrevKey, clockBiasCurrKey}, robust,
           {arm}, {dt}) {}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
DopplerFactorArm::DopplerFactorArm(
    const Key poseKey, const Key velocityKey, const Key clockBiasPrevKey,
    const Key clockBiasCurrKey, const double measuredDoppler,
    const double wavelength, const Point3& satellitePosition,
    const Point3& satelliteVelocity, const Point3& receiverPosition,
    const gnss::LeverArm& arm, const double dt,
    const double satelliteClockDrift, const SharedNoiseModel& model)
    : DopplerFactorArm(poseKey, velocityKey, clockBiasPrevKey, clockBiasCurrKey,
                       arm, dt) {
  double sigma = 1.0;
  noiseModel::mEstimator::Base::shared_ptr robust;
  gnss::extractScalarNoiseModel(model, sigma, robust);
  epoch_.setRobust(std::move(robust));
  add({satellitePosition, satelliteVelocity, receiverPosition,
       satelliteClockDrift},
      -gnss::checkedWavelength(wavelength) * measuredDoppler, sigma);
}

DopplerFactorArm::DopplerFactorArm(
    const Key poseKey, const Key velocityKey, const Key clockBiasPrevKey,
    const Key clockBiasCurrKey, const double measuredDoppler,
    const double wavelength, const Point3& satellitePosition,
    const Point3& satelliteVelocity, const Point3& receiverPosition,
    const Point3& leverArm, const Point3& angularVelocity, const double dt,
    const double satelliteClockDrift, const SharedNoiseModel& model)
    : DopplerFactorArm(poseKey, velocityKey, clockBiasPrevKey, clockBiasCurrKey,
                       measuredDoppler, wavelength, satellitePosition,
                       satelliteVelocity, receiverPosition,
                       gnss::LeverArm(leverArm, angularVelocity), dt,
                       satelliteClockDrift, model) {}

DopplerFactorArm::DopplerFactorArm(
    const Key poseKey, const Key velocityKey, const Key clockBiasPrevKey,
    const Key clockBiasCurrKey, const double measuredDoppler,
    const double wavelength, const Point3& satellitePosition,
    const Point3& satelliteVelocity, const Point3& receiverPosition,
    const Point3& leverArm, const Pose3& ecef_T_nav,
    const Point3& angularVelocity, const double dt,
    const double satelliteClockDrift, const SharedNoiseModel& model)
    : DopplerFactorArm(poseKey, velocityKey, clockBiasPrevKey, clockBiasCurrKey,
                       measuredDoppler, wavelength, satellitePosition,
                       satelliteVelocity, receiverPosition,
                       gnss::LeverArm(leverArm, angularVelocity, ecef_T_nav),
                       dt, satelliteClockDrift, model) {}

double DopplerFactorArm::measuredRangeRate() const {
  if (epoch_.empty()) {
    throw std::out_of_range("DopplerFactorArm has no measurements");
  }
  return epoch_.measured(0);
}

const Point3& DopplerFactorArm::lineOfSight() const {
  if (epoch_.empty()) {
    throw std::out_of_range("DopplerFactorArm has no measurements");
  }
  return epoch_.model(0).lineOfSight;
}
#endif

//***************************************************************************
// SingleDifferenceDopplerFactor
//***************************************************************************
SingleDifferenceDopplerFactor::SingleDifferenceDopplerFactor(
    const Key velocityKey,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base({velocityKey}, robust) {}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
SingleDifferenceDopplerFactor::SingleDifferenceDopplerFactor(
    const Key velocityKey, const double measuredDopplerRef,
    const double measuredDopplerTarget, const double wavelengthRef,
    const double wavelengthTarget, const Point3& satellitePosRef,
    const Point3& satelliteVelRef, const Point3& satellitePosTarget,
    const Point3& satelliteVelTarget, const Point3& receiverPosition,
    const double satelliteClkDriftRef, const double satelliteClkDriftTarget,
    const SharedNoiseModel& model)
    : SingleDifferenceDopplerFactor(velocityKey) {
  double sigma = 1.0;
  noiseModel::mEstimator::Base::shared_ptr robust;
  gnss::extractScalarNoiseModel(model, sigma, robust);
  epoch_.setRobust(std::move(robust));
  const double reference =
      -gnss::checkedWavelength(wavelengthRef) * measuredDopplerRef;
  const double target =
      -gnss::checkedWavelength(wavelengthTarget) * measuredDopplerTarget;
  add({{satellitePosRef, satelliteVelRef, receiverPosition,
        satelliteClkDriftRef},
       {satellitePosTarget, satelliteVelTarget, receiverPosition,
        satelliteClkDriftTarget}},
      reference - target, sigma);
}

double SingleDifferenceDopplerFactor::offset() const {
  if (epoch_.empty()) {
    throw std::out_of_range("SingleDifferenceDopplerFactor has no measurements");
  }
  return epoch_.model(0).satelliteRate - epoch_.measured(0);
}

const Point3& SingleDifferenceDopplerFactor::velocityCoefficient() const {
  if (epoch_.empty()) {
    throw std::out_of_range("SingleDifferenceDopplerFactor has no measurements");
  }
  return epoch_.model(0).velocityGradient;
}
#endif

//***************************************************************************
// SingleDifferenceDopplerFactorArm
//***************************************************************************
SingleDifferenceDopplerFactorArm::SingleDifferenceDopplerFactorArm(
    const Key poseKey, const Key velocityKey, const gnss::LeverArm& arm,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base({poseKey, velocityKey}, robust, {arm}) {}

#ifdef GTSAM_ALLOW_DEPRECATED_SINCE_V43
SingleDifferenceDopplerFactorArm::SingleDifferenceDopplerFactorArm(
    const Key poseKey, const Key velocityKey, const double measuredDopplerRef,
    const double measuredDopplerTarget, const double wavelengthRef,
    const double wavelengthTarget, const Point3& satellitePosRef,
    const Point3& satelliteVelRef, const Point3& satellitePosTarget,
    const Point3& satelliteVelTarget, const Point3& receiverPosition,
    const gnss::LeverArm& arm, const double satelliteClkDriftRef,
    const double satelliteClkDriftTarget, const SharedNoiseModel& model)
    : SingleDifferenceDopplerFactorArm(poseKey, velocityKey, arm) {
  double sigma = 1.0;
  noiseModel::mEstimator::Base::shared_ptr robust;
  gnss::extractScalarNoiseModel(model, sigma, robust);
  epoch_.setRobust(std::move(robust));
  const double reference =
      -gnss::checkedWavelength(wavelengthRef) * measuredDopplerRef;
  const double target =
      -gnss::checkedWavelength(wavelengthTarget) * measuredDopplerTarget;
  add({{satellitePosRef, satelliteVelRef, receiverPosition,
        satelliteClkDriftRef},
       {satellitePosTarget, satelliteVelTarget, receiverPosition,
        satelliteClkDriftTarget}},
      reference - target, sigma);
}

double SingleDifferenceDopplerFactorArm::offset() const {
  if (epoch_.empty()) {
    throw std::out_of_range(
        "SingleDifferenceDopplerFactorArm has no measurements");
  }
  return epoch_.model(0).satelliteRate - epoch_.measured(0);
}

const Point3& SingleDifferenceDopplerFactorArm::velocityCoefficient() const {
  if (epoch_.empty()) {
    throw std::out_of_range(
        "SingleDifferenceDopplerFactorArm has no measurements");
  }
  return epoch_.model(0).velocityGradient;
}
#endif


}  // namespace gtsam
