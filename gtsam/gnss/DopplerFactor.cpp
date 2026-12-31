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
    : Base({velocityKey, clockBiasPrevKey, clockBiasCurrKey}, robust, {dt}) {}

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
           arm, {dt}) {}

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
                       gnss::LeverArm(leverArm, angularVelocity), dt,
                       ecef_T_nav) {
  double sigma = 1.0;
  noiseModel::mEstimator::Base::shared_ptr robust;
  gnss::extractScalarNoiseModel(model, sigma, robust);
  epoch_.setRobust(std::move(robust));
  add({satellitePosition, satelliteVelocity, receiverPosition,
       satelliteClockDrift},
      -gnss::checkedWavelength(wavelength) * measuredDoppler, sigma);
}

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

Vector6 DopplerPositionFactorArmBias::antennaState(
    const Pose3& pose, const Vector3& velocity,
    const imuBias::ConstantBias& bias, ReceiverJacobians* H) const {
  const Pose3 ecef_T_nav = ecef_T_nav_.value_or(Pose3());
  const Matrix3 ecef_R_nav = ecef_T_nav.rotation().matrix();
  const Matrix3 ecef_R_body = ecef_R_nav * pose.rotation().matrix();
  const Vector3 earthRate{0.0, 0.0, gnss::OMGE};
  const Vector3 offset = ecef_R_body * arm_.b;
  const Vector3 leverVelocity =
      arm_.leverVelocity - bias.gyroscope().cross(arm_.b);

  if (H) {
    auto& [Dpose, Dvelocity, Dbias] = *H;
    const Matrix3 offsetDerivative = -ecef_R_body * skewSymmetric(arm_.b);
    const Matrix3 velocityDerivative =
        -ecef_R_body * skewSymmetric(leverVelocity) -
        skewSymmetric(earthRate) * offsetDerivative;
    Dpose << offsetDerivative, ecef_R_body, velocityDerivative, Z_3x3;
    Dvelocity << Z_3x3, ecef_R_nav;
    Dbias.setZero();
    Dbias.bottomRightCorner<3, 3>() = -offsetDerivative;
  }

  Vector6 antenna;
  antenna << ecef_T_nav.transformFrom(pose.translation()) + offset,
      ecef_R_nav * velocity + ecef_R_body * leverVelocity -
          earthRate.cross(offset);
  return antenna;
}

bool DopplerPositionFactorArmBias::equals(const NonlinearFactor& expected,
                                          double tol) const {
  const auto* other =
      dynamic_cast<const DopplerPositionFactorArmBias*>(&expected);
  return other && arm_.equals(other->arm_, tol) && Base::equals(expected, tol);
}

}  // namespace gtsam
