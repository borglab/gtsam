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

#include <gtsam/linear/JacobianFactor.h>

#include <array>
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

// Clock bias is in seconds, while Doppler residuals are in metres per second.
double receiverClockRate(const Values& values, Key previous, Key current,
                         double dt) {
  return C_LIGHT *
         ((values.at<double>(current) - values.at<double>(previous)) / dt);
}

Vector evaluateDopplerResiduals(
    const Vector3& antennaVelEcef, const double clockBiasPrev,
    const double clockBiasCurr, const double dt,
    const std::vector<DopplerMeasurement>& measurements,
    OptionalMatrixType H_velEcef, OptionalMatrixType H_clkPrev,
    OptionalMatrixType H_clkCurr) {
  const auto numMeas = static_cast<Eigen::Index>(measurements.size());
  Vector errors(numMeas);
  if (H_velEcef) H_velEcef->resize(numMeas, 3);
  if (H_clkPrev) H_clkPrev->resize(numMeas, 1);
  if (H_clkCurr) H_clkCurr->resize(numMeas, 1);

  const double clockRate = C_LIGHT * ((clockBiasCurr - clockBiasPrev) / dt);
  const double clkCoeff = C_LIGHT / dt;
  for (Eigen::Index i = 0; i < numMeas; ++i) {
    const auto& meas = measurements[static_cast<size_t>(i)];
    errors(i) = meas.residual(antennaVelEcef, clockRate);
    if (H_velEcef) H_velEcef->row(i) = meas.velocityGradient.transpose();
    if (H_clkPrev) (*H_clkPrev)(i, 0) = -clkCoeff;
    if (H_clkCurr) (*H_clkCurr)(i, 0) = clkCoeff;
  }
  return errors;
}

// Both variants end in [velocity, previous clock, current clock, RHS].
// Only the arm variant has a leading pose block.
GaussianFactor::shared_ptr linearizeDoppler(
    const KeyVector& keys, const std::vector<DopplerMeasurement>& measurements,
    const noiseModel::mEstimator::Base::shared_ptr& robust,
    const Vector3& antennaVelocity, double clockRate, double dt,
    const Matrix3* Hrot = nullptr, const Matrix3* Rvel = nullptr) {
  const double clockCoefficient = C_LIGHT / dt;
  const auto n = static_cast<Eigen::Index>(measurements.size());
  VerticalBlockMatrix Ab =
      Hrot ? VerticalBlockMatrix(std::array{6, 3, 1, 1}, n, true)
           : VerticalBlockMatrix(std::array{3, 1, 1}, n, true);
  const int velocityBlock = Hrot ? 1 : 0;
  auto velocity = Ab(velocityBlock);
  auto prev = Ab(velocityBlock + 1);
  auto curr = Ab(velocityBlock + 2);
  auto b = Ab(velocityBlock + 3);
  if (Hrot) Ab(0).rightCols<3>().setZero();
  for (Eigen::Index i = 0; i < n; ++i) {
    const auto& meas = measurements[i];
    const double residual = meas.residual(antennaVelocity, clockRate);
    const double scale = gnss::whitenRow(residual, meas.sigma, robust, b(i, 0));
    const Matrix13 row = scale * meas.velocityGradient.transpose();
    if (Hrot) Ab(0).row(i).head<3>() = row * (*Hrot);
    if (Rvel) {
      velocity.row(i) = row * (*Rvel);
    } else {
      velocity.row(i) = row;
    }
    curr(i, 0) = scale * clockCoefficient;
    prev(i, 0) = -curr(i, 0);
  }
  return std::make_shared<JacobianFactor>(keys, std::move(Ab), nullptr);
}

Vector3 computeAntennaVelocityEcef(const gnss::LeverArm& arm,
                                   const Point3& leverVel, const Pose3& pose,
                                   const Vector3& velocity,
                                   Matrix3* Hrot = nullptr,
                                   Matrix3* Rvel = nullptr) {
  const Vector3 antenna = velocity + pose.rotation().rotate(leverVel, Hrot);
  if (!arm.ecef_T_nav) return antenna;
  const Matrix3 R = arm.ecef_T_nav->rotation().matrix();
  if (Hrot) *Hrot = R * (*Hrot);
  if (Rvel) *Rvel = R;
  return R * antenna;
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
    : Base(KeyVector{velocityKey, clockBiasPrevKey, clockBiasCurrKey}),
      dt_(dt),
      measurements_(std::move(measurements)),
      robust_(robust) {
  checkPositiveDt(dt_, "DopplerFactor");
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

void DopplerFactor::add(const DopplerMeasurement& measurement) {
  measurements_.push_back(measurement);
}

void DopplerFactor::print(const std::string& s,
                          const KeyFormatter& keyFormatter) const {
  Base::print(s, keyFormatter);
  gtsam::print(dt_, "epoch interval dt (s): ");
  std::cout << "  measurements: " << measurements_.size() << '\n';
  for (const auto& meas : measurements_) {
    meas.print();
  }
  if (robust_) robust_->print("  robust: ");
}

bool DopplerFactor::equals(const NonlinearFactor& expected, double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) &&
         traits<double>::Equals(dt_, e->dt_, tol) &&
         gnss::measurementsEqual(measurements_, e->measurements_, tol) &&
         gnss::robustEquals(robust_, e->robust_, tol);
}

Vector DopplerFactor::evaluateError(const Vector3& velocity,
                                    const double& clockBiasPrev,
                                    const double& clockBiasCurr,
                                    OptionalMatrixType Hvelocity,
                                    OptionalMatrixType HclockBiasPrev,
                                    OptionalMatrixType HclockBiasCurr) const {
  return evaluateDopplerResiduals(velocity, clockBiasPrev, clockBiasCurr, dt_,
                                  measurements_, Hvelocity, HclockBiasPrev,
                                  HclockBiasCurr);
}

double DopplerFactor::error(const Values& values) const {
  if (measurements_.empty()) return 0.0;
  const auto& vAnt = values.at<Vector3>(keys_[0]);
  const double clockRate = receiverClockRate(values, keys_[1], keys_[2], dt_);
  return gnss::batchedError(measurements_, robust_, [&](const auto& meas) {
    return meas.residual(vAnt, clockRate);
  });
}

GaussianFactor::shared_ptr DopplerFactor::linearize(
    const Values& values) const {
  if (measurements_.empty()) {
    return std::make_shared<JacobianFactor>();
  }
  const auto& vAnt = values.at<Vector3>(keys_[0]);
  const double clockRate = receiverClockRate(values, keys_[1], keys_[2], dt_);
  return linearizeDoppler(keys_, measurements_, robust_, vAnt, clockRate, dt_);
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
    : Base(KeyVector{poseKey, velocityKey, clockBiasPrevKey, clockBiasCurrKey}),
      dt_(dt),
      arm_(leverArm),
      leverVel_(angularVelocity.cross(leverArm)),
      measurements_(std::move(measurements)),
      robust_(robust) {
  checkPositiveDt(dt_, "DopplerFactorArm");
}

DopplerFactorArm::DopplerFactorArm(
    const Key poseKey, const Key velocityKey, const Key clockBiasPrevKey,
    const Key clockBiasCurrKey, const Point3& leverArm, const Pose3& ecef_T_nav,
    const Point3& angularVelocity, const double dt,
    std::vector<DopplerMeasurement> measurements,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base(KeyVector{poseKey, velocityKey, clockBiasPrevKey, clockBiasCurrKey}),
      dt_(dt),
      arm_(leverArm, ecef_T_nav),
      leverVel_(angularVelocity.cross(leverArm)),
      measurements_(std::move(measurements)),
      robust_(robust) {
  checkPositiveDt(dt_, "DopplerFactorArm");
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

void DopplerFactorArm::add(const DopplerMeasurement& measurement) {
  measurements_.push_back(measurement);
}

void DopplerFactorArm::print(const std::string& s,
                             const KeyFormatter& keyFormatter) const {
  Base::print(s, keyFormatter);
  gtsam::print(dt_, "epoch interval dt (s): ");
  gtsam::print(Vector(arm_.b), "lever arm (body m): ");
  gtsam::print(Vector(leverVel_), "lever velocity omega x b (m/s): ");
  if (arm_.ecef_T_nav) arm_.ecef_T_nav->print("ecef_T_nav: ");
  std::cout << "  measurements: " << measurements_.size() << '\n';
  for (const auto& meas : measurements_) {
    meas.print();
  }
  if (robust_) robust_->print("  robust: ");
}

bool DopplerFactorArm::equals(const NonlinearFactor& expected,
                              double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) &&
         traits<double>::Equals(dt_, e->dt_, tol) && arm_.equals(e->arm_, tol) &&
         traits<Point3>::Equals(leverVel_, e->leverVel_, tol) &&
         gnss::measurementsEqual(measurements_, e->measurements_, tol) &&
         gnss::robustEquals(robust_, e->robust_, tol);
}

Vector DopplerFactorArm::evaluateError(
    const Pose3& pose, const Vector3& velocity, const double& clockBiasPrev,
    const double& clockBiasCurr, OptionalMatrixType Hpose,
    OptionalMatrixType Hvelocity, OptionalMatrixType HclockBiasPrev,
    OptionalMatrixType HclockBiasCurr) const {
  Matrix3 Hrot, Rvel;
  const Vector3 vAnt = computeAntennaVelocityEcef(
      arm_, leverVel_, pose, velocity, Hpose ? &Hrot : nullptr,
      Hvelocity ? &Rvel : nullptr);

  Matrix H_ant;
  const bool needAntJac = (Hpose != nullptr) || (Hvelocity != nullptr);
  const Vector errors = evaluateDopplerResiduals(
      vAnt, clockBiasPrev, clockBiasCurr, dt_, measurements_,
      needAntJac ? &H_ant : nullptr, HclockBiasPrev, HclockBiasCurr);

  if (Hpose) {
    Hpose->resize(H_ant.rows(), 6);
    Hpose->leftCols<3>().noalias() = H_ant * Hrot;
    Hpose->rightCols<3>().setZero();
  }
  if (Hvelocity) {
    if (arm_.ecef_T_nav) {
      Hvelocity->noalias() = H_ant * Rvel;
    } else {
      *Hvelocity = std::move(H_ant);
    }
  }
  return errors;
}

double DopplerFactorArm::error(const Values& values) const {
  if (measurements_.empty()) return 0.0;
  const Vector3 vAnt = computeAntennaVelocityEcef(
      arm_, leverVel_, values.at<Pose3>(keys_[0]),
      values.at<Vector3>(keys_[1]));
  const double clockRate = receiverClockRate(values, keys_[2], keys_[3], dt_);
  return gnss::batchedError(measurements_, robust_, [&](const auto& meas) {
    return meas.residual(vAnt, clockRate);
  });
}

GaussianFactor::shared_ptr DopplerFactorArm::linearize(
    const Values& values) const {
  if (measurements_.empty()) {
    return std::make_shared<JacobianFactor>();
  }
  Matrix3 Hrot, Rvel;
  const Vector3 vAnt = computeAntennaVelocityEcef(
      arm_, leverVel_, values.at<Pose3>(keys_[0]), values.at<Vector3>(keys_[1]),
      &Hrot, &Rvel);

  const double clockRate = receiverClockRate(values, keys_[2], keys_[3], dt_);
  return linearizeDoppler(keys_, measurements_, robust_, vAnt, clockRate, dt_,
                          &Hrot, arm_.ecef_T_nav ? &Rvel : nullptr);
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

namespace {

Vector evaluateSingleDifferenceResiduals(
    const Vector3& antennaVelEcef,
    const std::vector<SingleDifferenceDopplerMeasurement>& measurements,
    OptionalMatrixType H_velEcef) {
  const auto numMeas = static_cast<Eigen::Index>(measurements.size());
  Vector errors(numMeas);
  if (H_velEcef) H_velEcef->resize(numMeas, 3);
  for (Eigen::Index i = 0; i < numMeas; ++i) {
    const auto& meas = measurements[static_cast<size_t>(i)];
    errors(i) = meas.residual(antennaVelEcef);
    if (H_velEcef) H_velEcef->row(i) = meas.velocityGradient.transpose();
  }
  return errors;
}

GaussianFactor::shared_ptr linearizeSingleDifferenceDoppler(
    const KeyVector& keys,
    const std::vector<SingleDifferenceDopplerMeasurement>& measurements,
    const noiseModel::mEstimator::Base::shared_ptr& robust,
    const Vector3& antennaVelocity, const Matrix3* Hrot = nullptr,
    const Matrix3* Rvel = nullptr) {
  const auto n = static_cast<Eigen::Index>(measurements.size());
  VerticalBlockMatrix Ab = Hrot
                               ? VerticalBlockMatrix(std::array{6, 3}, n, true)
                               : VerticalBlockMatrix(std::array{3}, n, true);
  const int velocityBlock = Hrot ? 1 : 0;
  auto velocity = Ab(velocityBlock);
  auto b = Ab(velocityBlock + 1);
  if (Hrot) Ab(0).rightCols<3>().setZero();
  for (Eigen::Index i = 0; i < n; ++i) {
    const auto& meas = measurements[static_cast<size_t>(i)];
    const double residual = meas.residual(antennaVelocity);
    const double scale = gnss::whitenRow(residual, meas.sigma, robust, b(i, 0));
    const Matrix13 row = scale * meas.velocityGradient.transpose();
    if (Hrot) Ab(0).row(i).head<3>() = row * (*Hrot);
    if (Rvel) {
      velocity.row(i) = row * (*Rvel);
    } else {
      velocity.row(i) = row;
    }
  }
  return std::make_shared<JacobianFactor>(keys, std::move(Ab), nullptr);
}

}  // namespace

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
    : Base(KeyVector{velocityKey}),
      measurements_(std::move(measurements)),
      robust_(robust) {}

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

void SingleDifferenceDopplerFactor::add(
    const SingleDifferenceDopplerMeasurement& measurement) {
  measurements_.push_back(measurement);
}

void SingleDifferenceDopplerFactor::print(
    const std::string& s, const KeyFormatter& keyFormatter) const {
  Base::print(s, keyFormatter);
  std::cout << "  measurements: " << measurements_.size() << '\n';
  for (const auto& meas : measurements_) {
    meas.print();
  }
  if (robust_) robust_->print("  robust: ");
}

bool SingleDifferenceDopplerFactor::equals(const NonlinearFactor& expected,
                                           double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) &&
         gnss::measurementsEqual(measurements_, e->measurements_, tol) &&
         gnss::robustEquals(robust_, e->robust_, tol);
}

Vector SingleDifferenceDopplerFactor::evaluateError(
    const Vector3& velocity, OptionalMatrixType Hvelocity) const {
  return evaluateSingleDifferenceResiduals(velocity, measurements_, Hvelocity);
}

double SingleDifferenceDopplerFactor::error(const Values& values) const {
  if (measurements_.empty()) return 0.0;
  const auto& vAnt = values.at<Vector3>(keys_[0]);
  return gnss::batchedError(measurements_, robust_, [&](const auto& meas) {
    return meas.residual(vAnt);
  });
}

GaussianFactor::shared_ptr SingleDifferenceDopplerFactor::linearize(
    const Values& values) const {
  if (measurements_.empty()) {
    return std::make_shared<JacobianFactor>();
  }
  const auto& vAnt = values.at<Vector3>(keys_[0]);
  return linearizeSingleDifferenceDoppler(keys_, measurements_, robust_, vAnt);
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
    : Base(KeyVector{poseKey, velocityKey}),
      arm_(leverArm),
      leverVel_(angularVelocity.cross(leverArm)),
      measurements_(std::move(measurements)),
      robust_(robust) {}

SingleDifferenceDopplerFactorArm::SingleDifferenceDopplerFactorArm(
    const Key poseKey, const Key velocityKey, const Point3& leverArm,
    const Pose3& ecef_T_nav, const Point3& angularVelocity,
    std::vector<SingleDifferenceDopplerMeasurement> measurements,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base(KeyVector{poseKey, velocityKey}),
      arm_(leverArm, ecef_T_nav),
      leverVel_(angularVelocity.cross(leverArm)),
      measurements_(std::move(measurements)),
      robust_(robust) {}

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

void SingleDifferenceDopplerFactorArm::add(
    const SingleDifferenceDopplerMeasurement& measurement) {
  measurements_.push_back(measurement);
}

void SingleDifferenceDopplerFactorArm::print(
    const std::string& s, const KeyFormatter& keyFormatter) const {
  Base::print(s, keyFormatter);
  gtsam::print(Vector(arm_.b), "lever arm (body m): ");
  gtsam::print(Vector(leverVel_), "lever velocity omega x b (m/s): ");
  if (arm_.ecef_T_nav) arm_.ecef_T_nav->print("ecef_T_nav: ");
  std::cout << "  measurements: " << measurements_.size() << '\n';
  for (const auto& meas : measurements_) {
    meas.print();
  }
  if (robust_) robust_->print("  robust: ");
}

bool SingleDifferenceDopplerFactorArm::equals(const NonlinearFactor& expected,
                                              double tol) const {
  const This* e = dynamic_cast<const This*>(&expected);
  return e != nullptr && Base::equals(*e, tol) && arm_.equals(e->arm_, tol) &&
         traits<Point3>::Equals(leverVel_, e->leverVel_, tol) &&
         gnss::measurementsEqual(measurements_, e->measurements_, tol) &&
         gnss::robustEquals(robust_, e->robust_, tol);
}

Vector SingleDifferenceDopplerFactorArm::evaluateError(
    const Pose3& pose, const Vector3& velocity, OptionalMatrixType Hpose,
    OptionalMatrixType Hvelocity) const {
  Matrix3 Hrot, Rvel;
  const Vector3 vAnt = computeAntennaVelocityEcef(
      arm_, leverVel_, pose, velocity, Hpose ? &Hrot : nullptr,
      Hvelocity ? &Rvel : nullptr);

  Matrix H_ant;
  const bool needAntJac = (Hpose != nullptr) || (Hvelocity != nullptr);
  const Vector errors = evaluateSingleDifferenceResiduals(
      vAnt, measurements_, needAntJac ? &H_ant : nullptr);

  if (Hpose) {
    Hpose->resize(H_ant.rows(), 6);
    Hpose->leftCols<3>().noalias() = H_ant * Hrot;
    Hpose->rightCols<3>().setZero();
  }
  if (Hvelocity) {
    if (arm_.ecef_T_nav) {
      Hvelocity->noalias() = H_ant * Rvel;
    } else {
      *Hvelocity = std::move(H_ant);
    }
  }
  return errors;
}

double SingleDifferenceDopplerFactorArm::error(const Values& values) const {
  if (measurements_.empty()) return 0.0;
  const Vector3 vAnt = computeAntennaVelocityEcef(
      arm_, leverVel_, values.at<Pose3>(keys_[0]),
      values.at<Vector3>(keys_[1]));
  return gnss::batchedError(measurements_, robust_, [&](const auto& meas) {
    return meas.residual(vAnt);
  });
}

GaussianFactor::shared_ptr SingleDifferenceDopplerFactorArm::linearize(
    const Values& values) const {
  if (measurements_.empty()) {
    return std::make_shared<JacobianFactor>();
  }
  Matrix3 Hrot, Rvel;
  const Vector3 vAnt = computeAntennaVelocityEcef(
      arm_, leverVel_, values.at<Pose3>(keys_[0]), values.at<Vector3>(keys_[1]),
      &Hrot, &Rvel);
  return linearizeSingleDifferenceDoppler(keys_, measurements_, robust_, vAnt,
                                          &Hrot,
                                          arm_.ecef_T_nav ? &Rvel : nullptr);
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
