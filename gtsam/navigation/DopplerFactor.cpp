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

#include <stdexcept>
#include <utility>

namespace gtsam {

using gnss::C_LIGHT;
using gnss::OMGE;

namespace {

bool dopplerRobustEquals(const noiseModel::mEstimator::Base::shared_ptr& lhs,
                         const noiseModel::mEstimator::Base::shared_ptr& rhs,
                         double tol) {
  if (!lhs && !rhs) return true;
  if (!lhs || !rhs) return false;
  return lhs->equals(*rhs, tol);
}

bool dopplerMeasurementsEqual(const std::vector<DopplerMeasurement>& lhs,
                              const std::vector<DopplerMeasurement>& rhs,
                              double tol) {
  if (lhs.size() != rhs.size()) return false;
  for (size_t i = 0; i < lhs.size(); ++i) {
    if (!lhs[i].equals(rhs[i], tol)) return false;
  }
  return true;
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

  const double drift = (clockBiasCurr - clockBiasPrev) / dt;
  const double clkCoeff = C_LIGHT / dt;
  for (Eigen::Index i = 0; i < numMeas; ++i) {
    const auto& meas = measurements[static_cast<size_t>(i)];
    const Vector3 g = Vector3(meas.velSagnac) - Vector3(meas.los);
    const double rangeRate = meas.los.dot(meas.satVel) +
                             C_LIGHT * (drift - meas.satClkDrift) +
                             meas.sagnacOffset + g.dot(antennaVelEcef);
    errors(i) = rangeRate - meas.measRangeRate;
    if (H_velEcef) H_velEcef->row(i) = g.transpose();
    if (H_clkPrev) (*H_clkPrev)(i, 0) = -clkCoeff;
    if (H_clkCurr) (*H_clkCurr)(i, 0) = clkCoeff;
  }
  return errors;
}

double accumulateDopplerError(
    const Vector3& antennaVelEcef, const double clockBiasPrev,
    const double clockBiasCurr, const double dt,
    const std::vector<DopplerMeasurement>& measurements,
    const noiseModel::mEstimator::Base::shared_ptr& robust) {
  const double drift = (clockBiasCurr - clockBiasPrev) / dt;
  double totalError = 0.0;
  for (const auto& meas : measurements) {
    const Vector3 g = Vector3(meas.velSagnac) - Vector3(meas.los);
    const double rangeRate = meas.los.dot(meas.satVel) +
                             C_LIGHT * (drift - meas.satClkDrift) +
                             meas.sagnacOffset + g.dot(antennaVelEcef);
    const double whitened = (rangeRate - meas.measRangeRate) / meas.sigma;
    if (robust) {
      totalError += robust->loss(-whitened);
    } else {
      totalError += 0.5 * whitened * whitened;
    }
  }
  return totalError;
}

void assembleDopplerLinearSystem(
    const Vector3& antennaVelEcef, const double clockBiasPrev,
    const double clockBiasCurr, const double dt,
    const std::vector<DopplerMeasurement>& measurements,
    const noiseModel::mEstimator::Base::shared_ptr& robust, Matrix& A_velEcef,
    Matrix& A_clkPrev, Matrix& A_clkCurr, Vector& b) {
  const auto numMeas = static_cast<Eigen::Index>(measurements.size());
  A_velEcef.resize(numMeas, 3);
  A_clkPrev.resize(numMeas, 1);
  A_clkCurr.resize(numMeas, 1);
  b.resize(numMeas);

  const double drift = (clockBiasCurr - clockBiasPrev) / dt;
  const double clkCoeff = C_LIGHT / dt;
  for (Eigen::Index i = 0; i < numMeas; ++i) {
    const auto& meas = measurements[static_cast<size_t>(i)];
    const Vector3 g = Vector3(meas.velSagnac) - Vector3(meas.los);
    const double rangeRate = meas.los.dot(meas.satVel) +
                             C_LIGHT * (drift - meas.satClkDrift) +
                             meas.sagnacOffset + g.dot(antennaVelEcef);
    const double invSigma = 1.0 / meas.sigma;
    const double rhs = -(rangeRate - meas.measRangeRate) * invSigma;
    const double weight = robust ? robust->sqrtWeight(rhs) : 1.0;
    const double scale = weight * invSigma;

    A_velEcef.row(i) = scale * g.transpose();
    A_clkPrev(i, 0) = -scale * clkCoeff;
    A_clkCurr(i, 0) = scale * clkCoeff;
    b(i) = weight * rhs;
  }
}

Vector3 computeAntennaVelocityEcef(const gnss::LeverArm& arm,
                                   const Point3& leverVel, const Pose3& pose,
                                   const Vector3& velocity,
                                   Matrix3* Hrot = nullptr,
                                   Matrix3* Rvel = nullptr) {
  if (Rvel) *Rvel = I_3x3;
  if (arm.ecef_T_nav) {
    Matrix3 Hinner;
    const Point3 vNav =
        pose.rotation().rotate(leverVel, Hrot ? &Hinner : nullptr);
    const Matrix3 R = arm.ecef_T_nav->rotation().matrix();
    const Point3 leverVelEcef = arm.ecef_T_nav->rotation().rotate(vNav);
    if (Hrot) *Hrot = R * Hinner;
    if (Rvel) *Rvel = R;
    return R * velocity + Vector3(leverVelEcef);
  }
  const Point3 leverVelEcef = pose.rotation().rotate(leverVel, Hrot);
  return velocity + Vector3(leverVelEcef);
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
      satVel(satelliteVelocity),
      satClkDrift(satelliteClockDrift),
      sigma(sigma) {
  if (!(sigma > 0.0)) {
    throw std::invalid_argument("DopplerMeasurement: sigma must be positive");
  }
  // Line-of-sight unit vector (receiver -> satellite), Sagnac-aware geodist.
  gnss::geodist(satellitePosition, receiverPosition, los);
  // Earth-rotation (Sagnac) rate term:
  //   (OMGE/c) * (v_s.x*r_r.y + r_s.x*v_r.y - v_s.y*r_r.x - r_s.y*v_r.x)
  const double k = OMGE / C_LIGHT;
  sagnacOffset = k * (satelliteVelocity.x() * receiverPosition.y() -
                      satelliteVelocity.y() * receiverPosition.x());
  velSagnac = Point3(-k * satellitePosition.y(), k * satellitePosition.x(), 0.0);
}

void DopplerMeasurement::print(const std::string& s) const {
  if (!s.empty()) std::cout << s << '\n';
  gtsam::print(measRangeRate, "  measured range rate (m/s): ");
  gtsam::print(Vector(satVel), "  sat velocity (ECEF m/s): ");
  gtsam::print(Vector(los), "  line-of-sight (rcv->sat): ");
  gtsam::print(satClkDrift, "  sat clock drift (s/s): ");
  gtsam::print(Vector(velSagnac), "  Sagnac rate coeff (unitless): ");
  gtsam::print(sagnacOffset, "  Sagnac rate offset (m/s): ");
  gtsam::print(sigma, "  sigma (m/s): ");
}

bool DopplerMeasurement::equals(const DopplerMeasurement& other,
                                double tol) const {
  return traits<double>::Equals(measRangeRate, other.measRangeRate, tol) &&
         traits<Point3>::Equals(satVel, other.satVel, tol) &&
         traits<Point3>::Equals(los, other.los, tol) &&
         traits<double>::Equals(satClkDrift, other.satClkDrift, tol) &&
         traits<Point3>::Equals(velSagnac, other.velSagnac, tol) &&
         traits<double>::Equals(sagnacOffset, other.sagnacOffset, tol) &&
         traits<double>::Equals(sigma, other.sigma, tol);
}

//***************************************************************************
// DopplerFactor
//***************************************************************************
DopplerFactor::DopplerFactor(
    const Key velocityKey, const Key clockBiasPrevKey,
    const Key clockBiasCurrKey, const double dt,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base(KeyVector{velocityKey, clockBiasPrevKey, clockBiasCurrKey}),
      dt_(dt),
      robust_(robust) {
  if (!(dt > 0.0)) {
    throw std::invalid_argument("DopplerFactor: dt must be positive");
  }
}

DopplerFactor::DopplerFactor(
    const Key velocityKey, const Key clockBiasPrevKey,
    const Key clockBiasCurrKey, const double dt,
    const std::vector<DopplerMeasurement>& measurements,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base(KeyVector{velocityKey, clockBiasPrevKey, clockBiasCurrKey}),
      dt_(dt),
      measurements_(measurements),
      robust_(robust) {
  if (!(dt > 0.0)) {
    throw std::invalid_argument("DopplerFactor: dt must be positive");
  }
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
    : Base(KeyVector{velocityKey, clockBiasPrevKey, clockBiasCurrKey}),
      dt_(dt) {
  if (!(dt > 0.0)) {
    throw std::invalid_argument("DopplerFactor: dt must be positive");
  }
  double sigma = 1.0;
  gnss::extractScalarNoiseModel(model, sigma, robust_);
  measurements_.emplace_back(measuredDoppler, wavelength, satellitePosition,
                             satelliteVelocity, receiverPosition,
                             satelliteClockDrift, sigma);
}

void DopplerFactor::add(const DopplerMeasurement& measurement) {
  measurements_.push_back(measurement);
}

void DopplerFactor::add(const double measuredDoppler, const double wavelength,
                        const Point3& satellitePosition,
                        const Point3& satelliteVelocity,
                        const Point3& receiverPosition,
                        const double satelliteClockDrift, const double sigma) {
  measurements_.emplace_back(measuredDoppler, wavelength, satellitePosition,
                             satelliteVelocity, receiverPosition,
                             satelliteClockDrift, sigma);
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
         dopplerMeasurementsEqual(measurements_, e->measurements_, tol) &&
         dopplerRobustEquals(robust_, e->robust_, tol);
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
  const Vector3 velocity = values.at<Vector3>(keys_[0]);
  const double clockBiasPrev = values.at<double>(keys_[1]);
  const double clockBiasCurr = values.at<double>(keys_[2]);
  return accumulateDopplerError(velocity, clockBiasPrev, clockBiasCurr, dt_,
                                measurements_, robust_);
}

GaussianFactor::shared_ptr DopplerFactor::linearize(
    const Values& values) const {
  if (measurements_.empty()) {
    return std::make_shared<JacobianFactor>();
  }
  const Vector3 velocity = values.at<Vector3>(keys_[0]);
  const double clockBiasPrev = values.at<double>(keys_[1]);
  const double clockBiasCurr = values.at<double>(keys_[2]);

  Matrix A_vel, A_clkPrev, A_clkCurr;
  Vector b;
  assembleDopplerLinearSystem(velocity, clockBiasPrev, clockBiasCurr, dt_,
                              measurements_, robust_, A_vel, A_clkPrev,
                              A_clkCurr, b);
  return std::make_shared<JacobianFactor>(keys_[0], A_vel, keys_[1], A_clkPrev,
                                          keys_[2], A_clkCurr, b);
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
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base(KeyVector{poseKey, velocityKey, clockBiasPrevKey, clockBiasCurrKey}),
      dt_(dt),
      arm_(leverArm),
      leverVel_(angularVelocity.cross(leverArm)),
      robust_(robust) {
  if (!(dt > 0.0)) {
    throw std::invalid_argument("DopplerFactorArm: dt must be positive");
  }
}

DopplerFactorArm::DopplerFactorArm(
    const Key poseKey, const Key velocityKey, const Key clockBiasPrevKey,
    const Key clockBiasCurrKey, const Point3& leverArm, const Pose3& ecef_T_nav,
    const Point3& angularVelocity, const double dt,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base(KeyVector{poseKey, velocityKey, clockBiasPrevKey, clockBiasCurrKey}),
      dt_(dt),
      arm_(leverArm, ecef_T_nav),
      leverVel_(angularVelocity.cross(leverArm)),
      robust_(robust) {
  if (!(dt > 0.0)) {
    throw std::invalid_argument("DopplerFactorArm: dt must be positive");
  }
}

DopplerFactorArm::DopplerFactorArm(
    const Key poseKey, const Key velocityKey, const Key clockBiasPrevKey,
    const Key clockBiasCurrKey, const Point3& leverArm,
    const Point3& angularVelocity, const double dt,
    const std::vector<DopplerMeasurement>& measurements,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base(KeyVector{poseKey, velocityKey, clockBiasPrevKey, clockBiasCurrKey}),
      dt_(dt),
      arm_(leverArm),
      leverVel_(angularVelocity.cross(leverArm)),
      measurements_(measurements),
      robust_(robust) {
  if (!(dt > 0.0)) {
    throw std::invalid_argument("DopplerFactorArm: dt must be positive");
  }
}

DopplerFactorArm::DopplerFactorArm(
    const Key poseKey, const Key velocityKey, const Key clockBiasPrevKey,
    const Key clockBiasCurrKey, const Point3& leverArm, const Pose3& ecef_T_nav,
    const Point3& angularVelocity, const double dt,
    const std::vector<DopplerMeasurement>& measurements,
    const noiseModel::mEstimator::Base::shared_ptr& robust)
    : Base(KeyVector{poseKey, velocityKey, clockBiasPrevKey, clockBiasCurrKey}),
      dt_(dt),
      arm_(leverArm, ecef_T_nav),
      leverVel_(angularVelocity.cross(leverArm)),
      measurements_(measurements),
      robust_(robust) {
  if (!(dt > 0.0)) {
    throw std::invalid_argument("DopplerFactorArm: dt must be positive");
  }
}

DopplerFactorArm::DopplerFactorArm(
    const Key poseKey, const Key velocityKey, const Key clockBiasPrevKey,
    const Key clockBiasCurrKey, const double measuredDoppler,
    const double wavelength, const Point3& satellitePosition,
    const Point3& satelliteVelocity, const Point3& receiverPosition,
    const Point3& leverArm, const Point3& angularVelocity, const double dt,
    const double satelliteClockDrift, const SharedNoiseModel& model)
    : Base(KeyVector{poseKey, velocityKey, clockBiasPrevKey, clockBiasCurrKey}),
      dt_(dt),
      arm_(leverArm),
      leverVel_(angularVelocity.cross(leverArm)) {
  if (!(dt > 0.0)) {
    throw std::invalid_argument("DopplerFactorArm: dt must be positive");
  }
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
    : Base(KeyVector{poseKey, velocityKey, clockBiasPrevKey, clockBiasCurrKey}),
      dt_(dt),
      arm_(leverArm, ecef_T_nav),
      leverVel_(angularVelocity.cross(leverArm)) {
  if (!(dt > 0.0)) {
    throw std::invalid_argument("DopplerFactorArm: dt must be positive");
  }
  double sigma = 1.0;
  gnss::extractScalarNoiseModel(model, sigma, robust_);
  measurements_.emplace_back(measuredDoppler, wavelength, satellitePosition,
                             satelliteVelocity, receiverPosition,
                             satelliteClockDrift, sigma);
}

void DopplerFactorArm::add(const DopplerMeasurement& measurement) {
  measurements_.push_back(measurement);
}

void DopplerFactorArm::add(const double measuredDoppler,
                           const double wavelength,
                           const Point3& satellitePosition,
                           const Point3& satelliteVelocity,
                           const Point3& receiverPosition,
                           const double satelliteClockDrift,
                           const double sigma) {
  measurements_.emplace_back(measuredDoppler, wavelength, satellitePosition,
                             satelliteVelocity, receiverPosition,
                             satelliteClockDrift, sigma);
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
         dopplerMeasurementsEqual(measurements_, e->measurements_, tol) &&
         dopplerRobustEquals(robust_, e->robust_, tol);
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
    Matrix H = Matrix::Zero(H_ant.rows(), 6);
    H.leftCols<3>() = H_ant * Hrot;
    *Hpose = H;
  }
  if (Hvelocity) {
    *Hvelocity = H_ant * Rvel;
  }
  return errors;
}

double DopplerFactorArm::error(const Values& values) const {
  if (measurements_.empty()) return 0.0;
  const Pose3 pose = values.at<Pose3>(keys_[0]);
  const Vector3 velocity = values.at<Vector3>(keys_[1]);
  const double clockBiasPrev = values.at<double>(keys_[2]);
  const double clockBiasCurr = values.at<double>(keys_[3]);

  const Vector3 vAnt =
      computeAntennaVelocityEcef(arm_, leverVel_, pose, velocity);
  return accumulateDopplerError(vAnt, clockBiasPrev, clockBiasCurr, dt_,
                                measurements_, robust_);
}

GaussianFactor::shared_ptr DopplerFactorArm::linearize(
    const Values& values) const {
  if (measurements_.empty()) {
    return std::make_shared<JacobianFactor>();
  }
  const Pose3 pose = values.at<Pose3>(keys_[0]);
  const Vector3 velocity = values.at<Vector3>(keys_[1]);
  const double clockBiasPrev = values.at<double>(keys_[2]);
  const double clockBiasCurr = values.at<double>(keys_[3]);

  Matrix3 Hrot, Rvel;
  const Vector3 vAnt = computeAntennaVelocityEcef(arm_, leverVel_, pose,
                                                  velocity, &Hrot, &Rvel);

  Matrix A_ant, A_clkPrev, A_clkCurr;
  Vector b;
  assembleDopplerLinearSystem(vAnt, clockBiasPrev, clockBiasCurr, dt_,
                              measurements_, robust_, A_ant, A_clkPrev,
                              A_clkCurr, b);

  Matrix A_pose = Matrix::Zero(A_ant.rows(), 6);
  A_pose.leftCols<3>() = A_ant * Hrot;
  const Matrix A_vel = A_ant * Rvel;

  std::vector<std::pair<Key, Matrix>> terms;
  terms.reserve(4);
  terms.emplace_back(keys_[0], A_pose);
  terms.emplace_back(keys_[1], A_vel);
  terms.emplace_back(keys_[2], A_clkPrev);
  terms.emplace_back(keys_[3], A_clkCurr);
  return std::make_shared<JacobianFactor>(terms, b);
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

}  // namespace gtsam
